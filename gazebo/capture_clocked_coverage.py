"""Run the existing 24-section coverage mission with the qualified local adapter."""
from collections import defaultdict
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection import gps_denied_hover
from drone_inspection.gps_denied_hover import EAST_WALL_TRIAL, Hover
from gazebo.analyze_heading_startup import MARKER
from gazebo.capture_clocked_hover import ClockedHover, FlightObserver, PROTOCOL
from gazebo.capture_supervised_lifecycle import main, sha
from gazebo.capture_supervised_motion_slow import OVERRIDES
from gazebo.clocked_timesync_exchange import EXCHANGE_PROTOCOL, OwnerClockObserver, OwnerClockTransport
from gazebo.coverage_cpu_partition import place_mapper
from gazebo.supervised_lifecycle import LifecycleHover
from gazebo.supervised_offboard import SupervisionAbort


SECTIONS = 24
REPLAY_RUNS = ('lidar-east-wall-history-half-speed-2026-11-28',
               'lidar-east-wall-combined-verification-2026-11-28')
MISSION = dict(PROTOCOL, **EXCHANGE_PROTOCOL, coverage_flight=True, registered_sections=SECTIONS,
               mission_timeout_wall_s=5400, observer_duration_sim_s=5400,
               stable_verification=True, ever_free_surface_exclusion=True,
               surface_normal_consistency=False, native_heading_startup_before_opening=True)


def verify_preflight(args, configuration):
    brake = json.loads(args.brake_audit.read_text())
    paths = [args.brake_capture / name for name in ('qualification.json', 'px4.log', 'capture-events.json')]
    motion, console, capture_path = paths
    capture = json.loads(capture_path.read_text())
    motion_protocol = args.brake_capture / 'declared-protocol.json'
    protocol = json.loads(motion_protocol.read_text())
    source_file = 'gazebo/clocked_timesync_exchange.py'
    source_hashes = json.loads((args.brake_capture / 'source-hashes.json').read_text())
    if (brake.get('case') != 'diagnostic_silence' or not brake.get('landing_brake_qualified')
            or not {sha(console), sha(motion)} <= set(brake.get('input_sha256', {}).values())
            or not json.loads(motion.read_text())['qualification_passed']
            or not capture.get('motion_probe') or not capture.get('simulation_only')
            or any(protocol.get(key) != value for key, value in EXCHANGE_PROTOCOL.items())
            or source_hashes.get(source_file) != sha(Path(source_file))
            or any(capture.get(key) != value for key, value in configuration.items())):
        raise RuntimeError('Coverage requires a qualified moving-stop capture from this simulator configuration')

    heading = json.loads(args.heading_audit.read_text())
    if (not heading.get('heading_startup_qualified') or heading.get('case') != brake['case']
            or heading.get('candidate_binary_sha256') != configuration['px4_binary_sha256']
            or not {sha(motion), sha(args.brake_audit)} <= set(heading.get('input_sha256', {}).values())):
        raise RuntimeError('Coverage requires independently qualified heading startup from the same motion pair')

    checks = defaultdict(list)
    required = {name: SECTIONS + 1 for name in REPLAY_RUNS}
    if getattr(args, 'rear_seam', False):
        if args.native_mapping_geometry is None:
            raise RuntimeError('Rear seam replay requires the matching native mapping library')
        required.update({'lidar-east-wall-balanced-goals': 5,
                         'lidar-east-wall-raw-partition-2026-12-16': 24,
                         'lidar-east-wall-px4-schedule-2026-12-15': 12})
        pins = args.map_replay.with_name('sources.json')
        recorded = json.loads(pins.read_text())
        files = [args.native_mapping_geometry, *Path('drone_inspection').glob('*.py'),
                 *(Path('gazebo')/f'{name}.py' for name in
                   ('rear_seam', 'fast_mapping_worker', 'check_surface_seams', 'check_rear_seam'))]
        if getattr(args, 'shared_verification', False):
            files.append(Path('gazebo/shared_verification.py'))
        if {Path(k).resolve():v for k,v in recorded.items()} != {p.resolve():sha(p) for p in files}:
            raise RuntimeError('Mapping files differ from the archived rear seam replay')
        paths.append(pins)
    with args.map_replay.open() as stream:
        for line in stream:
            row = json.loads(line)
            if getattr(args, 'rear_seam', False) and row['false_free'] != []:
                raise RuntimeError('Rear seam replay contains false-free cells')
            if row['map_clear'] is not None and (not row['map_clear']
                    or row['clearance_m'] < .150 or row['goal_within_budget'] is False):
                raise RuntimeError('Coverage replay contains an unsafe route')
            checks[row['run']].append(row['checkpoint'])
    if set(checks) != set(required) or any(sorted(rows) != list(range(1, required[name]+1))
                                           for name, rows in checks.items()):
        raise RuntimeError('Coverage requires complete map replays')
    return {str(path): sha(path) for path in (*paths, motion_protocol, args.brake_audit, args.heading_audit, args.map_replay)}


class HeadingStartupPipe:
    def __init__(self, pipe, observer):
        self.pipe = pipe
        self.observer = observer

    def __iter__(self):
        for line in self.pipe:
            if match := MARKER.search(line):
                marker = tuple(map(int, match.groups()))
                self.observer.heading_markers.append(marker)
                self.observer.event('native_heading_startup_observed', native_marker=marker)
            yield line

    def close(self):
        self.pipe.close()


class CoverageObserver(OwnerClockObserver, FlightObserver):
    async_console = True

    def __init__(self, output, case):
        super().__init__(output, case)
        self.duration = MISSION['observer_duration_sim_s']
        self.heading_markers = []

    def start(self, pipe, log_stream):
        super().start(HeadingStartupPipe(pipe, self), log_stream)

    def clock_admission_rejected(self, **snapshot):
        self.event('clock_admission_rejected', **snapshot)


class CoverageHover(ClockedHover):
    mapper_cpus = None
    mapping_library = None
    rear_seam = False
    shared_verification = False

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.map_origin = (8.65, 6.10, 0.0)
        self.registered_legs = SECTIONS
        self.registered_full_route = True
        self.neighboring_tiles = True
        self.repair_grazing = True
        self.repair_walls = True
        self.reconfirm_conflicts = True
        self.global_view_planner = True
        self.ever_free_surface_exclusion = MISSION['ever_free_surface_exclusion']
        self.stable_verification = MISSION['stable_verification']

    def run_leg(self, target, events):
        LifecycleHover.run_leg(self, target, events)
        markers = tuple(self.observer.heading_markers)
        phase = events['lifecycle_hover']
        if not (len(markers) == 1 and events['climb_start_ns'] <= markers[0][0] * 1000 <= phase['settled_start_ns']):
            raise SupervisionAbort('Native heading startup was not confirmed during the launch climb')
        self.supervision.require_open()
        self.observer.event('native_heading_startup_checked_before_opening', native_marker=markers[0])
        Hover.run_leg(self, target, events)

    def wait_for_registered_map(self, worker, target, started):
        if self.mapper_cpus is not None:
            place_mapper(worker, self.mapper_cpus)
        return super().wait_for_registered_map(worker, target, started)

    def fly_registered_leg(self, *args, **kwargs):
        if self.mapping_library is None:
            return super().fly_registered_leg(*args, **kwargs)

        def start_mapper(command):
            if command[1:3] != ['-m', 'drone_inspection.registered_handoff']:
                raise RuntimeError('Unexpected registered map worker command')
            module = 'gazebo.rear_seam_worker' if self.rear_seam else 'gazebo.fast_mapping_worker'
            flags = ['--shared-verification'] if self.shared_verification else []
            command = [command[0], '-m', module, str(self.mapping_library), *flags, *command[3:]]
            return subprocess.Popen(command)

        # Scope the command substitution to the parent method that launches the map worker.
        original = gps_denied_hover.subprocess
        gps_denied_hover.subprocess = SimpleNamespace(Popen=start_mapper)
        try:
            return super().fly_registered_leg(*args, **kwargs)
        finally:
            gps_denied_hover.subprocess = original


if __name__ == '__main__':
    main(protocol=MISSION, controller_type=CoverageHover, observer_factory=CoverageObserver,
         transport_factory=OwnerClockTransport, cases=('clean',), parameter_overrides=OVERRIDES,
         additional_logger_topics=('timesync_status',), coverage_leg=EAST_WALL_TRIAL,
         coverage_preflight=verify_preflight, additional_sources=tuple('gazebo/' + name for name in (
             'capture_clocked_coverage.py', 'analyze_heading_startup.py', 'capture_clocked_hover.py', 'capture_quiesced_lidar_drain.py',
             'capture_logger_planned_drain.py', 'admitted_lidar_transport.py', 'lidar_clock_lifecycle.py',
             'native_clock_transport.py', 'native_clock_gate.py', 'simulator_clock_sync.py',
             'clocked_timesync_exchange.py', 'coverage_cpu_partition.py', 'interpreter_timing.py',
             'fast_mapping_worker.py', 'fast_mapping_geometry.c', 'native_clock_reader.cpp',
             'udp_arrival_probe.py', 'rear_seam.py', 'rear_seam_worker.py')))
