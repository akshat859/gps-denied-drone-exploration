"""Opt-in coverage simulation with additional floor-junction replay checks."""
import argparse
import json
from pathlib import Path
import runpy
import subprocess
import sys
from types import SimpleNamespace

from gazebo import capture_clocked_coverage as base
from gazebo.check_floor_junction import VIEW_RUNS, hashes, install_mapper


def verify_replays(root, args, config, above_floor=False, buffered=False, late_review=False,
                   verification_view=False):
    if not (args.shared_verification and args.rear_seam and args.native_mapping_geometry):
        raise ValueError('Requires the shared verification and rear seam configuration')
    evidence = base.verify_preflight(args, config)
    pins, report = root/'sources.json', root/'map-replay.jsonl'
    files = [args.native_mapping_geometry, *Path('drone_inspection').glob('*.py'),
             *(Path('gazebo')/f'{name}.py' for name in ('rear_seam', 'fast_mapping_worker',
               'check_surface_seams', 'check_rear_seam', 'shared_verification',
               'floor_junction', 'check_floor_junction'))]
    if above_floor:
        files.append(Path('gazebo/above_floor.py'))
    if buffered:
        files.append(Path('gazebo/beam_buffer.py'))
    if late_review:
        files.append(Path('gazebo/late_review.py'))
    if verification_view:
        files.append(Path('gazebo/verification_view.py'))
    if hashes(files) != json.loads(pins.read_text()):
        raise ValueError('Junction replay source mismatch')
    expected = {f'reference-series-01/{seed}/flight': n for seed, n in
                enumerate((25, 25, 25, 24, 10, 25, 25, 21, 25, 25), 4101)}
    if late_review:
        expected.update({'buffer-audit/ram-4106/flight': 24, 'buffer-audit/ram-4104/flight': 25})
    if verification_view:
        expected.update(VIEW_RUNS)
    pending = {(name, i) for name, count in expected.items() for i in range(1, count+1)}
    pending.update((r['run'], r['checkpoint']) for r in
                   map(json.loads, args.map_replay.read_text().splitlines()))
    for row in map(json.loads, report.read_text().splitlines()):
        pending.remove((row['run'], row['checkpoint']))
        if row['false_free'] or (row['map_clear'] is not None and
                (not row['map_clear'] or row['clearance_m'] < .15 or row['goal_within_budget'] is False)):
            raise ValueError('Unsafe junction replay')
    if pending:
        raise ValueError('Missing junction checkpoints')
    return {**evidence, str(pins): base.sha(pins), str(report): base.sha(report)}


class JunctionHover(base.CoverageHover):
    above_floor = False
    buffered = False
    late_review = False
    verification_view = False

    def fly_registered_leg(self, *args, **kwargs):
        def start_mapper(command):
            if command[1:3] != ['-m', 'drone_inspection.registered_handoff']:
                raise RuntimeError('Unexpected map worker')
            flags = ['--above-floor'] if self.above_floor else []
            if self.late_review:
                flags.append('--late-review')
            if self.verification_view:
                flags.append('--verification-view')
            if self.buffered:
                flags.append('--buffered')
            return subprocess.Popen([command[0], '-m', 'gazebo.capture_floor_junction',
                                     'worker', str(self.mapping_library), *flags, *command[3:]])

        original = base.gps_denied_hover.subprocess
        base.gps_denied_hover.subprocess = SimpleNamespace(Popen=start_mapper)
        try:
            return base.ClockedHover.fly_registered_leg(self, *args, **kwargs)
        finally:
            base.gps_denied_hover.subprocess = original


def buffered_worker(argv):
    from drone_inspection.registered_handoff import handoff_files
    from gazebo.beam_buffer import buffered_snapshot

    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('scratch', type=Path)
    parser.add_argument('--scan-file', type=Path, required=True)
    parser.add_argument('--checkpoint', type=int)
    args = parser.parse_args(argv)
    _, output = handoff_files(args.run, args.checkpoint)
    snapshot = buffered_snapshot(args.run, args.scratch, args.checkpoint,
                                 map_dir=args.run, scan_file=args.scan_file)
    output.write_text(json.dumps(snapshot, indent=2) + '\n', encoding='utf-8')


def worker():
    del sys.argv[1]
    library = Path(sys.argv.pop(1))
    above_floor = sys.argv[1:2] == ['--above-floor']
    if above_floor:
        sys.argv.pop(1)
    late_review = sys.argv[1:2] == ['--late-review']
    if late_review:
        sys.argv.pop(1)
    verification_view = sys.argv[1:2] == ['--verification-view']
    if verification_view:
        sys.argv.pop(1)
    install_mapper(library, above_floor, late_review, verification_view)
    if sys.argv[1:2] == ['--buffered']:
        return buffered_worker(sys.argv[2:])
    runpy.run_module('drone_inspection.registered_handoff', run_name='__main__')


if __name__ == '__main__' and sys.argv[1:2] == ['worker']:
    worker()
elif __name__ == '__main__':
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--junction-replays', required=True, type=Path)
    parser.add_argument('--above-floor', action='store_true')
    parser.add_argument('--buffered', action='store_true')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--late-review', action='store_true')
    mode.add_argument('--verification-view', action='store_true')
    options, remaining = parser.parse_known_args()
    if options.late_review and not options.above_floor:
        parser.error('--late-review requires --above-floor')
    if options.verification_view and not options.above_floor:
        parser.error('--verification-view requires --above-floor')
    sys.argv[1:] = remaining
    JunctionHover.above_floor = options.above_floor
    JunctionHover.buffered = options.buffered
    JunctionHover.late_review = options.late_review
    JunctionHover.verification_view = options.verification_view
    extra = ('gazebo/above_floor.py',) if options.above_floor else ()
    if options.buffered:
        extra += ('gazebo/beam_buffer.py',)
    if options.late_review:
        extra += ('gazebo/late_review.py',)
    if options.verification_view:
        extra += ('gazebo/verification_view.py',)
    base.main(protocol=dict(base.MISSION, floor_junction=True, above_floor=options.above_floor,
                            buffered=options.buffered, late_review=options.late_review,
                            verification_view=options.verification_view), controller_type=JunctionHover,
              observer_factory=base.CoverageObserver, transport_factory=base.OwnerClockTransport,
              cases=('clean',), parameter_overrides=base.OVERRIDES,
              additional_logger_topics=('timesync_status',), coverage_leg=base.EAST_WALL_TRIAL,
              coverage_preflight=lambda args, config: verify_replays(
                  options.junction_replays, args, config, options.above_floor, options.buffered,
                  options.late_review, options.verification_view),
              additional_sources=extra + tuple('gazebo/'+name for name in (
                  'capture_floor_junction.py', 'floor_junction.py', 'check_floor_junction.py',
                  'capture_clocked_coverage.py', 'analyze_heading_startup.py', 'capture_clocked_hover.py',
                  'capture_quiesced_lidar_drain.py', 'capture_logger_planned_drain.py',
                  'admitted_lidar_transport.py', 'lidar_clock_lifecycle.py', 'native_clock_transport.py',
                  'native_clock_gate.py', 'simulator_clock_sync.py', 'clocked_timesync_exchange.py',
                  'coverage_cpu_partition.py', 'interpreter_timing.py', 'fast_mapping_worker.py',
                  'fast_mapping_geometry.c', 'native_clock_reader.cpp', 'udp_arrival_probe.py',
                  'rear_seam.py', 'rear_seam_worker.py')))
