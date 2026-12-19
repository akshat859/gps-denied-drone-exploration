"""Independently score clocked pose and final command admission in a SITL hover."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

from drone_inspection.clearance import read_trajectory
from drone_inspection.gps_denied_hover import interpolate_position
from drone_inspection.replay import timestamp_ns
from drone_inspection.sitl_route import ned_delta
from gazebo.analyze_lidar_admission import audit_rows, native_observations
from gazebo.analyze_pose_receiver_trace import join_stages, parse_pose_line
from gazebo.capture_clocked_hover import reset_ready


def command_join(mission, events):
    commands = [event for event in events if event['kind'] == 'command_api_completed'
        and event['command'] not in (21, 511) and not (event['command'] == 400 and event['params'][0] == 0)]
    wire = [row for row in mission if row['name'] == 'command_long_send']
    matched_arms = []
    if len(commands) != len(wire):
        return False, matched_arms
    for command, row in zip(commands, wire, strict=True):
        if not row['host_ns'] <= command['started_host_ns'] <= command['completed_host_ns'] <= row['send_completed_host_ns']:
            return False, matched_arms
        if command['command'] == 400 and command['params'][0] > 0:
            proof = row['admission'].get('arm')
            if (not proof or not row['admission']['host_ns'] <= proof['checked_host_ns'] <= row['host_ns']
                    or not reset_ready(proof['reset'], proof['checked_host_ns'])
                    or not reset_ready(proof['reset'], row['host_ns'])):
                return False, matched_arms
            matched_arms.append(proof)
    return bool(matched_arms), matched_arms


def audit(run, lifecycle_path):
    from pyulog import ULog

    def read(name):
        return json.loads((run / name).read_text())

    capture = read('capture-events.json')
    protocol = read('declared-protocol.json')
    gate = read('clock-command-gate.json')
    transport = read('offboard-transport.json')
    hover = read('hover_events.json') if (run / 'hover_events.json').is_file() else {}
    supervised = json.loads(lifecycle_path.read_text())
    events = [json.loads(line) for line in (run / 'live-events.jsonl').read_text().splitlines()]
    activated = [row['observed_host_ns'] for row in events if row['kind'] == 'study_activated']
    poses, mission = gate['wire_poses'], gate['wire_mission']
    stop = transport['stop_request']
    activation = activated[0] if len(activated) == 1 else math.inf
    inhibit = stop['enqueued_host_ns'] if stop else None
    observations = native_observations(read('native-clock-records.json'))
    healthy_pose_case = capture['case'] == 'diagnostic_silence' and protocol.get('healthy_pose_during_injected_silence')
    failures = audit_rows(poses, [], observations, activation, None if healthy_pose_case else inhibit)
    failures += audit_rows([], mission, observations, activation, inhibit)
    command_ok, arms = command_join(mission, events)
    guarded_counts = Counter(row['name'] for row in mission if row['name'] != 'command_long_send')
    expected = {name: count for name, count in transport['messages_sent'].items()
        if name not in ('heartbeat_send', 'timesync_send', 'command_long_send', 'supervisor_land', 'odometry_send')}
    counts_ok = guarded_counts == expected and len(poses) == transport['messages_sent'].get('odometry_send', 0)

    log_path = run / 'flight.ulg'
    log = ULog(str(log_path), ['vehicle_visual_odometry', 'estimator_status_flags',
        'vehicle_local_position', 'vehicle_land_detected'])
    visual = next((data.data for data in log.data_list if data.name == 'vehicle_visual_odometry' and data.multi_id == 0), None)
    logged = {}
    duplicates = 0
    if visual is not None:
        for index, stamp in enumerate(visual['timestamp_sample']):
            key = (int(stamp), int(visual['timestamp'][index]))
            duplicates += key in logged
            logged[key] = tuple(float(visual[f'position[{axis}]'][index]) for axis in range(3))
    console = (run / 'px4.log').read_text(errors='replace').splitlines()
    records = [row for line in console if (row := parse_pose_line(line)) is not None]
    pairs, untracked = join_stages(poses, records, [])
    unexplained = set(logged)
    missing = []
    errors = []
    truth = read_trajectory(run / 'poses.jsonl', complete_lines_only=True)
    origin = interpolate_position(truth, hover['lidar_origin_ns']) if hover.get('lidar_origin_ns') is not None else None
    scan_times = set()
    with (run / 'scans.jsonl').open() as scans:
        for line in scans:
            if line.endswith('\n'):
                scan_times.add(timestamp_ns(json.loads(line)) // 1000)
    for row in pairs:
        publication = row['published']
        acquisition = row['acquisition_us']
        if publication is None:
            missing.append(acquisition)
            continue
        key = (publication['sample_us'], publication['publication_us'])
        if key not in unexplained or math.dist(logged[key], publication['position']) > 1e-6:
            missing.append(acquisition)
        else:
            unexplained.remove(key)
        point = interpolate_position(truth, acquisition * 1000)
        if point is not None and origin is not None:
            ned = ned_delta(tuple(a - b for a, b in zip(point, origin, strict=True)))
            errors.append(math.dist(publication['position'], ned))
    checks = dict(original_lifecycle_qualified=supervised['qualification_passed'],
        final_clock_admission=bool(poses and mission and not failures and counts_ok),
        final_arm_reset_and_command_evidence=command_ok,
        real_acquisition_timestamps=bool(pairs) and all(row['acquisition_us'] in scan_times for row in pairs),
        full_native_pose_lineage=bool(pairs) and all(row['lineage_valid'] for row in pairs) and not untracked,
        complete_exact_pose_ulog=bool(pairs) and not missing and not unexplained and not duplicates,
        whole_lifecycle_lidar_error=len(errors) == len(poses) > 0 and max(errors) <= .150,
        capture_completed=capture['completed'] and capture['source_hashes_unchanged'])
    pose_updates_after_inhibit = sum(row['send_host_ns'] > inhibit for row in poses) if inhibit is not None else 0
    if healthy_pose_case:
        checks['healthy_pose_feed_during_fault_landing'] = pose_updates_after_inhibit > 0
        phase_start = next((row['simulation_ms'] * 1000 for row in events
                            if row['kind'] == 'diagnostic_feed_suppressed'), None)
        native_land = supervised['mode_timing'].get('native_land_command_us')
        landed = log.get_dataset('vehicle_land_detected').data
        touchdown = next((int(t) for t, value in zip(landed['timestamp'], landed['landed'], strict=True)
                          if native_land is not None and t >= native_land and value), None)
        flags = log.get_dataset('estimator_status_flags').data
        local = log.get_dataset('vehicle_local_position').data
        fusion = [bool(value) for t, value in zip(flags['timestamp'], flags['cs_ev_pos'], strict=True)
                  if phase_start is not None and touchdown is not None and phase_start <= t < touchdown]
        positions = [bool(xy and z) for t, xy, z in zip(local['timestamp'], local['xy_valid'], local['z_valid'], strict=True)
                     if phase_start is not None and touchdown is not None and phase_start <= t < touchdown]
        checks['healthy_navigation_through_fault_touchdown'] = bool(fusion and positions and all(fusion) and all(positions))
    inputs = [run / name for name in ('capture-events.json', 'clock-command-gate.json', 'offboard-transport.json',
        'live-events.jsonl', 'native-clock-records.json', 'px4.log', 'poses.jsonl', 'scans.jsonl', 'hover_events.json',
        'declared-protocol.json')]
    return dict(clocked_hover_qualified=all(checks.values()), checks=checks, failures=failures,
        pose_sends=len(poses), pose_ulog_matches=len(poses) - len(missing), missing_pose_acquisitions_us=missing,
        untracked_ulog_pose_pairs=sorted(unexplained), max_native_pose_error_m=max(errors, default=None),
        guarded_mission_sends=len(mission), arming_proofs=arms, pose_updates_after_mission_inhibition=pose_updates_after_inhibit,
        input_sha256={str(path): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in [*inputs, log_path, lifecycle_path] if path.is_file()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--lifecycle', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.run, args.lifecycle)
    with args.output.open('x', encoding='utf-8') as output:
        json.dump(report, output, indent=2)
        output.write('\n')
