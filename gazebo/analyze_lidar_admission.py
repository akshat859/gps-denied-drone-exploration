"""Audit the checked clock view for each measured-LiDAR and mission send."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

from gazebo.admitted_lidar_transport import clock_snapshot_ready
from gazebo.simulator_clock_sync import EPOCH_NS, MAX_MEASUREMENT_AGE_NS


def native_observations(rows):
    accepted = {}
    for row in rows:
        if row['suppressed']:
            continue
        sent, session, _, _, sequence, _, _, rtt = map(int, row['record'].split('CLOCKSYNC,S,', 1)[1].split(','))
        if rtt < 10_000:
            accepted[sent, session, row['host_ns']] = sequence
    return accepted


def audit_rows(poses, mission, observations, activation_ns, inhibition_ns):
    failures = []
    for category, rows in (('pose', poses), ('mission', mission)):
        is_mission = category == 'mission'
        for index, row in enumerate(rows):
            admission = row.get('admission')
            if admission is None:
                failures.append(dict(category=category, index=index, reasons=['missing_admission']))
                continue
            native = admission['native']
            source = admission['source']
            checked = admission['host_ns']
            entered = row['host_ns' if is_mission else 'send_host_ns']
            completed = row['send_completed_host_ns']
            observation = observations.get((native['sent_ns'], native['session'], native['received_ns']))
            checks = dict(send_order=checked <= entered <= completed,
                clock_ready_at_admission=clock_snapshot_ready(native, source, checked, mission=is_mission),
                clock_ready_at_entry=clock_snapshot_ready(native, source, entered, mission=is_mission),
                native_observation=observation is not None and native['sequence'] >= 500
                    and observation <= native['sequence'],
                before_inhibition=inhibition_ns is None or entered <= inhibition_ns)
            if is_mission:
                checks.update(activated=activation_ns <= checked,
                    mission_open=admission['qualification'] == row['qualification'] == 'OPEN',
                    wire_identity=admission['name'] == row['name'] and row['native'] == native)
            else:
                simulation = source['sim_ns']
                age = simulation + EPOCH_NS - row['input_sample_us'] * 1000 if simulation is not None else None
                checks.update(measurement_age=age is not None and 0 <= age <= MAX_MEASUREMENT_AGE_NS,
                    wire_identity=admission['name'] == 'odometry_send' and row['native_confirmed'] == native['confirmed']
                    and row['native_session'] == native['session'] and row['native_sequence'] == native['sequence'])
            reasons = [name for name, valid in checks.items() if not valid]
            if reasons:
                failures.append(dict(category=category, index=index, reasons=reasons))
    return failures


def audit(run):
    names = ('clock-command-gate.json', 'native-clock-records.json', 'offboard-transport.json', 'live-events.jsonl')
    gate, clocks, transport = [json.loads((run / name).read_text()) for name in names[:3]]
    events = [json.loads(line) for line in (run / names[3]).read_text().splitlines()]
    activation = next(row['observed_host_ns'] for row in events if row['kind'] == 'study_activated')
    stop = transport['stop_request']
    poses, mission = gate['wire_poses'], gate['wire_mission']
    failures = audit_rows(poses, mission, native_observations(clocks), activation,
        stop['enqueued_host_ns'] if stop else None)
    counts = dict(Counter(row['name'] for row in mission))
    expected = {name: count for name, count in transport['messages_sent'].items()
        if name not in ('heartbeat_send', 'timesync_send', 'command_long_send', 'supervisor_land', 'odometry_send')}
    counts_match = counts == expected and len(poses) == transport['messages_sent'].get('odometry_send', 0)
    return dict(case=gate['case'], all_guarded_sends_audited=bool(poses and mission and counts_match and not failures),
        pose_sends=len(poses), mission_sends=len(mission), transport_counts_match=counts_match, failures=failures,
        input_sha256={name: hashlib.sha256((run / name).read_bytes()).hexdigest() for name in names})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.run)
    with args.output.open('x', encoding='utf-8') as output:
        json.dump(report, output, indent=2)
        output.write('\n')
