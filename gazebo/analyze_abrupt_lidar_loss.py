"""Separate native packet lineage and fail-closed behavior from crash ULog scoring."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import signal

from gazebo.analyze_imu_delivery import stamp_us
from gazebo.analyze_pose_receiver_trace import join_stages, parse_pose_line


def account_poses(wire, records, logged, requested_ns, latch_ns):
    joined, untracked = join_stages(wire, records, logged)
    pre_loss = []
    terminal = []
    after_latch = []
    for sent, row in zip(wire, joined, strict=True):
        entered = sent['send_host_ns']
        completed = sent['send_completed_host_ns']
        row['send_completed_host_ns'] = completed
        if entered > latch_ns or completed > latch_ns:
            after_latch.append(row)
        elif completed < requested_ns:
            pre_loss.append(row)
        else:
            received = row['received']
            row['decode_consistent_if_observed'] = received is None or (
                received['system'] == 255 and received['component'] == 190 and entered <= received['host_ns']
                and math.dist(sent['position_ned_m'], received['position']) < 1e-6)
            terminal.append(row)
    missing_before_loss = [row for row in pre_loss if not row['lineage_valid']]
    allowed_terminal = ('no_native_decode_record', 'decoded_without_publication_record')
    bad_terminal = [row for row in terminal if not row['decode_consistent_if_observed'] or (
        not row['lineage_valid'] and row['classification'] not in allowed_terminal)]
    return dict(before_loss_sends=len(pre_loss), terminal_sends=terminal, after_latch_sends=after_latch,
        all_pre_loss_native_qualified=bool(pre_loss) and not missing_before_loss,
        incomplete_pre_loss_native=missing_before_loss, inconsistent_terminal_native=bad_terminal,
        untracked_native_records=untracked, ulog_omissions=[row for row in joined if row['ulog'] is None],
        native_stage_counts=dict(Counter(row['classification'] for row in joined)))


def check_estimator_window(source, reads, begin, end):
    stamps = [stamp for stamp in source if begin <= stamp <= end]
    window_reads = [(stamp, a, g) for stamp, a, g in reads if begin <= stamp <= end]
    source_counts = Counter(stamps)
    native_counts = Counter(stamp for stamp, _, _ in window_reads)
    missing = sorted((source_counts - native_counts).elements())
    extra = sorted((native_counts - source_counts).elements())
    invalid_dt = [stamp for stamp, accel, gyro in window_reads if accel != 4000 or gyro != 4000]
    source_regular = (bool(stamps) and stamps[0] - begin < 4000 and end - stamps[-1] < 4000
        and all(b - a == 4000 for a, b in zip(stamps, stamps[1:])))
    return dict(qualified=source_regular and not missing and not extra and not invalid_dt,
        start_us=begin, end_us=end, source_rows=len(stamps), estimator_rows=len(window_reads),
        missing_estimator_stamps=missing, unexpected_estimator_stamps=extra, invalid_integration_stamps=invalid_dt)


def audit(run, strict_dir, admission_file):
    def read(path):
        return json.loads(path.read_text())

    paths = {name: run / name for name in ('abrupt-controller-loss.json', 'measured-lidar-study.json',
        'capture-events.json', 'clock-command-gate.json', 'offboard-transport.json', 'live-events.jsonl',
        'px4.log', 'px4-restart.log', 'gazebo-imu.log')}
    loss, study, capture, gate, transport = (read(paths[name]) for name in ('abrupt-controller-loss.json',
        'measured-lidar-study.json', 'capture-events.json', 'clock-command-gate.json', 'offboard-transport.json'))
    evidence_paths = list(paths.values()) + [admission_file]
    qualification = strict_dir / 'qualification.json'
    strict = read(qualification) if qualification.is_file() else None
    matches_file = strict_dir / 'matched-measurements.json'
    matched = read(matches_file) if matches_file.is_file() else []
    evidence_paths.extend(path for path in (qualification, matches_file) if path.is_file())
    console = paths['px4.log'].read_text(errors='replace').splitlines()
    replacement_lines = paths['px4-restart.log'].read_text(errors='replace').splitlines()
    old_records = [parsed for line in console if (parsed := parse_pose_line(line)) is not None]
    new_records = [parsed for line in replacement_lines if (parsed := parse_pose_line(line)) is not None]
    stop = transport['stop_request']
    latch = stop['enqueued_host_ns'] if stop else 0
    time_loss = loss['requested_host_ns']
    poses = account_poses(gate['wire_poses'], old_records, matched, time_loss, latch)
    start = next(row['simulation_ms'] for line in paths['live-events.jsonl'].read_text().splitlines()
                 if (row := json.loads(line))['kind'] == 'study_activated')
    samples = []
    with paths['gazebo-imu.log'].open() as stream:
        for line in stream:
            samples.append(stamp_us(json.loads(line)['header']['stamp']))
    reads = []
    for line in console:
        _, marker, payload = line.partition('SUPERVISOR,P,')
        if marker:
            _, stamp, accel, gyro, _ = map(int, payload.split(','))
            reads.append((stamp, accel, gyro))
    imu = check_estimator_window(samples, reads, start * 1000, study['injection']['simulation_ms'] * 1000 - 4000)
    restart = loss['replacement']
    first_heartbeat = study['first_replacement_heartbeat_ns']
    checks = dict(owned_process_lost=capture['px4_pid'] == loss['old_pid'] == restart['old_pid']
        and loss['exit_code'] == restart['old_exit_code'] == -signal.SIGKILL and restart['old_pid'] != restart['new_pid'],
        latch_before_replacement=bool(stop and first_heartbeat is not None and stop['reason'] == 'native_clock_transport_closed'
            and time_loss <= stop['detected_host_ns'] <= latch <= loss['replacement_requested_host_ns']
            <= restart['started_host_ns'] <= first_heartbeat),
        land_api_within_limit=0 <= transport.get('detection_to_land_api_ms', float('inf')) <= 50,
        replacement_inhibited=transport['qualification'] == 'LATCHED' and study['replacement_heartbeats'] >= 2
            and study['controller']['route_rejections'] > 5 and not new_records,
        no_pose_or_setpoint_after_latch=bool(latch) and not poses['after_latch_sends']
            and all(row['send_completed_host_ns'] <= latch for row in gate['wire_mission']),
        all_sends_have_admission=read(admission_file)['all_guarded_sends_audited'],
        complete_pre_loss_pose_evidence=poses['all_pre_loss_native_qualified'] and not poses['untracked_native_records'],
        terminal_native_evidence_consistent=not poses['inconsistent_terminal_native'],
        pre_loss_native_imu_continuous=imu['qualified'],
        capture_unarmed_and_complete=capture['completed'] and capture['controller_error'] is None
            and not capture.get('observer_finish_error') and not capture['controller_armed_at_return']
            and not transport['arming_allowed'] and study['controller']['arming_requests'] == 0)
    return dict(loss_response_qualified=all(checks.values()), checks=checks, pose_evidence=poses,
        estimator_imu_evidence=imu, ulog_scored=strict is not None,
        original_strict_qualified=strict['unarmed_measured_lidar_qualified'] if strict else None,
        original_failed_checks=strict['failed_checks'] if strict else None,
        original_ulog_imu_evidence=strict['imu_audit'] if strict else None,
        land_ack=transport['land_ack'], loss=loss,
        input_sha256={str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in evidence_paths})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--strict', type=Path, required=True)
    parser.add_argument('--admission', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.run, args.strict, args.admission)
    with args.output.open('x', encoding='utf-8') as output:
        json.dump(report, output, indent=2)
        output.write('\n')
