"""Check a planned logger stop against native queue snapshots and source IMU."""
import argparse
import hashlib
import json
from pathlib import Path

from gazebo.analyze_logger_boundaries import TOPICS
from gazebo.lifecycle_imu_audit import audit as audit_imu


FINAL_TOPICS = (*TOPICS, 'vehicle_imu')


def parse_drain(line):
    _, marker, payload = line.partition('ULOGDRAIN,')
    if not marker:
        return None
    name, *parts = payload.strip().split(',')
    if name not in FINAL_TOPICS or len(parts) != 8:
        raise ValueError(f'Malformed final topic drain record {line.rstrip()}')
    keys = ('snapshot_begin_ns', 'snapshot_end_ns', 'ready', 'pending', 'copied', 'complete', 'first_us', 'last_us')
    return dict(topic=name, **dict(zip(keys, map(int, parts))))


def audit_topics(records, logged, requested, sampling_exit):
    checks = {}
    for name in FINAL_TOPICS:
        rows = [row for row in records if row['topic'] == name]
        row = rows[0] if len(rows) == 1 else None
        timestamps = logged.get(name, ())
        suffix = []
        if row is not None and row['copied'] > 0:
            suffix = [int(stamp) for stamp in timestamps[-row['copied']:]]
        span = [suffix[0], suffix[-1]] if suffix else [0, 0]
        passed = bool(row and requested <= row['snapshot_begin_ns'] <= row['snapshot_end_ns'] <= sampling_exit
            and row['ready'] == row['complete'] == 1 and row['pending'] == row['copied'] == len(suffix)
            and span == [row['first_us'], row['last_us']])
        checks[name] = dict(native=rows, ulog_drained_suffix_us=suffix, queue_snapshot_complete=passed)
    return checks


def estimator_reads(lines):
    for line in lines:
        _, marker, payload = line.partition('SUPERVISOR,P,')
        if marker:
            host, sample, _ = payload.split(',', 2)
            yield dict(host_ns=int(host), sample_us=int(sample))


def audit(run, strict_path, logger_path, output):
    from pyulog import ULog

    def read(path):
        return json.loads(path.read_text())

    capture_path = run / 'capture-events.json'
    inhibit_path = run / 'planned-send-inhibition.json'
    wire_path = run / 'clock-command-gate.json'
    console = run / 'px4.log'
    sensor = run / 'gazebo-imu.log'
    capture, inhibit, wire, strict, logger = map(read, (capture_path, inhibit_path, wire_path, strict_path, logger_path))
    generation, = logger['native_generations']
    pending = logger['planned_stop']['command']
    ends = [event['host_ns'] for event in generation['lifecycle'] if event['stage'] == 'sampling_exit']
    sampling_exit = ends[0] if len(ends) == 1 else 0
    ulgs = [run / 'ulog' / name for name in capture['ulog_files']]
    ulg, = ulgs
    log = ULog(str(ulg), list(FINAL_TOPICS))
    topics = {data.name: data.data['timestamp'] for data in log.data_list if data.multi_id == 0}
    lines = console.read_text(errors='replace').splitlines()
    records = [parsed for line in lines if (parsed := parse_drain(line)) is not None]
    topic_checks = audit_topics(records, topics, pending.get('requested_host_ns', 0), sampling_exit)
    queue_complete = all(check['queue_snapshot_complete'] for check in topic_checks.values())
    closed = inhibit.get('transport_closed_host_ns')
    sends = wire['wire_mission'] + wire['wire_poses']
    quiesced = bool(sends and closed and inhibit['host_ns'] <= closed <= pending.get('requested_host_ns', 0)
        and all(row['send_completed_host_ns'] <= inhibit['host_ns'] for row in sends))

    strict_end = strict['imu_audit']['window_end_us']
    tail = [row for row in estimator_reads(lines) if row['sample_us'] > strict_end]
    snapshots = topic_checks['sensor_combined']['native']
    begin = snapshots[0]['snapshot_begin_ns'] if len(snapshots) == 1 else 0
    end = snapshots[0]['snapshot_end_ns'] if len(snapshots) == 1 else 0
    required = [row for row in tail if row['host_ns'] <= begin]
    combined = set(topics.get('sensor_combined', ()))
    missing_pre_snapshot = [row for row in required if row['sample_us'] not in combined]
    missing_during_snapshot = [row for row in tail if begin < row['host_ns'] <= end and row['sample_us'] not in combined]
    later = [row for row in tail if row['host_ns'] > end and row['sample_us'] not in combined]
    tail_imu = None
    if queue_complete:
        common_end_host_ns = min(topic_checks[name]['native'][0]['snapshot_begin_ns']
                                 for name in FINAL_TOPICS if name != 'vehicle_visual_odometry')
        common_tail = [row['sample_us'] for row in tail if row['host_ns'] <= common_end_host_ns]
    else:
        common_tail = []
    if common_tail:
        folder = output / 'tail-imu-audit'
        folder.mkdir()
        tail_imu = audit_imu(log, run, folder, strict_end + 1, max(common_tail))
    passed = (strict['unarmed_measured_lidar_qualified'] and logger['planned_stop']['native_drain_during_owned_stop']
        and generation['all_queue_summaries_agree'] and quiesced and queue_complete and not missing_pre_snapshot
        and not missing_during_snapshot and tail_imu is not None and tail_imu['original_raw_and_integrated_checks_passed'])
    inputs = (capture_path, inhibit_path, wire_path, console, sensor, ulg, strict_path, logger_path)
    return dict(planned_boundary_qualified=passed, guarded_sends_quiesced=quiesced, queue_snapshot_complete=queue_complete,
        original_strict_qualified=strict['unarmed_measured_lidar_qualified'], topics=topic_checks,
        guarded_sends=len(sends), tail_estimator_rows=len(tail), missing_before_snapshot=missing_pre_snapshot,
        missing_during_snapshot=missing_during_snapshot, missing_after_snapshot=later, strict_tail_imu_audit=tail_imu,
        input_sha256={str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in inputs})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--strict', type=Path, required=True)
    parser.add_argument('--logger', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    result = audit(args.run, args.strict, args.logger, args.output)
    (args.output / 'qualification.json').write_text(json.dumps(result, indent=2) + '\n')
