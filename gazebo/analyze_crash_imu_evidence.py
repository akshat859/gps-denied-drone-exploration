"""Audit crash-surviving native IMU values without changing the original ULog score."""
import argparse
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import struct

from gazebo.analyze_imu_delivery import float_key, stamp_us


RECORD = struct.Struct('<QQQ6f4I')
STREAMS = ('raw', 'integrator', 'estimator')


@dataclass(frozen=True)
class Sample:
    sample_us: int
    publication_us: int
    host_ns: int
    accel: tuple
    gyro: tuple
    sequence: int
    status: int
    accel_dt: int
    gyro_dt: int


def read_samples(data):
    if not data or len(data) % RECORD.size:
        raise ValueError('Missing or truncated native IMU evidence')
    samples = {}
    for position, fields in enumerate(RECORD.iter_unpack(data), 1):
        sample = Sample(*fields[:3], fields[3:6], fields[6:9], *fields[9:])
        if (sample.sequence != position or not sample.host_ns or sample.sample_us in samples
                or not all(map(math.isfinite, (*sample.accel, *sample.gyro)))):
            raise ValueError(f'Duplicate, corrupt or nonsequential native IMU evidence at record {position}')
        samples[sample.sample_us] = sample
    return samples


def raw_source(path, begin, end):
    result = {}
    with path.open() as stream:
        for line in stream:
            message = json.loads(line)
            stamp = stamp_us(message['header']['stamp'])
            if begin <= stamp <= end:
                if stamp in result:
                    raise ValueError(f'Duplicate Gazebo sample timestamp {stamp}')
                accel, gyro = (message[key] for key in ('linearAcceleration', 'angularVelocity'))
                result[stamp] = tuple(float_key(vector.get('x', 0), -vector.get('y', 0), -vector.get('z', 0))
                    for vector in (accel, gyro))
    return result


def audit_streams(streams, source, begin, end, cutoff):
    ordered = sorted(source)
    source_complete = bool(ordered and ordered[0] - begin < 4000 and end - ordered[-1] < 4000
        and all(b - a == 4000 for a, b in zip(ordered, ordered[1:])))
    checks = {}
    for name, samples in streams.items():
        initial = {stamp: row for stamp, row in samples.items() if begin <= stamp <= end}
        missing = sorted(source.keys() - initial.keys())
        unexpected = sorted(initial.keys() - source.keys())
        invalid = []
        for stamp in source.keys() & initial.keys():
            row = initial[stamp]
            valid = (cutoff is None or row.host_ns < cutoff)
            if name == 'raw':
                valid = valid and row.status == 3 and row.publication_us == stamp and (
                    float_key(*row.accel), float_key(*row.gyro)) == source[stamp]
            else:
                valid = valid and row.status == 1 and row.accel_dt == row.gyro_dt == 4000
                if name == 'integrator':
                    valid = valid and row.publication_us >= stamp
            if not valid:
                invalid.append(stamp)
        checks[name] = dict(window_rows=len(initial), missing_us=missing, unexpected_us=unexpected,
            invalid_us=sorted(invalid), complete=source_complete and not missing and not unexpected and not invalid)
    return checks


def audit_ulog(log, streams, source):
    result = {}
    for name, stream, time, fields, dt_fields in (
        ('sensor_accel', 'raw', 'timestamp_sample', ('x', 'y', 'z'), None),
        ('sensor_gyro', 'raw', 'timestamp_sample', ('x', 'y', 'z'), None),
        ('vehicle_imu', 'integrator', 'timestamp_sample', ('delta_velocity', 'delta_angle'),
            ('delta_velocity_dt', 'delta_angle_dt')),
        ('sensor_combined', 'estimator', 'timestamp', ('accelerometer_m_s2', 'gyro_rad'),
            ('accelerometer_integral_dt', 'gyro_integral_dt')),
    ):
        data = log.get_dataset(name).data
        seen = set()
        mismatch = []
        for index, stamp in enumerate(data[time]):
            stamp = int(stamp)
            if stamp not in source:
                continue
            native = streams[stream].get(stamp)
            if native is None or stamp in seen:
                mismatch.append(stamp)
                continue
            seen.add(stamp)
            if dt_fields is None:
                vector = native.accel if name == 'sensor_accel' else native.gyro
                agrees = (float_key(*(data[field][index] for field in fields)) == float_key(*vector)
                    and data['timestamp'][index] == native.publication_us)
            else:
                agrees = (tuple(int(data[field][index]) for field in dt_fields) == (native.accel_dt, native.gyro_dt)
                    and all(float_key(*(data[f'{field}[{axis}]'][index] for axis in range(3))) == float_key(*vector)
                        for field, vector in zip(fields, (native.accel, native.gyro), strict=True)))
                if stream == 'integrator':
                    agrees = agrees and data['timestamp'][index] == native.publication_us
            if not agrees:
                mismatch.append(stamp)
        result[name] = dict(overlap=len(seen), disagreements_us=mismatch,
            missing_from_original_ulog_us=sorted(source.keys() - seen))
    return result


def audit(run, strict_path, boundary_path, admission_path):
    from pyulog import ULog

    def read(path):
        return json.loads(path.read_text())

    capture = run / 'capture-events.json'
    study = run / 'measured-lidar-study.json'
    events_path = run / 'live-events.jsonl'
    source_path = run / 'gazebo-imu.log'
    native = read(capture)
    study_state = read(study)
    strict = read(strict_path)
    boundary = read(boundary_path)
    clean = strict['case'] == 'clean'
    loss = run / 'abrupt-controller-loss.json'
    cutoff = None if clean else read(loss)['requested_host_ns']
    window = strict['imu_audit']
    begin, end = window['window_start_us'], window['window_end_us']
    expected = raw_source(source_path, begin, end)
    original_pid = native['px4_pid']
    paths = {name: run / f'imu-evidence-{original_pid}-{name}.bin' for name in STREAMS}
    streams = {name: read_samples(path.read_bytes()) for name, path in paths.items()}
    checks = audit_streams(streams, expected, begin, end, cutoff)
    ulogs = [run / 'ulog' / name for name in native['ulog_files']]
    logs = [(path, ULog(str(path), ['sensor_accel', 'sensor_gyro', 'vehicle_imu', 'sensor_combined'])) for path in ulogs]
    _, original_log = min(logs, key=lambda item: item[1].start_timestamp)
    overlap = audit_ulog(original_log, streams, expected)
    values_qualified = all(checks[name]['complete'] for name in STREAMS) and all(
        row['overlap'] > 0 and not row['disagreements_us'] for row in overlap.values())
    boundary_passed = boundary['planned_boundary_qualified' if clean else 'loss_response_qualified']
    imu_only_gap = not (set(strict['failed_checks']) - {'raw_and_integrated_imu_complete_in_declared_epoch'})
    events = [json.loads(line) for line in events_path.read_text().splitlines()]
    declared_begin = next(row['simulation_ms'] for row in events if row['kind'] == 'study_activated') * 1000
    declared_end = (next(row['simulation_ms'] for row in events if row['kind'] == 'study_window_closed') * 1000
        if clean else study_state['injection']['simulation_ms'] * 1000 - 4000)
    cutoff_expected = (begin, end) == (declared_begin, declared_end)
    files = [capture, study, events_path, source_path, strict_path, boundary_path, admission_path, *paths.values(), *ulogs]
    if not clean:
        files.append(loss)
    return dict(case=strict['case'], native_crash_evidence_qualified=values_qualified and cutoff_expected
        and boundary_passed and imu_only_gap and read(admission_path)['all_guarded_sends_audited'],
        original_strict_qualified=strict['unarmed_measured_lidar_qualified'], original_failed_checks=strict['failed_checks'],
        original_pid=original_pid, original_window_start_us=begin, original_window_end_us=end,
        source_samples=len(expected), final_boundary_qualified=boundary_passed, stream_checks=checks, ulog_overlap=overlap,
        input_sha256={str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in files})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--strict', type=Path, required=True)
    parser.add_argument('--boundary', type=Path, required=True)
    parser.add_argument('--admission', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = audit(args.run, args.strict, args.boundary, args.admission)
    with args.output.open('x', encoding='utf-8') as output:
        json.dump(result, output, indent=2)
        output.write('\n')
