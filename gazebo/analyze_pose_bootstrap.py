"""Compare SITL topic preparation, first real pose and full ULog pose contents."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

from gazebo.analyze_pose_receiver_trace import parse_pose_line


def parse_advertisement(line):
    _, marker, payload = line.partition('POSEBOOT,A,')
    if not marker:
        return None
    host, simulation, success = map(int, payload.strip().split(','))
    return dict(host_ns=host, simulation_us=simulation, success=success)


def check_generation(advertisements, registrations, publications, logged):
    prepared = len(advertisements) == 1 and advertisements[0]['success'] == 1
    registered = len(registrations) == 1 and registrations[0]['added'] == 1
    first = publications[0] if publications else None
    ordered = bool(prepared and registered and advertisements[0]['host_ns'] < registrations[0]['host_ns']
        and (first is None or registrations[0]['host_ns'] < first['host_ns']))
    seen = Counter(logged)
    native = Counter((row['publication_us'], row['sample_us']) for row in publications if row['published'] == 1)
    missing = sorted((native - seen).elements())
    extra = sorted((seen - native).elements())
    failures = [row for row in publications if row['published'] != 1]
    return dict(advertisements=advertisements, registrations=registrations,
        first_native_publication=first, ordered_startup=ordered,
        registration_lead_wall_ms=(first['host_ns'] - registrations[0]['host_ns']) / 1e6
            if first and registered else None,
        native_publications=sum(native.values()), ulog_samples=sum(seen.values()),
        missing_timestamp_pairs=missing, extra_timestamp_pairs=extra, failed_publications=failures,
        bootstrap_complete=ordered and not missing and not extra and not failures)


def audit(run, strict_path, receiver_path, logger_path):
    from pyulog import ULog

    def read(path):
        return json.loads(path.read_text())

    capture = run / 'capture-events.json'
    ulog_paths = [run / 'ulog' / name for name in read(capture)['ulog_files']]
    strict = read(strict_path)
    receiver = read(receiver_path)
    logger = read(logger_path)
    results = []
    inputs = [capture, strict_path, receiver_path, logger_path, *ulog_paths]
    for generation in logger['native_generations']:
        console = run / generation['console']
        inputs.append(console)
        paths = [path for path in ulog_paths if path.name == generation['ulog']]
        if len(paths) != 1:
            raise ValueError(f'Expected one ULog for {console.name}')
        lines = console.read_text(errors='replace').splitlines()
        advertisements = [row for line in lines if (row := parse_advertisement(line)) is not None]
        publications = [row for line in lines if (row := parse_pose_line(line)) is not None and row['stage'] == 'P']
        log = ULog(str(paths[0]), ['vehicle_visual_odometry'])
        stamps = [(int(timestamp), int(sample)) for data in log.data_list if data.multi_id == 0
            for timestamp, sample in zip(data.data['timestamp'], data.data['timestamp_sample'])]
        result = check_generation(advertisements,
            generation['topics']['vehicle_visual_odometry']['registrations'], publications, stamps)
        results.append(dict(console=console.name, ulog=paths[0].name, **result))

    planned = logger.get('planned_stop', {}).get('native_drain_during_owned_stop', False)
    expected_generations = {'clean': 1, 'clock_rewind': 1, 'native_restart': 2}[strict['case']]
    bootstrapped = (len(results) == expected_generations and all(row['bootstrap_complete'] for row in results)
        and results[0]['native_publications'] > 0 and all(row['native_publications'] == 0 for row in results[1:]))
    return dict(case=strict['case'], generations=results, bootstrapped=bootstrapped,
        planned_logger_stop_observed=planned, writer_and_file_agree=bool(results) and all(
            row['all_queue_summaries_agree'] for row in logger['native_generations']),
        every_wire_pose_has_valid_native_publication=receiver['every_wire_pose_has_valid_native_publication'],
        original_strict_qualified=strict['unarmed_measured_lidar_qualified'], original_failed_checks=strict['failed_checks'],
        input_sha256={str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in inputs})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--strict', type=Path, required=True)
    parser.add_argument('--receiver', type=Path, required=True)
    parser.add_argument('--logger', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.run, args.strict, args.receiver, args.logger)
    with args.output.open('x', encoding='utf-8') as output:
        json.dump(report, output, indent=2)
        output.write('\n')
