"""Diagnose retained ULog boundaries and diagnostic transport timing."""
import argparse
import hashlib
import json
from pathlib import Path


TOPICS = ('vehicle_visual_odometry', 'sensor_accel', 'sensor_gyro', 'sensor_combined')


def parse_logger_line(line):
    _, marker, payload = line.partition('ULOGTRACE,')
    if not marker:
        return None
    stage, host, simulation, *fields = payload.strip().split(',')
    event = dict(stage=stage, host_ns=int(host), simulation_us=int(simulation))
    if stage == 'register' and len(fields) == 2 and fields[1] in ('0', '1'):
        topic, added = fields
        event.update(topic=topic, added=int(added))
    elif stage == 'summary' and len(fields) == 6:
        topic, *values = fields
        keys = ('registered', 'accepted', 'rejected', 'first_timestamp_us', 'last_timestamp_us')
        event.update(topic=topic, **dict(zip(keys, map(int, values))))
    elif stage not in ('start', 'sampling_exit', 'writer_stopped') or fields:
        raise ValueError(f'Malformed logger trace: {line.rstrip()}')
    if 'topic' in event and event['topic'] not in TOPICS:
        raise ValueError(f'Unexpected logger trace topic: {event["topic"]}')
    return event


def summarize_boundaries(events, logged):
    lifecycle = [event for event in events if 'topic' not in event]
    expected = ['start', 'sampling_exit', 'writer_stopped']
    ordered = [event['stage'] for event in lifecycle] == expected and all(
        left['host_ns'] <= right['host_ns'] for left, right in zip(events, events[1:]))
    topics = {}
    for name in TOPICS:
        records = [event for event in events if event.get('topic') == name]
        registrations = [event for event in records if event['stage'] == 'register']
        summaries = [event for event in records if event['stage'] == 'summary']
        summary = summaries[0] if len(summaries) == 1 else None
        timestamps = logged.get(name, ())
        logged_span = [int(timestamps[0]), int(timestamps[-1])] if len(timestamps) else [0, 0]
        agrees = bool(summary and ordered and len(registrations) <= 1
            and summary['registered'] == sum(event['added'] for event in registrations)
            and summary['registered'] == bool(len(timestamps)) and summary['rejected'] == 0
            and summary['accepted'] == len(timestamps)
            and [summary['first_timestamp_us'], summary['last_timestamp_us']] == logged_span
            and lifecycle[1]['host_ns'] <= summary['host_ns'] <= lifecycle[2]['host_ns']
            and all(lifecycle[0]['host_ns'] <= event['host_ns'] <= lifecycle[1]['host_ns']
                    for event in registrations))
        topics[name] = dict(registrations=registrations, summaries=summaries, ulog_count=len(timestamps),
            first_ulog_timestamp_us=logged_span[0], last_ulog_timestamp_us=logged_span[1],
            queue_and_file_agree=agrees)
    return dict(lifecycle=lifecycle, complete_lifecycle=ordered, topics=topics,
        all_queue_summaries_agree=all(topic['queue_and_file_agree'] for topic in topics.values()))


def diagnostic_timing(imu_rows, clock_rows, start, end, fault):
    def imu_row(row):
        _, kind, emitted, _ = row['record'].split(',', 3)
        return dict(kind=kind, emit_ns=int(emitted), read_ns=row['received_host_ns'],
                    process_ns=row['processed_host_ns'])

    imu = [imu_row(row) for row in imu_rows if not row['suppressed']]
    clock = [dict(emit_ns=int(row['record'].split(',')[2]), observer_ns=row['host_ns'])
             for row in clock_rows if not row['suppressed']]
    imu = [row for row in imu if start <= row['emit_ns'] <= end]
    clock = [row for row in clock if start <= row['emit_ns'] <= end]

    def peak(rows, first, last):
        row = max(rows, key=lambda row: row[last] - row[first], default=None)
        return None if row is None else dict(row, delay_ms=(row[last] - row[first]) / 1e6,
            emitted_relative_to_fault_ms=(row['emit_ns'] - fault) / 1e6 if fault is not None else None)

    def around_fault(rows, stage):
        if fault is None:
            return None
        before = max((row[stage] for row in rows if row[stage] <= fault), default=None)
        after = min((row[stage] for row in rows if row[stage] > fault), default=None)
        return dict(last_before_ns=before, first_after_ns=after,
            gap_ms=(after - before) / 1e6 if before is not None and after is not None else None)

    estimator = [row for row in imu if row['kind'] == 'P']
    return dict(imu_count=len(imu), imu_estimator_count=len(estimator), clock_count=len(clock), first_fault_ns=fault,
        imu_emit_to_read=peak(imu, 'emit_ns', 'read_ns'),
        imu_read_to_process=peak(imu, 'read_ns', 'process_ns'),
        imu_emit_to_process=peak(imu, 'emit_ns', 'process_ns'),
        clock_emit_to_observer=peak(clock, 'emit_ns', 'observer_ns'),
        estimator_fault_edges={stage: around_fault(estimator, stage)
                               for stage in ('emit_ns', 'read_ns', 'process_ns')},
        clock_fault_edges={stage: around_fault(clock, stage) for stage in ('emit_ns', 'observer_ns')})


def audit_run(run, with_logger):
    def read(name):
        return json.loads((run / name).read_text())

    def read_lines(name):
        with (run / name).open() as stream:
            return [json.loads(line) for line in stream]

    events = read_lines('live-events.jsonl')
    start = next(event['observed_host_ns'] for event in events if event['kind'] == 'study_activated')
    end = next(event['observed_host_ns'] for event in events if event['kind'] == 'study_window_closed')
    gate = read('clock-command-gate.json')
    faults = [value for value in (gate['native_view']['fault'], gate['source_view']['first_fault'],
                                  read('live-supervisor.json')['first_fault']) if value]
    fault = min((value.get('host_ns', value.get('observed_host_ns')) for value in faults), default=None)
    result = dict(timing=diagnostic_timing(read_lines('live-telemetry.jsonl'),
        read('native-clock-records.json'), start, end, fault))
    inputs = [run / name for name in ('live-events.jsonl', 'live-telemetry.jsonl', 'native-clock-records.json',
                                    'clock-command-gate.json', 'live-supervisor.json')]
    if with_logger:
        from pyulog import ULog
        from gazebo.analyze_pose_receiver_trace import parse_pose_line

        log_paths = [run / 'px4.log']
        if (run / 'px4-restart.log').exists():
            log_paths.append(run / 'px4-restart.log')
        capture = read('capture-events.json')
        ulog_paths = {run / 'ulog' / name for name in capture['ulog_files']}
        result['native_generations'] = []
        for native in log_paths:
            lines = native.read_text(errors='replace').splitlines()
            marker = 'Opened full log file: '
            opened = {run / 'ulog' / line.split(marker, 1)[1].strip() for line in lines if marker in line}
            if len(opened) != 1 or not opened <= ulog_paths:
                raise ValueError(f'Expected one distinct captured full ULog for {native.name}')
            ulog = opened.pop()
            ulog_paths.remove(ulog)
            log = ULog(str(ulog), list(TOPICS))
            datasets = {data.name: data.data for data in log.data_list if data.multi_id == 0}
            logged = {name: data['timestamp'] for name, data in datasets.items()}
            boundaries = summarize_boundaries([row for line in lines if (row := parse_logger_line(line))], logged)
            pose = boundaries['topics']['vehicle_visual_odometry']
            registration = next((row for row in pose['registrations'] if row['added']), None)
            pose_data = datasets.get('vehicle_visual_odometry', {})
            pose_timestamps = set(zip(pose_data.get('timestamp', ()), pose_data.get('timestamp_sample', ())))
            publications = [row for line in lines if (row := parse_pose_line(line)) and row['stage'] == 'P']
            successful = [row for row in publications if row['published'] == 1]
            missing = [row for row in successful if (row['publication_us'], row['sample_us']) not in pose_timestamps]
            exit_host_ns = next((event['host_ns'] for event in boundaries['lifecycle']
                                 if event['stage'] == 'sampling_exit'), None)
            combined_logged = set(logged.get('sensor_combined', ()))
            omitted_near_exit = []
            for line in lines:
                _, marker, payload = line.partition('SUPERVISOR,P,')
                if marker:
                    observed, sample, _ = payload.split(',', 2)
                    if (exit_host_ns is not None and abs(int(observed) - exit_host_ns) <= 1_000_000_000
                            and int(sample) not in combined_logged):
                        omitted_near_exit.append(dict(estimator_read_host_ns=int(observed), sample_us=int(sample),
                            read_relative_to_logger_exit_wall_ms=(int(observed) - exit_host_ns) / 1e6))
            boundaries.update(console=native.name, ulog=ulog.name,
                logger_registration_relative_to_first_publication_wall_ms=(
                    (registration['host_ns'] - successful[0]['host_ns']) / 1e6 if registration and successful else None),
                pose_publications_missing_from_ulog=missing,
                failed_pose_publications=[row for row in publications if row['published'] != 1],
                estimator_reads_missing_from_ulog_within_one_wall_second_of_sampling_exit=omitted_near_exit)
            result['native_generations'].append(boundaries)
            inputs.extend((native, ulog))
        if ulog_paths:
            raise ValueError('Captured ULog files remain unpaired')
        inputs.append(run / 'capture-events.json')
        protocol = read('declared-protocol.json')
        if protocol.get('planned_logger_stop'):
            command = read('planned-logger-stop.json')
            lifecycle = result['native_generations'][0]['lifecycle']
            result['planned_stop'] = dict(command=command,
                native_drain_during_owned_stop=bool(len(log_paths) == 1
                    and result['native_generations'][0]['complete_lifecycle']
                    and command.get('returncode') == 0 and command.get('owned_px4_still_alive')
                    and command['owned_px4_pid'] == capture['px4_pid']
                    and command['requested_host_ns'] <= lifecycle[1]['host_ns'] <= lifecycle[2]['host_ns']
                    <= command['completed_host_ns']))
            inputs.extend((run / 'planned-logger-stop.json', run / 'declared-protocol.json'))
    result['input_sha256'] = {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in inputs}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--with-logger', action='store_true')
    args = parser.parse_args()
    result = audit_run(args.run, args.with_logger)
    with args.output.open('x', encoding='utf-8') as output:
        json.dump(result, output, indent=2)
        output.write('\n')


if __name__ == '__main__':
    main()
