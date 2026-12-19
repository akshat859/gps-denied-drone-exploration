"""Summarize recorded PX4 diagnostic delivery stages and the first watchdog fault."""
import argparse
import json
from pathlib import Path


def rows(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def peak(peaks, name, start, finish, record, fault_ns):
    elapsed = finish - start
    previous = peaks.get(name)
    if previous is None or elapsed > previous['elapsed_ns']:
        peaks[name] = dict(elapsed_ns=elapsed, start_host_ns=start, end_host_ns=finish,
                           record=record, spans_first_fault=bool(fault_ns and start <= fault_ns <= finish))


def audit(run):
    supervisor = json.loads((run / 'live-supervisor.json').read_text())
    fault = supervisor['first_fault']
    fault_ns = fault['observed_host_ns'] if fault else None
    overall = {}
    near_fault = {}
    for row in rows(run / 'live-telemetry.jsonl'):
        record = row['record']
        emitted = int(record.split(',', 3)[2])
        received = row['received_host_ns']
        stage = 'console_queued_host_ns' if 'console_queued_host_ns' in row else 'log_flushed_host_ns'
        if row.get(stage) is None:
            continue
        queued = row['before_enqueue_host_ns']
        dequeued = row['dequeued_host_ns']
        processed = row['processed_host_ns']
        stages = [('emit_to_read', emitted, received), (stage.removesuffix('_host_ns'), received, row[stage]),
                  ('reader_before_enqueue', row[stage], queued), ('queue', queued, dequeued),
                  ('worker_after_dequeue', dequeued, processed), ('emit_to_process', emitted, processed)]
        for name, start, finish in stages:
            peak(overall, name, start, finish, record, fault_ns)
            if fault_ns is not None and start <= fault_ns + 500_000_000 and finish >= fault_ns - 500_000_000:
                peak(near_fault, name, start, finish, record, fault_ns)

    odometry = {}
    latest = None
    for row in rows(run / 'live-events.jsonl'):
        if row['kind'] != 'mavlink_odometry_delivered':
            continue
        now = row['received_host_ns']
        if latest is not None:
            peak(odometry, 'whole_run', latest, now, row['simulation_us'], fault_ns)
            if fault_ns is not None and latest <= fault_ns <= now:
                peak(odometry, 'interval_at_fault', latest, now, row['simulation_us'], fault_ns)
        latest = now
    return dict(first_fault=fault, diagnostic_peaks=overall, peaks_near_first_fault=near_fault,
                odometry_gaps=odometry, audit_writer=supervisor['audit_writer'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = audit(args.run)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
