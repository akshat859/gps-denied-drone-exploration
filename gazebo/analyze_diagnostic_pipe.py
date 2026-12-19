"""Compare reader timing, dispatch timing and sampled PX4 stdout occupancy."""
import argparse
import hashlib
import json
from pathlib import Path


HALF_GUARD_NS = 50_000_000


def occupancy(samples, start, end, capacity):
    readings = [pending for begin, finish, pending in samples if start <= begin <= finish <= end]
    return dict(samples=len(readings), nonempty=sum(value > 0 for value in readings),
        full=sum(value == capacity for value in readings), peak_bytes=max(readings, default=None))


def summarize(trace, receipts, start, end):
    samples = trace['samples']
    capacity = trace['capacity_bytes']
    rows = [row for row in trace['lines'] if start <= row[3] <= end]
    active_occupancy = occupancy(samples, start, end, capacity)
    report = dict(pipe_capacity_bytes=capacity, active_lines=len(rows),
        trace_complete=bool(rows and active_occupancy['samples'] and
            not trace['limit_reached'] and trace['sample_error'] is None),
        active_occupancy=active_occupancy,
        max_sampling_gap_ms=max(((b[0] - a[0]) / 1e6 for a, b in zip(samples, samples[1:])
            if start <= a[0] <= b[0] <= end), default=None), slow_reader_intervals=[])
    for number, previous, request, returned, _ in rows:
        for stage, begin, finish in (('between_line_reads', previous, request), ('reading_line', request, returned)):
            if begin is not None and finish - begin >= HALF_GUARD_NS:
                report['slow_reader_intervals'].append(dict(line=number, stage=stage, start_ns=begin, end_ns=finish,
                    delay_ms=(finish - begin) / 1e6, occupancy=occupancy(samples, begin, finish, capacity)))

    report['streams'] = {}
    for stream, kind in (('SUPERVISOR', 'P'), ('CLOCKSYNC', 'S')):
        gaps = []
        missing = []
        control_receipts = {key: value for key, value in receipts.items()
                            if key[:2] == (stream, kind) and start <= key[2] <= end}
        tap_keys = set()
        for number, _, _, returned, marker in trace['lines']:
            if marker is None or tuple(marker[:2]) != (stream, kind):
                continue
            emitted = int(marker[2])
            if not start <= emitted <= end:
                continue
            key = (stream, kind, emitted)
            if key in tap_keys:
                raise ValueError(f'Duplicate diagnostic line {key}')
            tap_keys.add(key)
            if key not in control_receipts:
                missing.append(number)
                continue
            observer, processed = control_receipts[key]
            final = observer if processed is None else processed
            if not emitted <= returned <= observer <= final:
                raise ValueError(f'Inconsistent timestamps for diagnostic line {number}')
            gaps.append(dict(line=number, emitted_ns=emitted, pipe_return_ns=returned,
                emit_to_line_return_ms=(returned - emitted) / 1e6,
                line_return_to_observer_ms=(observer - returned) / 1e6,
                observer_to_processing_ms=(processed - observer) / 1e6 if processed is not None else None,
                end_to_end_ms=(final - emitted) / 1e6))
        untapped = sorted(key[2] for key in control_receipts.keys() - tap_keys)
        peaks = {field: max((row for row in gaps if row[field] is not None),
            key=lambda row: row[field], default=None) for field in (
            'emit_to_line_return_ms', 'line_return_to_observer_ms', 'observer_to_processing_ms', 'end_to_end_ms')}
        report['streams'][stream] = dict(matched=len(gaps), tap_lines_without_receipt=missing,
            receipts_without_reader_line_ns=untapped, peaks=peaks)
    return report


def audit(run):
    def load(name):
        return json.loads((run / name).read_text())

    def load_lines(name):
        return [json.loads(line) for line in (run / name).read_text().splitlines()]

    events = load_lines('live-events.jsonl')
    start = next(row['observed_host_ns'] for row in events if row['kind'] == 'study_activated')
    end = next(row['observed_host_ns'] for row in events if row['kind'] == 'study_window_closed')
    receipts = {}
    for row in load_lines('live-telemetry.jsonl') + load('native-clock-records.json'):
        native = row['record'].split(',', 3)
        if native[:2] not in (['SUPERVISOR', 'P'], ['CLOCKSYNC', 'S']):
            continue
        key = (native[0], native[1], int(native[2]))
        if key in receipts:
            raise ValueError(f'Duplicate observer receipt {key}')
        observed = row.get('received_host_ns', row.get('host_ns'))
        receipts[key] = (observed, row.get('processed_host_ns'))
    report = summarize(load('diagnostic-pipe.json'), receipts, start, end)
    inputs = ('diagnostic-pipe.json', 'live-events.jsonl', 'live-telemetry.jsonl', 'native-clock-records.json')
    report['input_sha256'] = {name: hashlib.sha256((run / name).read_bytes()).hexdigest() for name in inputs}
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = audit(args.run)
    with args.output.open('x', encoding='utf-8') as output:
        json.dump(result, output, indent=2)
        output.write('\n')
