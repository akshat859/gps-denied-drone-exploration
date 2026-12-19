"""Correlate interpreter timing with the first simulated flight interruption."""
import argparse
import bisect
import csv
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text())


def summarize(intervals, start, end):
    def record(row):
        return dict(row, duration_ms=(row['end_ns'] - row['start_ns']) / 1e6)

    overlapping = [record(row) for row in intervals if row['start_ns'] <= end and row['end_ns'] >= start]
    return dict(overlapping=overlapping,
                largest=max((record(row) for row in intervals), key=lambda row: row['duration_ms'], default=None))


def audit(run, audit_dir):
    delivery = read(audit_dir / 'coverage-delivery.json')
    timing = read(run / 'interpreter-timing.json')
    failure = delivery['first_fault']
    if failure:
        end = failure['observed_host_ns']
        start = end - failure.get('delivery_ns', 250_000_000)
        scope = 'first_supervisor_fault'
    else:
        with (run / 'live-events.jsonl').open() as stream:
            land = next((row for line in stream if (row := json.loads(line))['kind'] == 'command_api_completed'
                         and row.get('command') == 21), None)
        end = land['observed_host_ns'] if land else max(
            (row['end_ns'] for row in timing['wake_gaps']), default=0)
        start = end - 250_000_000
        scope = 'before_first_land' if land else 'before_last_probe_delay'
    external = {}
    for path in sorted(audit_dir.glob('wakes-cpu-*.csv')):
        with path.open() as stream:
            times = [int(r['wake_raw_ns']) for r in csv.DictReader(stream)]
        left, right = bisect.bisect_left(times, start), bisect.bisect_right(times, end)
        border = times[max(0, left-1):right+1]
        external[path.stem] = dict(wakes_during_window=right-left, largest_gap_ms=max(
            ((b-a)/1e6 for a,b in zip(border, border[1:])), default=None))
    return dict(window=scope, start_ns=start, end_ns=end, first_fault=failure, external=external,
                interpreter=summarize(timing['wake_gaps'], start, end),
                collections=summarize(timing['collections'], start, end))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('audit_dir', type=Path)
    args = parser.parse_args()
    report = audit(args.run, args.audit_dir)
    with (args.audit_dir / 'interpreter-fault-correlation.json').open('x') as stream:
        json.dump(report, stream, indent=2)
        stream.write('\n')
