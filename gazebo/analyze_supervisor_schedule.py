"""Summarize per-thread Linux schedstat samples inside a raw host clock window."""
import argparse
import csv
import json
from pathlib import Path


def summarize(rows, ids, start, end):
    if start >= end:
        raise ValueError('Expected increasing host timestamps')
    groups = {}
    for row in rows:
        before, after = int(row['before_ns']), int(row['after_ns'])
        if after < before:
            raise ValueError('Invalid read interval')
        if before < start or after > end:
            continue
        role, tid = row['role'], int(row['tid'])
        if role in ('owner', 'reader') and ids[role] != tid:
            raise ValueError('Supervisor thread mismatch')
        series = groups.setdefault((role, tid), [])
        series.append((after, int(row['cpu_ns']), int(row['wait_ns']), int(row['slices'])))
    if not groups:
        raise ValueError('No samples in window')
    threads = []
    for (role, tid), series in sorted(groups.items()):
        first, last = series[0], series[-1]
        pairs = list(zip(series, series[1:]))
        if any(x > y for a, b in pairs for x, y in zip(a, b)):
            raise ValueError(f'Nonmonotonic samples for {role} {tid}')
        result = dict(role=role, tid=tid, samples=len(series),
                      first_ns=first[0], last_ns=last[0])
        if pairs:
            result.update(cpu_ms=(last[1]-first[1])/1e6, wait_ms=(last[2]-first[2])/1e6,
                          slices=last[3]-first[3],
                          peak_wait_delta_ms=max(b[2]-a[2] for a,b in pairs)/1e6,
                          peak_sample_gap_ms=max(b[0]-a[0] for a,b in pairs)/1e6)
        threads.append(result)
    return dict(start_ns=start, end_ns=end, threads=threads)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('start_ns', type=int)
    parser.add_argument('end_ns', type=int)
    args = parser.parse_args()
    ids = json.loads((args.run/'supervisor-tasks.json').read_text())
    with (args.run/'supervisor-schedule.csv').open(newline='') as stream:
        print(json.dumps(summarize(csv.DictReader(stream), ids, args.start_ns, args.end_ns), indent=2))
