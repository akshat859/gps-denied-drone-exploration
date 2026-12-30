"""Summarize per-thread Linux schedstat samples inside a raw host clock window."""
import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path


def cpu_window(rows, start, end):
    """Account for full tick increments between reads enclosing a pause."""
    if start >= end:
        raise ValueError('Invalid CPU window')
    left = right = previous = None
    samples = []
    keys = ('busy', 'idle', 'iowait', 'steal')
    for row in rows:
        before, after = int(row['before_ns']), int(row['after_ns'])
        if after < before or (previous is not None and before < int(previous['after_ns'])):
            raise ValueError('Invalid CPU sample order')
        if previous and (row['hz'] != previous['hz'] or row['cpu'] != previous['cpu']):
            raise ValueError('Inconsistent CPU trace')
        if after <= start:
            left = row
            samples.clear()
        if right is None:
            samples.append(row)
        if before >= end and right is None:
            right = row
        previous = row
    if left is None or right is None:
        return dict(bracketed=False)
    ticks = {k: int(right[k]) - int(left[k]) for k in keys}
    hz = int(left['hz'])
    if hz <= 0 or min(ticks.values()) < 0:
        raise ValueError('Invalid CPU tick counters')
    total = sum(ticks.values())
    # Short windows may account for much less CPU time than elapsed time.
    # Report the raw increments, including runs of unchanged readings.
    first = samples[0]
    flat_ns = peak_ns = 0
    for a, b in zip(samples, samples[1:]):
        peak_ns = max(peak_ns, int(b['after_ns']) - int(a['after_ns']))
        if any(a[k] != b[k] for k in keys):
            first = b
        flat_ns = max(flat_ns, int(b['before_ns']) - int(first['after_ns']))
    return dict(bracketed=True, hz=hz, ticks=ticks, samples=len(samples),
                accounted_ms=1000*total/hz, peak_sample_gap_ms=peak_ns/1e6,
                unchanged_ms=flat_ns/1e6,
                busy_fraction_of_ticks=ticks['busy']/total if total else None,
                leading_ms=(start-int(left['before_ns']))/1e6,
                trailing_ms=(int(right['after_ns'])-end)/1e6)


def queue_window(rows, start, end):
    """Enclose a PX4 emission gap with complete reads from each sampled queue."""
    return thread_windows((r for r in rows if r['role'].startswith('wq:')), {}, start, end)


def supervisor_window(rows, ids, start, end):
    """Pair only the declared supervisor threads with this capture's gap."""
    roles = ('owner', 'reader')
    selected = (r for r in rows if r['role'] in (*roles, 'native'))
    results = thread_windows(selected, ids, start, end)
    by_role = {r['role']: r for r in results}
    summary = {role: by_role.get(role) for role in roles}
    summary['native'] = [r for r in results if r['role'] == 'native']
    return summary


def thread_windows(rows, ids, start, end):
    if start >= end:
        raise ValueError('Expected increasing thread timestamps')
    groups = defaultdict(list)
    for row in rows:
        role, tid = row['role'], int(row['tid'])
        if role in ('owner', 'reader') and ids[role] != tid:
            raise ValueError('Supervisor thread mismatch')
        groups[role, tid].append(row)
    threads = []
    for (role, tid), series in sorted(groups.items()):
        if (any(int(r['before_ns']) > int(r['after_ns']) for r in series)
                or any(int(a['after_ns']) > int(b['before_ns'])
                       for a, b in zip(series, series[1:]))):
            raise ValueError(f'Invalid thread read order for {role} {tid}')
        left = next((i for i in reversed(range(len(series)))
                     if int(series[i]['after_ns']) <= start), None)
        right = next((i for i, r in enumerate(series) if int(r['before_ns']) >= end), None)
        if left is None or right is None:
            threads.append(dict(role=role, tid=tid, bracketed=False))
            continue
        samples = series[left:right+1]
        before, after = int(samples[0]['before_ns']), int(samples[-1]['after_ns'])
        stats = summarize(samples, ids, before, after)['threads'][0]
        # States are instantaneous observations. Counter deltas can include
        # runnable waits charged on resumption after the last emission.
        inside = [r for r in samples if start <= int(r['before_ns']) and int(r['after_ns']) <= end]
        states = Counter(r.get('state') or 'unknown' for r in inside)
        if inside and all(r.get('last_cpu') not in (None, '') and r.get('state') for r in inside):
            stats['last_cpu_by_state'] = {
                state: Counter(int(r['last_cpu']) for r in inside if r['state'] == state)
                for state in states}
        stats.update(bracketed=True, states_inside=states,
                     leading_ms=(start-before)/1e6, trailing_ms=(after-end)/1e6)
        threads.append(stats)
    return threads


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
