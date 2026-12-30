"""Compare unchanged supervisor CPU counters with Python clock delivery pauses."""
import argparse
import csv
import json
from pathlib import Path

from gazebo.inspect_clock_gap import events, mission_window
from gazebo.trace_clock_delivery import overlap


def plateaus(rows, cpus, start, end, threshold):
    # Discard intervals spanning a sampling interruption longer than two
    # nominal periods. A missing sample is not evidence of unchanged ticks.
    active = {}
    result = []
    for row in rows:
        cpu = int(row['cpu'])
        if cpu not in cpus:
            continue
        before, after = int(row['before_ns']), int(row['after_ns'])
        if before < start or after > end:
            continue
        counters = tuple(int(row[k]) for k in ('busy', 'idle', 'iowait', 'steal'))
        prior = active.get(cpu)
        if after < before or (prior and before < prior['after']):
            raise ValueError('Invalid CPU read order')
        if not prior or prior['ticks'] != counters or after - prior['after'] > 20_000_000:
            active[cpu] = dict(ticks=counters, first=after, after=after, samples=1)
            continue
        prior['after'] = after
        prior['samples'] += 1
        duration = before - prior['first']
        if duration >= threshold:
            if 'gap' not in prior:
                prior['gap'] = dict(cpu=cpu, start_ns=prior['first'])
                result.append(prior['gap'])
            prior['gap'].update(end_ns=before, ms=duration/1e6, samples=prior['samples'])
    if set(active) != set(cpus):
        raise ValueError('Missing supervisor CPU samples')
    return result


def inspect(run, minimum_ms=40):
    if minimum_ms <= 0:
        raise ValueError('Expected positive threshold')
    start, end = mission_window(run)
    threshold = minimum_ms * 1_000_000
    cpus = json.loads((run/'capture-events.json').read_text())['simulator_cpu_partition']['supervisor']
    with (run/'cpu-ticks.csv').open(newline='') as stream:
        flat = plateaus(csv.DictReader(stream), cpus, start, end, threshold)
    gaps = []
    previous = None
    for row in events(run/'peer-clock.jsonl'):
        now = row['host_ns']
        if previous is None and now > start:
            raise ValueError('Missing reader samples at mission opening')
        if row['native_received_host_ns'] > now:
            raise ValueError('Reader precedes callback')
        if previous:
            before = previous['host_ns']
            if now < before or row['native_received_host_ns'] < previous['native_received_host_ns']:
                raise ValueError('Unordered reader samples')
            if now - before >= threshold and before < end and now > start:
                if (previous['suppressed'] or row['suppressed'] or
                        row['simulation_ns'] - previous['simulation_ns'] != 4_000_000):
                    raise ValueError('Missing clock step')
                native = row['native_received_host_ns'] - previous['native_received_host_ns']
                gaps.append(dict(start_ns=before, end_ns=now, ms=(now-before)/1e6,
                                 native_ms=native/1e6))
        previous = row
        if now >= end:
            break
    if previous is None or previous['host_ns'] < end:
        raise ValueError('Incomplete reader window')
    for p in flat:
        p['max_reader_overlap_ms'] = max((overlap(p['start_ns'], p['end_ns'],
            g['start_ns'], g['end_ns'])/1e6 for g in gaps), default=0)
    return dict(minimum_ms=minimum_ms, unchanged=flat, reader_pauses=gaps)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--minimum-ms', type=int, default=40)
    args = parser.parse_args()
    print(json.dumps(inspect(args.run, args.minimum_ms), indent=2))
