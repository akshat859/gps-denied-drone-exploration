"""Compare PX4 voter pauses with queue activity and independent clock callbacks."""
import argparse
from bisect import bisect_left, bisect_right
import csv
import json
from pathlib import Path

from gazebo.analyze_supervisor_schedule import cpu_window, queue_window
from gazebo.inspect_clock_gap import events, gazebo_steps, mission_window, timestamp
from gazebo.trace_clock_delivery import reader_window


def pauses(lines, start, end, minimum_ns):
    """Keep gaps intersecting the mission, including a stop that crosses LAND."""
    if start >= end or minimum_ns <= 0:
        raise ValueError('Invalid mission or gap duration')
    previous = None
    gaps = []
    intervals = 0
    for line in lines:
        if not line.startswith('SUPERVISOR,V,'):
            continue
        _, _, host, stamp, *_ = line.split(',')
        now, sim = int(host), int(stamp)
        if previous is None and now > start:
            raise ValueError('Missing voter sample at mission opening')
        if previous:
            before, first = previous
            if now < before:
                raise ValueError('Voter emissions out of order')
            overlap = min(now, end) - max(start, before)
            if overlap > 0:
                intervals += 1
                if now - before >= minimum_ns:
                    gaps.append(dict(start_host_ns=before, end_host_ns=now,
                                     crosses_open=before < start, crosses_land=now > end,
                                     mission_overlap_ms=overlap/1e6,
                                     wall_ms=(now-before)/1e6, simulation_ms=(sim-first)/1000))
        previous = now, sim
        if now >= end:
            break
    if not intervals or previous[0] < end:
        raise ValueError('Missing voter intervals through landing command')
    return intervals, gaps


def near_gaps(gaps, rows):
    """Read a trace once, retaining only samples near qualifying gaps."""
    starts = [g['start_host_ns'] - 30_000_000 for g in gaps]
    ends = [g['end_host_ns'] + 30_000_000 for g in gaps]
    groups = [[] for g in gaps]
    for row in rows:
        t = int(row['before_ns'])
        for i in range(bisect_left(ends, t), bisect_right(starts, t)):
            groups[i].append(row)
    return zip(gaps, groups)


def attach_queues(gaps, rows):
    queues = (r for r in rows if r['role'].startswith('wq:'))
    for gap, samples in near_gaps(gaps, queues):
        gap['queues'] = queue_window(samples, gap['start_host_ns'], gap['end_host_ns'])
        waits = [q['wait_ms'] for q in gap['queues'] if q['bracketed']]
        gap['max_observed_wait_ms'] = max(waits, default=None)


def attach_cpu_ticks(gaps, rows, cpus):
    relevant = (r for r in rows if int(r['cpu']) in cpus)
    for gap, samples in near_gaps(gaps, relevant):
        gap['cpu_activity'] = {
            cpu: cpu_window((r for r in samples if int(r['cpu']) == cpu),
                            gap['start_host_ns'], gap['end_host_ns'])
            for cpu in cpus}


def inspect(run, minimum_ms=40):
    start, end = mission_window(run)
    with (run/'px4.log').open(errors='replace') as stream:
        count, gaps = pauses(stream, start, end, minimum_ms * 1_000_000)
    if gaps:
        with (run/'supervisor-schedule.csv').open(newline='') as stream:
            attach_queues(gaps, csv.DictReader(stream))
        if (run/'cpu-ticks.csv').exists():
            capture = json.loads((run/'capture-events.json').read_text())
            with (run/'cpu-ticks.csv').open(newline='') as stream:
                attach_cpu_ticks(gaps, csv.DictReader(stream), capture['simulator_cpu_partition']['px4'])
        callbacks = list(events(run/'peer-clock.jsonl'))
        timestamps = [r['native_received_host_ns'] for r in callbacks]
        reads = [r['host_ns'] for r in callbacks]
        if any(b < a for times in (timestamps, reads) for a, b in zip(times, times[1:])):
            raise ValueError('Out-of-order clock callbacks')
        wanted = set()
        for gap in gaps:
            a, b = gap['start_host_ns'], gap['end_host_ns']
            left, right = bisect_right(timestamps, a), bisect_left(timestamps, b)
            first = bisect_right(reads, a)
            if not first or first > left or right == len(callbacks):
                raise ValueError('Missing clock bracket')
            reader = reader_window(callbacks[first-1:right+1], a, b)
            stamps = (reader['start_sim_ns'], reader['end_sim_ns'])
            wanted.update(stamps)
            gap.update(callbacks=right-left, longest_silence_inside_ms=reader['overlap_ms'],
                       callback_gap_ms=reader['native_gap_ms'], source_stamps_ns=stamps)
        ticks = {}
        for row in events(run/'gazebo-clock.log'):
            stamp = timestamp(row['sim'])
            if stamp in wanted:
                if stamp in ticks:
                    raise ValueError('Duplicate Gazebo clock stamp')
                ticks[stamp] = row
        for gap in gaps:
            stamps = gap['source_stamps_ns']
            source = gazebo_steps((ticks[t] for t in stamps if t in ticks), *stamps)
            if not source:
                raise ValueError('Missing or ambiguous Gazebo clock step')
            gap['source_step_ms'] = source['total_wall_ms']
    return dict(run=str(run), intervals=count, minimum_ms=minimum_ms,
                gap_count=len(gaps), gaps=gaps)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--minimum-ms', type=int, default=40)
    args = parser.parse_args()
    print(json.dumps(inspect(args.run, args.minimum_ms), indent=2))
