"""Align the independent Gazebo clock reader with PX4 around a confirmation gap."""
import argparse
import csv
import json
from pathlib import Path

from gazebo.analyze_supervisor_schedule import cpu_window, queue_window, summarize, supervisor_window
from gazebo.inspect_clock_gap import events, gazebo_steps, inspect, mission_peak, mission_window, px4_window


def mission_queues(run):
    """Check each stream's longest gap, even when it misses the peak clock age."""
    start, end = mission_window(run)
    with (run / 'px4.log').open(errors='replace') as console:
        windows = px4_window(console, start, end)
    if not all(windows.values()):
        raise ValueError('Missing PX4 mission intervals')
    with (run / 'supervisor-schedule.csv').open(newline='') as stream:
        rows = [r for r in csv.DictReader(stream) if r['role'].startswith('wq:') and any(
            w['start_host_ns'] - 30_000_000 <= int(r['before_ns']) <= w['end_host_ns'] + 30_000_000
            for w in windows.values())]
    if not rows:
        raise ValueError('No PX4 queue samples near mission gaps')
    for window in windows.values():
        a, b = window['start_host_ns'], window['end_host_ns']
        nearby = [r for r in rows if a - 30_000_000 <= int(r['before_ns']) <= b + 30_000_000]
        window['queues'] = queue_window(nearby, a, b)
    return windows


def overlap(a, b, start, end):
    return max(0, min(b, end) - max(a, start))


def reader_window(rows, start, end, px4=None):
    """Select the native callback gap with most time inside the PX4 send window."""
    if start >= end:
        raise ValueError('Expected increasing send times')
    previous = best = python_gap = None
    python_overlap = 0
    longest = 0
    callbacks = []
    for row in rows:
        now = row['native_received_host_ns']
        if now > row['host_ns']:
            raise ValueError('Reader timestamp precedes native callback')
        if start < now < end:
            callbacks.append(now)
        if previous is not None:
            before = previous['native_received_host_ns']
            if now < before or row['host_ns'] < previous['host_ns']:
                raise ValueError('Nonmonotonic clock delivery')
            # A delayed Python reader may drain many normally spaced callbacks
            # in a burst. Its longest silence can belong to a different step.
            read_start, read_end = previous['host_ns'], row['host_ns']
            read_overlap = overlap(read_start, read_end, start, end)
            portion = overlap(before, now, start, end)
            if portion or read_overlap:
                if (previous['suppressed'] or row['suppressed']
                        or row['simulation_ns'] - previous['simulation_ns'] != 4_000_000):
                    raise ValueError('Incomplete or suppressed clock step')
                if read_overlap > python_overlap:
                    python_overlap = read_overlap
                    python_gap = dict(start_host_ns=read_start, end_host_ns=read_end,
                                      gap_ms=(read_end - read_start) / 1e6,
                                      overlap_ms=read_overlap / 1e6,
                                      native_gap_ms=(now - before) / 1e6,
                                      delivery_after_ms=(read_end - now) / 1e6)
                if portion > longest:
                    best, longest = (previous, row), portion
        elif row['host_ns'] > start:
            break
        if now >= end and best:
            a, b = best
            left, right = a['native_received_host_ns'], b['native_received_host_ns']
            counts = {name: None if not window else sum(
                window['start_host_ns'] < t < window['end_host_ns'] for t in callbacks)
                for name, window in (px4 or {}).items()}
            return dict(start_host_ns=left, end_host_ns=right, overlap_ms=longest / 1e6,
                        longest_python_gap=python_gap,
                        callbacks_inside_px4_gaps=counts,
                        start_sim_ns=a['simulation_ns'], end_sim_ns=b['simulation_ns'],
                        native_gap_ms=(right - left) / 1e6,
                        python_gap_ms=(b['host_ns'] - a['host_ns']) / 1e6,
                        delivery_before_ms=(a['host_ns'] - left) / 1e6,
                        delivery_after_ms=(b['host_ns'] - right) / 1e6)
        previous = row
    raise ValueError('Missing clock samples around send window')


def trace(run, report):
    gap = report['native']
    start, end = gap['start_send_ns'], gap['end_send_ns']
    reader = reader_window(events(run / 'peer-clock.jsonl'), start, end, report['px4_window'])
    source = gazebo_steps(events(run / 'gazebo-clock.log'),
                          reader['start_sim_ns'], reader['end_sim_ns'])
    if not source:
        raise ValueError('Missing matching Gazebo step')
    reader['source_step_ms'] = source['total_wall_ms']
    reader['gap_growth_ms'] = reader['native_gap_ms'] - reader['source_step_ms']
    shared = {}
    for name, window in report['px4_window'].items():
        shared[name] = None if not window else overlap(
            max(start, reader['start_host_ns']), min(end, reader['end_host_ns']),
            window['start_host_ns'], window['end_host_ns']) / 1e6
    schedule = None
    path = run / 'supervisor-schedule.csv'
    if path.exists():
        ids = json.loads((run / 'supervisor-tasks.json').read_text())
        windows = report['px4_window']
        lower = min([start] + [w['start_host_ns'] for w in windows.values() if w]) - 30_000_000
        upper = max([end] + [w['end_host_ns'] for w in windows.values() if w]) + 30_000_000
        with path.open(newline='') as stream:
            rows = [r for r in csv.DictReader(stream)
                    if lower <= int(r['before_ns']) <= upper]
        schedule = summarize(rows, ids, start - 30_000_000, end + 30_000_000)
        schedule['native_gap_supervisor'] = supervisor_window(rows, ids, start, end)
        schedule['queue_windows'] = {
            name: queue_window(rows, w['start_host_ns'], w['end_host_ns'])
            for name, w in windows.items() if w}
        if (run/'cpu-ticks.csv').exists():
            partition = json.loads((run/'capture-events.json').read_text())['simulator_cpu_partition']
            with (run/'cpu-ticks.csv').open(newline='') as stream:
                ticks = [r for r in csv.DictReader(stream)
                         if start - 30_000_000 <= int(r['before_ns']) <= end + 30_000_000]
            schedule['native_gap_cpus'] = {
                group: {cpu: cpu_window((r for r in ticks if int(r['cpu']) == cpu), start, end)
                        for cpu in partition[group]} for group in ('px4', 'supervisor')}
    return dict(native=gap, reader=reader, shared_silence_ms=shared,
                px4_window=report['px4_window'], schedule=schedule)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--mission-peak', action='store_true')
    mode.add_argument('--mission-queues', action='store_true')
    args = parser.parse_args()
    if args.mission_queues:
        print(json.dumps(mission_queues(args.run), indent=2))
        raise SystemExit
    report = (mission_peak if args.mission_peak else inspect)(args.run)
    if 'native' not in report:
        parser.error('No prelanding clock stop. Use --mission-peak for the largest age.')
    print(json.dumps(trace(args.run, report), indent=2))
