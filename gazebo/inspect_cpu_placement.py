"""Compare all sampled CPU counters with the mission's peak clock age."""
import argparse
import csv
import json
from pathlib import Path

from gazebo.inspect_clock_gap import mission_peak, mission_window
from gazebo.inspect_cpu_timing import plateaus


def summarize(windows, start, end):
    if start >= end:
        raise ValueError('Invalid clock window')
    rows = {}
    for w in windows:
        cpu = w['cpu']
        result = rows.setdefault(cpu, dict(longest_ms=0, count_80ms=0, max_overlap_ms=0))
        result['longest_ms'] = max(result['longest_ms'], w['ms'])
        result['count_80ms'] += int(w['ms'] >= 80)
        overlap = min(end, w['end_ns']) - max(start, w['start_ns'])
        result['max_overlap_ms'] = max(result['max_overlap_ms'], overlap/1e6)
    return rows


def inspect(run):
    start, end = mission_window(run)
    peak = mission_peak(run)
    gap = peak['native']
    with (run/'cpu-ticks.csv').open(newline='') as stream:
        flat = plateaus(csv.DictReader(stream), range(8), start, end, 50_000_000)
    cpu = summarize(flat, gap['start_send_ns'], gap['end_send_ns'])
    placement = json.loads((run/'capture-events.json').read_text())['simulator_cpu_partition']
    return dict(run=str(run), gazebo_cpus=placement['gazebo'], peak_age_ms=peak['peak_age_ms'],
                max_tick_at_peak_ms=peak['gazebo']['max_tick_wall_ms'], unchanged_50ms=cpu)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    for folder in parser.parse_args().runs:
        print(json.dumps(inspect(folder)), flush=True)
