"""Compare SITL scheduling samples with raw ULog gaps on the Gazebo clock."""
import argparse
from bisect import bisect_left
import csv
import json
from pathlib import Path


def intervals(stream, pid):
    previous = {}
    for row in csv.DictReader(stream):
        if int(row['pid']) != pid:
            raise ValueError('Sampler PID differs from the captured simulator')
        key = row['tid'], row['name']
        end, wait = int(row['after_ns']), int(row['wait_ns'])
        if key in previous:
            start, old = previous[key]
            if end <= start or wait < old:
                raise ValueError('Nonmonotonic scheduling samples')
            yield key[1], start, end, wait - old
        previous[key] = int(row['before_ns']), wait


def audit(run, schedule, lifecycle):
    from pyulog import ULog
    pid = json.loads((run/'capture-events.json').read_text())['px4_pid']
    window = json.loads(lifecycle.read_text())['imu_audit']
    expected = set(range(window['window_start_us'], window['window_end_us']+1, 4000))
    if len(expected) != window['source_rows'] or not window['source_intervals_all_4000_us']:
        raise ValueError('Expected a complete 4 ms source grid')
    topics = ['sensor_accel', 'sensor_gyro']
    log = ULog(str(run/'flight.ulg'), topics)
    missing = {}
    for name in topics:
        missing[name] = sorted(expected.difference(map(int, log.get_dataset(name).data['timestamp_sample'])))
        if len(missing[name]) != window['raw'][name]['missing_source_rows']:
            raise ValueError('Timestamp gaps disagree with strict raw audit')
    gaps = set().union(*missing.values())
    stamps = {}
    with (run/'peer-clock.jsonl').open() as stream:
        for line in stream:
            row = json.loads(line)
            us = row['simulation_ns']//1000
            if us in gaps:
                stamps[us] = row['native_received_host_ns']
    times = sorted(stamps.values())
    stats = {}
    near = set()
    with schedule.open() as stream:
        for name, start, end, wait in intervals(stream, pid):
            if name not in ('logger','log_writer_file','mavlink_if0','mavlink_rcv_if0'):
                continue
            item = stats.setdefault(name, dict(samples=0, max_wait_ms=0, max_interval_ms=0,
                                               waits_over_20ms=0, near_gap_over_20ms=0))
            item['samples'] += 1
            item['max_interval_ms'] = max(item['max_interval_ms'], (end-start)/1e6)
            item['max_wait_ms'] = max(item['max_wait_ms'], wait/1e6)
            if wait > 20_000_000:
                item['waits_over_20ms'] += 1
                i = bisect_left(times, start-20_000_000)
                j = bisect_left(times, end+20_000_001)
                if i < j:
                    item['near_gap_over_20ms'] += 1
                    if name == 'logger':
                        near.update(times[i:j])
    return dict(missing_us=missing, matched_clock_stamps=len(stamps),
                distinct_missing_times=len(gaps), near_logger_wait=len(near), threads=stats,
                note='Cumulative runqueue wait deltas. Association window is sample interval plus 20 ms each side. Exploratory only.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('run','schedule','lifecycle','output'):
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    result = audit(args.run, args.schedule, args.lifecycle)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
