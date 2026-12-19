"""Compare the simulator's elapsed time per step with reader and scheduler timing."""
import argparse
import bisect
import csv
import json
from pathlib import Path


def nanos(stamp):
    return int(stamp.get('sec', 0)) * 10**9 + int(stamp.get('nsec', 0))


def rows(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def audit(run, wake_dir=None):
    peer = {r['simulation_ns']: r['host_ns'] for r in rows(run / 'peer-clock.jsonl')}
    events = list(rows(run / 'live-events.jsonl'))
    heartbeats = [r for r in events if r['kind'] == 'vehicle_heartbeat' and r['armed']]
    first_arm = heartbeats[0]['received_host_ns'] if heartbeats else None
    end_arm = next((r['received_host_ns'] for r in events if r['kind'] == 'vehicle_heartbeat'
                    and not r['armed'] and first_arm is not None and r['received_host_ns'] > first_arm), None)

    def armed(stamp):
        return bool(stamp is not None and first_arm is not None and first_arm <= stamp
                    and (end_arm is None or stamp < end_arm))

    wakes = {}
    for path in sorted(wake_dir.glob('wakes-cpu-*.csv')) if wake_dir else ():
        with path.open() as stream:
            records = list(csv.DictReader(stream))
        wakes[path.stem] = ([int(r['wake_raw_ns']) for r in records],
                            [int(r['runqueue_wait_ns']) for r in records])
    previous = None
    gaps = []
    step_count = 0
    for row in rows(run / 'gazebo-clock.log'):
        sim, real = nanos(row['sim']), nanos(row['real'])
        if previous and sim - previous[0] == 4_000_000:
            step_count += 1
            elapsed = (real - previous[1]) / 1e6
            if elapsed >= 80:
                start, end = peer.get(previous[0]), peer.get(sim)
                gap = dict(sim_end_ns=sim, source_elapsed_ms=elapsed, armed_at_peer_start=armed(start),
                           peer_start_ns=start, peer_end_ns=end)
                if start is not None and end is not None and end >= start:
                    gap['peer_elapsed_ms'] = (end - start) / 1e6
                    for name, (times, waits) in wakes.items():
                        left, right = bisect.bisect_left(times, start), bisect.bisect_right(times, end)
                        sequence = [start, *times[left:right], end]
                        gap[name] = dict(wakes=right - left,
                            largest_unobserved_interval_ms=max(b-a for a,b in zip(sequence, sequence[1:])) / 1e6,
                            runqueue_wait_between_wakes_ms=(waits[right-1]-waits[left])/1e6 if right-left >= 2 else None)
                gaps.append(gap)
        previous = sim, real
    checks = []
    for row in events:
        if (row['kind'] == 'clock_admission_rejected' or
                row['kind'] == 'clock_transport_qualification_changed' and row['previous'] == 'OPEN'):
            stamp = row.get('checked_host_ns', row['observed_host_ns'])
            if not armed(stamp):
                continue
            native, source = row['native'], row['source']
            ages = {name: (stamp - last)/1e6 if last is not None else None for name, last in (
                ('native_confirmation', native['sent_ns']), ('gazebo', source['advance_host_ns']),
                ('peer', source['peer_host_ns']))}
            intervals = [g for g in gaps if g['peer_start_ns'] is not None and g['peer_end_ns'] is not None]
            since = native['sent_ns']
            checks.append(dict(event=row['kind'], command=row.get('name'), host_ns=stamp, age_ms=ages,
                overlapping_steps=[g['sim_end_ns'] for g in intervals if g['peer_start_ns'] <= stamp <= g['peer_end_ns']],
                steps_overlapping_native_age=[g['sim_end_ns'] for g in intervals if since is not None
                                              and g['peer_start_ns'] <= stamp and g['peer_end_ns'] >= since]))
    return dict(run=run.name, consecutive_4ms_steps=step_count,
                steps_at_least_100_wall_ms=sum(g['source_elapsed_ms'] >= 100 for g in gaps),
                armed_steps_at_least_100_wall_ms=sum(g['source_elapsed_ms'] >= 100 and g['armed_at_peer_start'] for g in gaps),
                long_steps=gaps, armed_admission_events=checks)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--wake-dir', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    with args.output.open('x') as stream:
        json.dump(audit(args.run, args.wake_dir), stream, indent=2)
        stream.write('\n')
