"""Compare clock streams across the native confirmation gap at a SITL stop."""
import argparse
import json
from pathlib import Path

from gazebo.analyze_udp_arrival import audit, events


def timestamp(value):
    return int(value.get('sec', 0)) * 1_000_000_000 + int(value.get('nsec', 0))


def interval(records, stop):
    """Bracket a host time with consecutive, unsuppressed native receipts."""
    previous = None
    for row in records:
        if row['host_ns'] > stop:
            if not previous or previous['suppressed'] or row['suppressed']:
                break
            a, b = (r['record'].split(',') for r in (previous, row))
            if (a[:2] != ['CLOCKSYNC', 'S'] or b[:2] != a[:2] or a[3] != b[3]
                    or int(b[6]) != int(a[6]) + 1):
                raise ValueError('Discontinuous native record sequence')
            return dict(receipt_gap_ms=(row['host_ns'] - previous['host_ns']) / 1e6,
                        send_gap_ms=(int(b[2]) - int(a[2])) / 1e6,
                        receipt_age_ms=(stop - previous['host_ns']) / 1e6,
                        start_sim_ns=int(a[4]) * 1000, end_sim_ns=int(b[4]) * 1000)
        previous = row
    raise ValueError('Missing native records around stop')


def gazebo_steps(rows, start, end):
    # Match simulation stamps directly. Never subtract the host monotonic
    # clock from Gazebo wall time or treat missing ticks as a long step.
    points = []
    for row in rows:
        sim = timestamp(row['sim'])
        if start <= sim <= end:
            points.append((sim, timestamp(row['real'])))
    if len(points) < 2 or points[0][0] != start or points[-1][0] != end:
        return None
    steps = []
    for (t, wall), (u, later) in zip(points, points[1:]):
        if u - t != 4_000_000 or later < wall:
            return None
        steps.append((later - wall) / 1e6)
    return dict(ticks=len(steps), max_tick_wall_ms=max(steps), total_wall_ms=sum(steps))


def prelanding_clock(rows, *, admissions=None):
    """Keep the clock event preceding the first landing, even if a fault follows."""
    latest = None
    for row in rows:
        if (row['kind'] == 'clock_transport_qualification_changed'
                and row['previous'] == 'OPEN' and row['current'] == 'WARMUP'):
            latest = ('clock_transport_returned_to_warmup', row['checked_host_ns'])
        elif row['kind'] == 'clock_admission_rejected':
            latest = ('clock_admission_rejected', row['checked_host_ns'])
            if admissions is not None:
                admissions[row['checked_host_ns']] = row
        elif row['kind'] == 'command_api_completed' and row['command'] == 21:
            land = row['observed_host_ns']
            if latest and 0 <= land - latest[1] <= 250_000_000:
                return (*latest, land)
            break


def admission_timing(admissions, anchor, land):
    """Keep the rejected command's actual clock sample separate from later warmup."""
    row = admissions.get(anchor)
    if not row or not 0 <= land - anchor <= 250_000_000:
        return None
    native = row.get('native') or {}
    received = native.get('received_ns')
    return dict(name=row.get('name'), checked_host_ns=anchor,
                receipt_age_ms=None if received is None else (anchor - received) / 1e6,
                to_land_completion_ms=(land - anchor) / 1e6)


def px4_intervals(lines, stop):
    """Bracket the same host instant using PX4 emission times, not log read times."""
    previous = {}
    gaps = {}
    for line in lines:
        if not line.startswith(('SUPERVISOR,V,', 'SUPERVISOR,P,')):
            continue
        _, kind, host, sim, *_ = line.split(',')
        now, stamp = int(host), int(sim)
        if now <= stop:
            previous[kind] = now, stamp
        elif kind in previous and kind not in gaps:
            before, first = previous[kind]
            gaps[kind] = dict(wall_ms=(now - before) / 1e6, simulation_ms=(stamp - first) / 1000)
            if len(gaps) == 2:
                break
    return dict(voter=gaps.get('V'), packet=gaps.get('P'))


def inspect(run):
    report = audit(run)
    admissions = {}
    clock = prelanding_clock(events(run / 'live-events.jsonl'), admissions=admissions)
    result = dict(audit_anchor=report['anchor'], audit_host_ns=report['stop_host_ns'])
    if not clock:
        return result
    reason, stop, land = clock
    if report['anchor'] == 'clock_admission_rejected':
        result['admission'] = admission_timing(admissions, report['stop_host_ns'], land)
    gap = interval(json.loads((run / 'native-clock-records.json').read_text()), stop)
    steps = gazebo_steps(events(run / 'gazebo-clock.log'), gap['start_sim_ns'], gap['end_sim_ns'])
    with (run / 'px4.log').open(errors='replace') as console:
        px4 = px4_intervals(console, stop)
    return dict(**result, clock_event=reason, clock_host_ns=stop, first_land_host_ns=land,
                native=gap, gazebo=steps, px4=px4,
                timesync_near_audit_anchor=report['streams']['TIMESYNC']['largest_owner_gap_near_stop'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    print(json.dumps(inspect(parser.parse_args().run), indent=2))
