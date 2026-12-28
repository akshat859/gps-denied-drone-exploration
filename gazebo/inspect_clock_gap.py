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
                        start_send_ns=int(a[2]), end_send_ns=int(b[2]),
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
    sent = native.get('sent_ns')
    source = row.get('source') or {}
    advance, peer = source.get('advance_host_ns'), source.get('peer_host_ns')
    return dict(name=row.get('name'), checked_host_ns=anchor,
                receipt_age_ms=None if received is None else (anchor - received) / 1e6,
                native_age_ms=None if sent is None else (anchor - sent) / 1e6,
                peer_age_ms=None if peer is None else (anchor - peer) / 1e6,
                advance_age_ms=None if advance is None else (anchor - advance) / 1e6,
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


def px4_window(lines, start, end):
    """Longest silent portion of each PX4 stream between two native sends."""
    if start >= end:
        raise ValueError('Expected increasing native send times')
    previous, longest, finished = {}, {}, set()
    for line in lines:
        if not line.startswith(('SUPERVISOR,V,', 'SUPERVISOR,P,')):
            continue
        _, kind, host, sim, *_ = line.split(',')
        if kind in finished:
            continue
        now, stamp = int(host), int(sim)
        if kind in previous:
            before, first = previous[kind]
            if now < before:
                raise ValueError('Out-of-order PX4 host times')
            overlap = min(now, end) - max(before, start)
            if overlap > 0 and overlap > longest.get(kind, {}).get('overlap_ns', 0):
                longest[kind] = dict(overlap_ns=overlap, wall_ms=(now-before)/1e6,
                                     simulation_ms=(stamp-first)/1000,
                                     start_host_ns=before, end_host_ns=now)
        if now >= end:
            finished.add(kind)
            if len(finished) == 2:
                break
        elif kind in previous or now <= start:
            previous[kind] = now, stamp
    return {name: longest.get(kind) if kind in finished else None
            for name, kind in [('voter', 'V'), ('packet', 'P')]}


def window_evidence(run, records, stop):
    gap = interval(records, stop)
    steps = gazebo_steps(events(run / 'gazebo-clock.log'), gap['start_sim_ns'], gap['end_sim_ns'])
    with (run / 'px4.log').open(errors='replace') as console:
        peaks = px4_window(console, gap['start_send_ns'], gap['end_send_ns'])
    return dict(native=gap, gazebo=steps, px4_window=peaks)


def accepted_records(records):
    """Ignore native high-RTT reports and repeated sequences, as the live gate does."""
    session = sequence = None
    for row in records:
        if row['suppressed']:
            continue
        fields = row['record'].split(',')
        if len(fields) != 10 or fields[:2] != ['CLOCKSYNC', 'S']:
            raise ValueError('Invalid native record')
        sent, current, native, remote, seq, converged, _, rtt = map(int, fields[2:])
        if (min(sent, current, native, remote) <= 0 or seq < 0 or converged not in (0, 1)
                or rtt < 0 or sent > row['host_ns']):
            raise ValueError('Invalid native clock values')
        if session is not None and (current != session or seq < sequence):
            raise ValueError('Native clock session or sequence changed unexpectedly')
        if rtt < 10000 and (sequence is None or seq > sequence):
            yield row
        session, sequence = current, seq


def admission_maxima(gate, start, end):
    result = {}
    for key in ('wire_poses', 'wire_mission'):
        checks = (row['admission'] for row in gate[key])
        ages = [(c['host_ns'] - c['native']['sent_ns']) / 1e6
                for c in checks if start <= c['host_ns'] <= end]
        result[key] = dict(count=len(ages), max_native_age_ms=max(ages, default=None))
    return result


def peak_sample(records, start, end):
    """Sample just before replacement or at LAND, whichever happens first."""
    if (not records or start >= end or records[0]['host_ns'] > start
            or records[-1]['host_ns'] <= end):
        raise ValueError('Incomplete mission clock records')
    peak, sample = -1, None
    for a, b in zip(records, records[1:]):
        if a['host_ns'] > end:
            break
        if b['host_ns'] <= a['host_ns']:
            raise ValueError('Non-increasing receipt times')
        if b['host_ns'] <= start:
            continue
        now = min(b['host_ns'] - 1, end)
        age = now - int(a['record'].split(',')[2])
        if age > peak:
            peak, sample = age, now
    if sample is None:
        raise ValueError('Missing accepted interval')
    return peak / 1e6, sample


def mission_window(run):
    start = end = None
    for row in events(run / 'live-events.jsonl'):
        if row['kind'] == 'measured_clock_gate_open' and start is None:
            start = row['observed_host_ns']
        if row['kind'] == 'command_api_completed' and row['command'] == 21:
            end = row['observed_host_ns']
            break
    if start is None or end is None or start >= end:
        raise ValueError('Missing mission window')
    return start, end


def mission_peak(run):
    """Compare peak native age and actual send checks from gate opening to first LAND."""
    start, end = mission_window(run)
    records = list(accepted_records(json.loads((run / 'native-clock-records.json').read_text())))
    peak, sample = peak_sample(records, start, end)
    checks = admission_maxima(json.loads((run / 'clock-command-gate.json').read_text()), start, end)
    return dict(peak_age_ms=peak, sample_host_ns=sample, admissions=checks,
                **window_evidence(run, records, sample))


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
    records = list(accepted_records(json.loads((run / 'native-clock-records.json').read_text())))
    evidence = window_evidence(run, records, stop)
    with (run / 'px4.log').open(errors='replace') as console:
        px4 = px4_intervals(console, stop)
    return dict(**result, clock_event=reason, clock_host_ns=stop, first_land_host_ns=land,
                **evidence, px4=px4,
                timesync_near_audit_anchor=report['streams']['TIMESYNC']['largest_owner_gap_near_stop'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--mission-peak', action='store_true')
    args = parser.parse_args()
    print(json.dumps((mission_peak if args.mission_peak else inspect)(args.run), indent=2))
