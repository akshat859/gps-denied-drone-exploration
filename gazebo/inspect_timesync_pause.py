"""Correlate the longest eligible TIMESYNC exchange with independent SITL traces."""
import argparse
import csv
import json
from pathlib import Path

from gazebo.analyze_udp_arrival import events


def phase_times(row):
    """Use consecutive raw wall and same-thread CPU samples without mixing clocks."""
    marks = row['reply_timing_ns']
    names = ('service_start', 'send_start', 'write_start', 'write_end', 'send_end', 'record_start')
    if set(marks) != set(names):
        raise ValueError('Incomplete TIMESYNC timing samples')
    if not (row['request_host_ns'] <= marks['service_start'][0] <= row['decision_host_ns']
            <= marks['send_start'][0] and marks['record_start'][0] <= row['observed_host_ns']):
        raise ValueError('Timing samples outside exchange')
    result = {}
    for name, left, right in zip(('prepare', 'encode', 'write', 'send_return', 'bookkeeping'),
                                 names, names[1:]):
        wall, cpu = (b - a for a, b in zip(marks[left], marks[right]))
        if min(wall, cpu) < 0:
            raise ValueError('Reversed phase samples')
        result[name] = dict(wall_ms=wall / 1e6, cpu_ms=cpu / 1e6)
    return result


def longest_exchange(rows, *, peaks=None, timed_rows=None):
    """Use the same mission window as the native clock peak audit."""
    opened = False
    peak = None
    count = timed = 0
    for row in rows:
        if row['kind'] == 'measured_clock_gate_open':
            opened = True
        if row['kind'] == 'command_api_completed' and row['command'] == 21:
            if peak is None:
                raise ValueError('No eligible mission exchanges')
            if timed and timed != count:
                raise ValueError('Partial TIMESYNC timing coverage')
            return peak, count
        if opened and row['kind'] == 'owner_timesync_exchange' and row['outcome'] == 'eligible':
            start, end = row['decision_host_ns'], row['observed_host_ns']
            if not row['request_host_ns'] <= start <= end:
                raise ValueError('Nonmonotonic exchange timestamps')
            count += 1
            if 'reply_timing_ns' in row:
                timed += 1
                if timed_rows is not None:
                    timed_rows.append(row)
                for name, duration in phase_times(row).items():
                    if peaks is not None and (name not in peaks or duration['wall_ms'] > peaks[name]['wall_ms']):
                        peaks[name] = dict(duration, decision_host_ns=start)
            if peak is None or end - start > peak['observed_host_ns'] - peak['decision_host_ns']:
                peak = row
    raise ValueError('Missing first LAND completion')


def reply_key(row):
    fields = row['record'].split(',')
    if len(fields) != 10 or fields[:2] != ['CLOCKSYNC', 'S']:
        raise ValueError('Invalid CLOCKSYNC record')
    return (int(fields[4]) - int(fields[9])) * 1000, int(fields[5]) * 1000


def native_match(records, exchange):
    """Match both the echoed request and measured remote clock, including rejected RTTs."""
    matches = []
    for row in records:
        if reply_key(row) != (exchange['native_origin_ns'], exchange['remote_response_ns']):
            continue
        sent, _, _, _, seq, _, _, rtt = map(int, row['record'].split(',')[2:])
        if rtt < 0 or not exchange['decision_host_ns'] <= sent <= row['host_ns']:
            raise ValueError('Invalid native reply timing')
        matches.append(dict(sequence=seq, simulation_rtt_us=rtt, suppressed=row['suppressed'],
                            decision_to_px4_ms=(sent - exchange['decision_host_ns']) / 1e6,
                            px4_to_event_ms=(exchange['observed_host_ns'] - sent) / 1e6))
    if len(matches) > 1:
        raise ValueError('Ambiguous native reply')
    return matches[0] if matches else None


def native_peak(records, exchanges):
    index = {}
    for row in records:
        index.setdefault(reply_key(row), []).append(row)
    peak = None
    matched = 0
    unmatched = []
    seen = set()
    for row in exchanges:
        key = row['native_origin_ns'], row['remote_response_ns']
        if key in seen:
            raise ValueError('Repeated reply identity')
        seen.add(key)
        match = native_match(index.get(key, []), row)
        if match is None:
            unmatched.append(dict(native_origin_ns=key[0], remote_response_ns=key[1],
                                  decision_host_ns=row['decision_host_ns']))
            continue
        matched += 1
        if peak is None or match['decision_to_px4_ms'] > peak['decision_to_px4_ms']:
            peak = dict(match, decision_host_ns=row['decision_host_ns'], phases=phase_times(row))
    if unmatched:
        # A shared remote stamp alone is insufficient to identify the request.
        candidates = {item['remote_response_ns']: [] for item in unmatched}
        for origin, remote in index:
            if remote in candidates:
                candidates[remote].append(origin)
        for item in unmatched:
            item['candidate_origin_ns'] = candidates[item['remote_response_ns']]
    return dict(matched=matched, missing=len(unmatched), unmatched=unmatched, longest=peak)


def owner_window(rows, owner, start, end):
    """Enclose the exchange in complete owner samples. Counters can update in bursts."""
    left = None
    for row in rows:
        if row['role'] != 'owner':
            continue
        if int(row['tid']) != owner:
            raise ValueError('Unexpected owner thread')
        before, after = int(row['before_ns']), int(row['after_ns'])
        if before > after:
            raise ValueError('Reversed scheduling read')
        if after <= start:
            left = row
        if before >= end:
            if left is None:
                return None
            cpu, wait = (int(row[k]) - int(left[k]) for k in ('cpu_ns', 'wait_ns'))
            if min(cpu, wait) < 0:
                raise ValueError('Scheduling counter rewind')
            return dict(window_ms=(after - int(left['before_ns'])) / 1e6,
                        cpu_ms=cpu / 1e6, runnable_wait_ms=wait / 1e6)


def audit(run):
    peaks, timed = {}, []
    exchange, count = longest_exchange(events(run / 'live-events.jsonl'), peaks=peaks, timed_rows=timed)
    protocol = json.loads((run / 'declared-protocol.json').read_text())
    if bool(protocol.get('timesync_phase_timing')) != bool(peaks):
        raise ValueError('Timing records disagree with capture protocol')
    start, end = exchange['decision_host_ns'], exchange['observed_host_ns']
    timing = json.loads((run / 'interpreter-timing.json').read_text())
    records = json.loads((run / 'native-clock-records.json').read_text())
    result = dict(eligible=count, exchange=exchange, decision_to_event_ms=(end - start) / 1e6,
                  native=native_match(records, exchange), owner=None)
    if peaks:
        result.update(phases=phase_times(exchange), phase_peaks=peaks,
                      native_timing=native_peak(records, timed))
    for key in ('wake_gaps', 'collections'):
        result[key] = [dict(row, overlap_ms=overlap / 1e6) for row in timing[key]
                       if (overlap := min(end, row['end_ns']) - max(start, row['start_ns'])) > 0]
    schedule = run / 'supervisor-schedule.csv'
    if schedule.exists():
        ids = json.loads((run / 'supervisor-tasks.json').read_text())
        with schedule.open(newline='') as stream:
            result['owner'] = owner_window(csv.DictReader(stream), ids['owner'], start, end)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    for run in parser.parse_args().runs:
        print(json.dumps(dict(run=str(run), **audit(run))))
