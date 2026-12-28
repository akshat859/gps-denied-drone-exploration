"""Locate expired TIMESYNC observation waits on the recorded host timeline."""
import argparse
from collections import Counter
import json
from pathlib import Path

from gazebo.analyze_udp_arrival import events
from gazebo.clocked_timesync_exchange import OBSERVATION_WAIT_NS
from gazebo.inspect_clock_gap import accepted_records


def mission(rows):
    opened = False
    exchanges = []
    rejected = None
    for row in rows:
        kind = row['kind']
        if kind == 'command_api_completed' and row['command'] == 21:
            if not exchanges:
                raise ValueError('No mission exchanges before LAND')
            return exchanges, rejected
        if kind == 'measured_clock_gate_open':
            opened = True
        if not opened:
            continue
        if kind == 'owner_timesync_exchange':
            exchanges.append(row)
        elif kind == 'clock_admission_rejected' and rejected is None:
            rejected = row['checked_host_ns']
    raise ValueError('Missing first LAND')


def expiries(exchanges, peers):
    expired = 'observation_wait_expired'
    targets = {r['native_origin_ns'] for r in exchanges if r['outcome'] == expired}
    samples = {}
    for row in peers:
        stamp = row['simulation_ns']
        if stamp in targets and not row['suppressed']:
            if stamp in samples:
                raise ValueError('Ambiguous peer observation')
            samples[stamp] = row
    counts = Counter()
    longest, current = [], []
    for row in exchanges:
        if row['outcome'] != expired:
            current = []
            continue
        request = row['request_host_ns']
        deadline = request + OBSERVATION_WAIT_NS
        decision = row['decision_host_ns']
        if decision <= deadline:
            raise ValueError('Expiry inside observation budget')
        origin = row['native_origin_ns']
        detail = dict(origin_ns=origin, request_ns=request, wait_ms=(decision - request) / 1e6)
        stage = 'missing'
        if origin in samples:
            peer = samples[origin]
            native, reader = peer['native_received_host_ns'], peer['host_ns']
            if reader < native:
                raise ValueError('Reversed callback and reader timestamps')
            detail.update(native_ms=(native - request) / 1e6, reader_ms=(reader - request) / 1e6)
            stage = ('native_late' if native > deadline else
                     'reader_late' if reader > deadline else 'both_in_time')
        counts[stage] += 1
        current.append(dict(detail, stage=stage))
        if len(current) > len(longest):
            longest = current
    return dict(exchanges=len(exchanges), expired=sum(counts.values()), stages=counts,
                longest_streak=longest)


def replacement(records, checked):
    """Locate the next accepted receipt after the rejected admission."""
    if checked is None:
        return None
    for row in accepted_records(records):
        if row['host_ns'] > checked:
            sent = int(row['record'].split(',')[2])
            return dict(sent_from_check_ms=(sent - checked) / 1e6,
                        received_from_check_ms=(row['host_ns'] - checked) / 1e6)
    return None


def audit(run):
    exchanges, checked = mission(events(run / 'live-events.jsonl'))
    result = expiries(exchanges, events(run / 'peer-clock.jsonl'))
    result['first_rejection_ns'] = checked
    if checked is not None:
        records = json.loads((run / 'native-clock-records.json').read_text())
        result['next_confirmation'] = replacement(records, checked)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    for run in parser.parse_args().runs:
        print(json.dumps(dict(run=str(run), **audit(run))))
