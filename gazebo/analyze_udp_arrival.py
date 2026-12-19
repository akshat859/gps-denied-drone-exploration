"""Compare kernel arrival and MAVLink owner timing around a simulated flight stop."""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path


def events(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def paired_packet(row):
    stamp = row['socket_timestamp']
    if stamp is None or stamp['clock_pair_span_ns'] > 1_000_000:
        return None
    delay = stamp['read_realtime_ns'] - stamp['kernel_realtime_ns']
    if delay < 0:
        return None
    return dict(owner_ns=row['owner_receive_host_ns'], realtime_offset_ns=stamp['read_realtime_ns']-stamp['read_host_ns'],
                queue_delay_ms=delay/1e6, estimated_kernel_ns=stamp['read_host_ns']-delay,
                native_origin_ns=row['native_origin_ns'])


def summarize(rows, stop_ns):
    packets = [packet for row in rows if (packet := paired_packet(row)) is not None]
    waits = sorted(pkt['queue_delay_ms'] for pkt in packets)
    near = [pkt for pkt in packets if abs(pkt['owner_ns']-stop_ns) <= 500_000_000] if stop_ns else []
    jumps = [abs(b['realtime_offset_ns']-a['realtime_offset_ns']) for a,b in zip(near, near[1:])]
    pairs = [(a,b) for a,b in zip(near,near[1:])]
    intervals = [dict(owner_gap_ms=(end['owner_ns']-start['owner_ns'])/1e6,
                      estimated_kernel_gap_ms=(end['estimated_kernel_ns']-start['estimated_kernel_ns'])/1e6,
                      from_stop_ms=[(p['owner_ns']-stop_ns)/1e6 for p in (start,end)],
                      simulation_spacing_ms=(end['native_origin_ns']-start['native_origin_ns'])/1e6)
                 for start,end in pairs]
    return dict(decoded=len(rows), matched=len(packets), p99_kernel_queue_ms=waits[math.ceil(.99*len(waits))-1] if waits else None,
                max_kernel_queue_ms=waits[-1] if waits else None,
                peak_near_stop=max(near,key=lambda p:p['queue_delay_ms'],default=None),
                largest_owner_gap_near_stop=max(intervals,key=lambda p:p['owner_gap_ms'],default=None),
                max_clock_offset_step_near_stop_ms=max(jumps,default=0)/1e6)


def audit(run):
    supervisor = json.loads((run/'live-supervisor.json').read_text())
    first_fault = supervisor['first_fault']
    streams = defaultdict(list)
    land_ns = None
    last_clock_rejection = None
    last_clock_expiry = None
    for row in events(run/'live-events.jsonl'):
        if row['kind'] == 'mavlink_socket_arrival':
            streams[row['mavlink_type']].append(row)
        elif row['kind'] == 'command_api_completed' and row.get('command') == 21 and land_ns is None:
            land_ns = row['observed_host_ns']
        elif row['kind'] == 'clock_admission_rejected' and land_ns is None:
            last_clock_rejection = row['checked_host_ns']
        elif (row['kind'] == 'clock_transport_qualification_changed' and row['previous'] == 'OPEN'
              and row['current'] == 'WARMUP' and land_ns is None):
            last_clock_expiry = row['checked_host_ns']
    if first_fault:
        stop_ns = first_fault['observed_host_ns']
        reason = first_fault['reason']
    elif land_ns and last_clock_rejection and land_ns-last_clock_rejection <= 250_000_000:
        stop_ns = last_clock_rejection
        reason = 'clock_admission_rejected'
    elif land_ns and last_clock_expiry and land_ns-last_clock_expiry <= 250_000_000:
        stop_ns = last_clock_expiry
        reason = 'clock_transport_returned_to_warmup'
    else:
        stop_ns = land_ns
        reason = 'landing_request'
    return dict(stop_host_ns=stop_ns, anchor=reason, streams={name:summarize(rows,stop_ns) for name,rows in streams.items()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    with args.output.open('x') as stream:
        json.dump(audit(args.run), stream, indent=2)
        stream.write('\n')
