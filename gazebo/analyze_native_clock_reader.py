"""Check raw Gazebo clock samples and the delay through the native reader."""
import argparse
import json
import math
from pathlib import Path


def rows(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def stamp_ns(clock):
    return int(clock.get('sec', 0)) * 1_000_000_000 + int(clock.get('nsec', 0))


def audit(run):
    raw = {stamp_ns(row['sim']) for row in rows(run / 'gazebo-clock.log')}
    peers = list(rows(run / 'peer-clock.jsonl'))
    delays = sorted(row['host_ns'] - row['native_received_host_ns'] for row in peers)
    common_start, common_end = max(min(raw), peers[0]['simulation_ns']), min(max(raw), peers[-1]['simulation_ns'])
    raw_span = {stamp for stamp in raw if common_start <= stamp <= common_end}
    peer_span = {row['simulation_ns'] for row in peers if common_start <= row['simulation_ns'] <= common_end}
    return dict(raw_samples_in_common_window=len(raw_span), peer_samples_in_common_window=len(peer_span),
                stamps_unique_to_raw=sorted(raw_span-peer_span), stamps_unique_to_peer=sorted(peer_span-raw_span),
                maximum_reader_delivery_ms=delays[-1]/1e6,
                p99_reader_delivery_ms=delays[math.ceil(.99*len(delays))-1]/1e6)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = audit(args.run)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
