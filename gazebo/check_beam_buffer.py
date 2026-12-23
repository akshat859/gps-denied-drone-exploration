"""Compare full above-floor handoff snapshots using the same recorded prior."""
import argparse
from contextlib import nullcontext
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

from drone_inspection.registered_handoff import build_snapshot
from gazebo.beam_buffer import buffered_beams
from gazebo.check_floor_junction import install_mapper


def check(run, checkpoint, *, paired=False):
    expected = json.loads((run / f'handoff_map-{checkpoint:02d}.json').read_text())
    result = dict(run=str(run), checkpoint=checkpoint)
    modes = [True]
    if paired:
        # Alternate the first reader to reduce file cache bias.
        modes = [True, False] if checkpoint % 2 == 0 else [False, True]
    for fast in modes:
        with TemporaryDirectory() as directory:
            root = Path(directory)
            with (buffered_beams(root) if fast else nullcontext(root)) as scratch:
                start = perf_counter()
                actual = build_snapshot(run, scratch, checkpoint, map_dir=run)
                result['buffer_s' if fast else 'csv_s'] = perf_counter() - start
        actual = json.loads(json.dumps(actual))
        if actual != expected:
            keys = set(expected) ^ set(actual)
            keys.update(k for k in expected.keys() & actual.keys() if expected[k] != actual[k])
            raise ValueError(f'{run} checkpoint {checkpoint} buffered={fast} differs in {sorted(keys)}')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('library', type=Path)
    parser.add_argument('run', type=Path)
    parser.add_argument('checkpoints', nargs='*', type=int)
    parser.add_argument('--paired', action='store_true')
    args = parser.parse_args()
    install_mapper(args.library, above_floor=True)
    checkpoints = args.checkpoints or [
        int(p.stem.split('-')[-1]) for p in sorted(args.run.glob('handoff_map-*.json'))]
    if not checkpoints:
        parser.error('No recorded checkpoints')
    for checkpoint in checkpoints:
        print(json.dumps(check(args.run, checkpoint, paired=args.paired)), flush=True)
