"""Measure target status after completed verification stops in recorded flights."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path


def observations(maps, holds):
    """Count one observation per target per visit, including repeat visits."""
    completed = {h['handoff'] for h in holds if h['completed']}
    free = [set(map(tuple, m['free'])) for m in maps]
    blocked = [set(map(tuple, m['blocked'])) for m in maps]
    for i, (before, after) in enumerate(zip(maps, maps[1:])):
        if (i + 1 not in completed or before.get('survey_kind') != 'conflicts'
                or before.get('survey_transit')
                or math.dist(after['position_m'], before['survey_goal_m']) > .15):
            continue
        first_review = bool(before.get('survey_review_used') and
                            (not i or not maps[i-1].get('survey_review_used')))
        for cell in sorted(set(map(tuple, before['survey_target_voxels'])) & blocked[i]):
            immediate = cell in free[i+1]
            final = cell in free[-1]
            status = ('retained' if final else 'lost') if immediate else (
                'later_free' if final else 'unresolved')
            yield dict(handoff=i+1, cell=cell, review=first_review, status=status,
                       final_blocked=cell in blocked[-1],
                       first_reblocked=next((j+1 for j in range(i+2, len(maps))
                                             if cell in blocked[j]), None) if immediate else None)


def inspect(folder):
    files = sorted((folder/'flight').glob('handoff_map-*.json'))
    if not files or any(p.name != f'handoff_map-{i:02d}.json' for i, p in enumerate(files, 1)):
        raise ValueError(f'Missing map checkpoint in {folder}')
    maps = [json.loads(p.read_text()) for p in files]
    holds = json.loads((folder/'score/survey-holds.json').read_text())
    rows = list(observations(maps, holds))
    return dict(folder=str(folder), checkpoints=len(maps),
                visits=len({r['handoff'] for r in rows}),
                counts=Counter(r['status'] for r in rows), targets=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='+')
    for folder in parser.parse_args().folders:
        print(json.dumps(inspect(folder)))
