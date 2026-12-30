"""Report a planned series separately from scored simulator experiments."""
import argparse
from collections import Counter
import json
from pathlib import Path

from gazebo.repeat_coverage import SERIES, read, summarize


def trial(folder, planned_seed=None):
    seed = read(folder/'attempt.json')['seed']
    if planned_seed is not None and seed != planned_seed:
        raise ValueError(f'Unexpected seed in {folder}')
    launch = 'launch-seed.txt' if (folder/'launch-seed.txt').exists() else 'seed.txt'
    if (folder/launch).read_text().splitlines() != [str(seed)]:
        raise ValueError(f'Launch seed mismatch in {folder}')
    qualification = read(folder/'score/qualification.json')
    summary = summarize(qualification)
    stored = read(folder/'result.json')
    if stored.get('capture_exit'):
        summary.update(passed=False, capture_exit=stored['capture_exit'])
    if any(stored.get(key) != value for key, value in summary.items()):
        raise ValueError(f'Stored result disagrees with qualification in {folder}')
    coverage = qualification.get('coverage') or {}
    return dict(folder=str(folder), seed=seed, outcome=coverage.get('flight_outcome'), **summary)


def totals(rows):
    outcomes = Counter()
    for row in rows:
        if row['passed']:
            outcomes['qualified'] += 1
        elif row['failed_checks'] == ['confirmed_cell_floor']:
            outcomes['coverage_only'] += 1
        elif row['outcome'] in ('insufficient_start_clearance', 'no_frontier_within_budget'):
            outcomes[row['outcome']] += 1
        else:
            outcomes['other_failure'] += 1
    return dict(attempts=len(rows), passed=sum(r['passed'] for r in rows),
                completed=sum(r['routes'] == 24 for r in rows),
                reached_cell_floor=sum((r['cells'] or 0) >= 1771 for r in rows),
                outcomes=outcomes, seeds=sorted({r['seed'] for r in rows}))


def report(series):
    plan = read(series/'plan.json')
    seeds = plan['seeds']
    if not seeds or len(seeds) != len(set(seeds)) or plan['required_passes'] != len(seeds):
        raise ValueError('Expected distinct seeds and an all-pass series')
    rows = [trial(series/str(seed), seed) for seed in seeds]
    # Only folders explicitly under experiment archives belong to this inventory.
    files = sorted(series.parent.glob('*-audit/**/score/qualification.json'))
    experiments = [trial(p.parents[1]) for p in files if series not in p.parents]
    return dict(series=dict(folder=str(series), required=plan['required_passes'],
                            totals=totals(rows), flights=rows),
                scored_experiments=dict(totals=totals(experiments), flights=experiments))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('series', nargs='?', default=SERIES, type=Path)
    args = parser.parse_args()
    print(json.dumps(report(args.series), indent=2))
