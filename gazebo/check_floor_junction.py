"""Replay the ten reference flights and the five standard mapping regressions."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path

from drone_inspection import gps_free_map, lidar_odometry
from gazebo import fast_mapping_worker as worker, floor_junction, rear_seam, shared_verification
from gazebo.check_rear_seam import hashes
from gazebo import check_surface_seams


VIEW_RUNS = {
    'control-audit/ram-4103/flight': 25, 'control-audit/ram-4105/flight': 22,
    'control-audit/ram-4107/flight': 22, 'buffer-audit/ram-4104/flight': 25,
    'buffer-audit/ram-4106/flight': 24, 'review-audit/ram-4106/flight': 25,
    'review-audit/ram-4107/flight': 24, 'review-audit/ram-4104/flight': 25,
}


def install_mapper(library, above_floor, late_review=False, verification_view=False):
    worker.install_geometry(worker.load_geometry(library))
    gps_free_map.surface_axes = lidar_odometry.surface_axes = worker.surface_axes
    rear_seam.install()
    shared_verification.install()
    floor_junction.install()
    if verification_view:
        if not above_floor or late_review:
            raise ValueError('Verification view requires above-floor planning without late review')
        from gazebo.verification_view import verification_view_survey
        gps_free_map.plan_survey = verification_view_survey
    elif late_review:
        if not above_floor:
            raise ValueError('Late review requires above-floor planning')
        from gazebo.late_review import review_survey
        gps_free_map.plan_survey = review_survey
    elif above_floor:
        from gazebo.above_floor import above_floor_survey
        gps_free_map.plan_survey = above_floor_survey


def audit(name, root, library, above_floor=False, buffered=False, late_review=False, verification_view=False):
    install_mapper(library, above_floor, late_review, verification_view)
    original = check_surface_seams.build_snapshot
    try:
        if buffered:
            from gazebo.beam_buffer import buffered_snapshot
            check_surface_seams.build_snapshot = buffered_snapshot
        result = check_surface_seams.replay((name, name, root))
    finally:
        check_surface_seams.build_snapshot = original
    folder = root/name
    rows = json.loads((folder/'checks.json').read_text())
    for i, row in enumerate(rows, 1):
        snap = json.loads((folder/f'handoff_map-{i:02}.json').read_text())
        if row['checkpoint'] != i or [3, 10, 4] in snap['ever_free']:
            raise ValueError((name, i))
        row.update(run=name, outcome=snap['outcome'])
    return result, rows


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('library', type=Path)
    parser.add_argument('--above-floor', action='store_true')
    parser.add_argument('--buffered', action='store_true')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--late-review', action='store_true')
    mode.add_argument('--verification-view', action='store_true')
    args = parser.parse_args()
    if args.late_review and not args.above_floor:
        parser.error('--late-review requires --above-floor')
    if args.verification_view and not args.above_floor:
        parser.error('--verification-view requires --above-floor')
    args.root.mkdir()
    names = [f'reference-series-01/{seed}/flight' for seed in
             (4105, 4108, 4101, 4102, 4103, 4104, 4106, 4107, 4109, 4110)]
    names += ['lidar-east-wall-history-half-speed-2026-11-28',
              'lidar-east-wall-combined-verification-2026-11-28',
              'lidar-east-wall-raw-partition-2026-12-16',
              'lidar-east-wall-px4-schedule-2026-12-15', 'lidar-east-wall-balanced-goals']
    sources = [args.library, *Path('drone_inspection').glob('*.py'),
               *(Path('gazebo')/f'{name}.py' for name in ('rear_seam', 'fast_mapping_worker',
                 'check_surface_seams', 'check_rear_seam', 'shared_verification',
                 'floor_junction', 'check_floor_junction'))]
    if args.above_floor:
        sources.append(Path('gazebo/above_floor.py'))
    if args.buffered:
        sources.append(Path('gazebo/beam_buffer.py'))
    if args.late_review:
        names = ['buffer-audit/ram-4106/flight', 'buffer-audit/ram-4104/flight'] + names
        sources.append(Path('gazebo/late_review.py'))
    if args.verification_view:
        names = list(VIEW_RUNS) + names
        sources.append(Path('gazebo/verification_view.py'))
    pins = hashes(sources)
    (args.root/'sources.json').write_text(json.dumps(pins, indent=2))
    with ProcessPoolExecutor(max_workers=4, max_tasks_per_child=1) as pool:
        jobs = [pool.submit(audit, name, args.root, args.library, args.above_floor, args.buffered,
                            args.late_review, args.verification_view)
                for name in names]
        results = [job.result() for job in as_completed(jobs)]
    if hashes(sources) != pins:
        raise RuntimeError('Source changed during replay')
    (args.root/'summary.json').write_text(json.dumps([r for r, _ in results], indent=2))
    with (args.root/'map-replay.jsonl').open('x') as stream:
        for _, rows in results:
            for row in rows:
                print(json.dumps(row), file=stream)
