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


NEARBY_RUNS = {
    'verification-view-audit/ram-4103/flight': 25,
    'verification-view-audit/ram-4110/flight': 25,
    **VIEW_RUNS,
}


def planner_inputs(late_review, verification_view, nearby, late_views=False, distant_first=False, retained_shortcut=False, calibration=None):
    if sum((late_review, verification_view, nearby, late_views, distant_first, retained_shortcut, calibration is not None)) > 1:
        raise ValueError('Choose one experimental planner')
    if calibration == 'cross_check':
        runs, files = planner_inputs(False, False, False, calibration='calibrated_corners')
        # 4101 stopped before the first handoff in Series 03.
        counts = (25, 25, 1, 25, 25, 25, 25, 25, 4)
        return ({
            'without-cpu0-audit/coverage-4104/flight': 24,
            'without-cpu0-audit/coverage-4101/flight': 25,
            'without-cpu0-audit/coverage-4110/flight': 25,
            'calibrated-corners-audit/coverage-4108/flight': 25,
            **{f'reference-series-03/{seed}/flight': n for seed, n in enumerate(counts, 4102)},
            **runs,
        }, [*files, Path('gazebo/cross_check.py')])
    if calibration is not None:
        if calibration not in ('level_ray', 'calibrated_corners'):
            raise ValueError('Unknown inspection calibration')
        runs, files = planner_inputs(False, False, False, retained_shortcut=True)
        # Seed 4101 stopped before the first map.
        counts = (25, 19, 25, 12, 25, 25, 25, 25, 25)
        recent = {f'reference-series-02/{seed}/flight': n
                  for seed, n in enumerate(counts, 4102)}
        recent['azimuth-corner-audit/coverage-4108/flight'] = 20
        module = 'level_ray' if calibration == 'level_ray' else 'azimuth_corner'
        return ({**recent, **runs}, [*files, Path('gazebo') / (module + '.py')])
    if retained_shortcut:
        runs, files = planner_inputs(False, False, False, distant_first=True)
        return ({
            'distant-first-audit/coverage-4107/flight': 25,
            'floor-audit/fresh-4108/flight': 23,
            **runs,
        }, [*files, Path('gazebo/retained_shortcut.py')])
    if distant_first:
        runs, files = planner_inputs(False, False, False, late_views=True)
        return ({
            'native-cpu-audit/coverage-4107/flight': 23,
            'cpu-timing-audit/coverage-4107/flight': 22,
            'queue-timing-audit/coverage-4107/flight': 25,
            'late-views-audit/coverage-4107/flight': 20,
            **runs,
        }, [*files, Path('gazebo/assess_target_order.py')])
    if late_views:
        runs = {'clock-wake-audit/short/coverage-4107/flight': 23, **NEARBY_RUNS}
        return runs, [Path('gazebo/late_views.py'), Path('gazebo/inspect_verification_budget.py')]
    if nearby:
        return NEARBY_RUNS, [Path('gazebo/nearby_exploration.py')]
    if verification_view:
        return VIEW_RUNS, [Path('gazebo/verification_view.py')]
    if late_review:
        return ({'buffer-audit/ram-4106/flight': 24, 'buffer-audit/ram-4104/flight': 25},
                [Path('gazebo/late_review.py')])
    return {}, []


def planner_flags(parser):
    parser.add_argument('--above-floor', action='store_true')
    parser.add_argument('--buffered', action='store_true')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--late-review', action='store_true')
    mode.add_argument('--verification-view', action='store_true')
    mode.add_argument('--level-ray', dest='calibration', action='store_const', const='level_ray')
    mode.add_argument('--calibrated-corners', dest='calibration', action='store_const', const='calibrated_corners')
    mode.add_argument('--cross-check', dest='calibration', action='store_const', const='cross_check')
    mode.add_argument('--retained-shortcut', action='store_true')
    mode.add_argument('--distant-first', action='store_true')
    mode.add_argument('--late-views', action='store_true')
    mode.add_argument('--nearby', action='store_true')


def install_mapper(library, above_floor, late_review=False, verification_view=False, nearby=False, late_views=False, distant_first=False, retained_shortcut=False, calibration=None):
    _, sources = planner_inputs(late_review, verification_view, nearby, late_views, distant_first, retained_shortcut, calibration)
    if sources and not above_floor:
        raise ValueError('Experimental planners require above-floor planning')
    worker.install_geometry(worker.load_geometry(library))
    gps_free_map.surface_axes = lidar_odometry.surface_axes = worker.surface_axes
    rear_seam.install()
    shared_verification.install()
    floor_junction.install()
    if calibration == 'level_ray':
        from gazebo import level_ray
        level_ray.install()
    elif calibration in ('calibrated_corners', 'cross_check'):
        from gazebo import azimuth_corner
        azimuth_corner.install()
    if calibration == 'cross_check':
        from gazebo.cross_check import cross_check_survey
        gps_free_map.plan_survey = cross_check_survey
    elif retained_shortcut or calibration:
        from gazebo.retained_shortcut import shortcut_survey
        gps_free_map.plan_survey = shortcut_survey
    elif late_views or distant_first:
        from functools import partial
        from gazebo.late_views import late_view_survey
        gps_free_map.plan_survey = partial(late_view_survey, distant_first=True) if distant_first else late_view_survey
    elif nearby:
        from gazebo.nearby_exploration import nearby_survey
        gps_free_map.plan_survey = nearby_survey
    elif verification_view:
        from gazebo.verification_view import verification_view_survey
        gps_free_map.plan_survey = verification_view_survey
    elif late_review:
        from gazebo.late_review import review_survey
        gps_free_map.plan_survey = review_survey
    elif above_floor:
        from gazebo.above_floor import above_floor_survey
        gps_free_map.plan_survey = above_floor_survey


def audit(name, root, library, above_floor=False, buffered=False, late_review=False,
          verification_view=False, nearby=False, late_views=False, distant_first=False, retained_shortcut=False, calibration=None):
    install_mapper(library, above_floor, late_review, verification_view, nearby, late_views, distant_first, retained_shortcut, calibration)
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
    planner_flags(parser)
    args = parser.parse_args()
    runs, extra = planner_inputs(args.late_review, args.verification_view, args.nearby, args.late_views, args.distant_first, args.retained_shortcut, args.calibration)
    if extra and not args.above_floor:
        parser.error('experimental planners require --above-floor')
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
    names = list(runs) + names
    sources.extend(extra)
    pins = hashes(sources)
    (args.root/'sources.json').write_text(json.dumps(pins, indent=2))
    with ProcessPoolExecutor(max_workers=4, max_tasks_per_child=1) as pool:
        jobs = [pool.submit(audit, name, args.root, args.library, args.above_floor, args.buffered,
                            args.late_review, args.verification_view, args.nearby, args.late_views, args.distant_first, args.retained_shortcut, args.calibration)
                for name in names]
        results = [job.result() for job in as_completed(jobs)]
    if hashes(sources) != pins:
        raise RuntimeError('Source changed during replay')
    (args.root/'summary.json').write_text(json.dumps([r for r, _ in results], indent=2))
    with (args.root/'map-replay.jsonl').open('x') as stream:
        for _, rows in results:
            for row in rows:
                print(json.dumps(row), file=stream)
