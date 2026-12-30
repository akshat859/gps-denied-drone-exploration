"""Frozen-map target ordering and in-motion visibility checks."""
from itertools import product
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from gazebo.assess_target_order import compare, passage
from gazebo.check_moving_views import evaluate
from gazebo.check_floor_junction import planner_inputs
from gazebo.late_views import (
    ENVELOPE_RADIUS_M, LIDAR_OFFSET, ROUTE_BUDGET_M, VIEW_RANGE_M,
    late_view_survey, remaining_route_budget,
)


class TargetOrderTests(unittest.TestCase):
    def test_distant_mode_pins_forecast_and_both_replay_cases(self):
        runs, sources = planner_inputs(False, False, False, distant_first=True)
        self.assertEqual(runs['native-cpu-audit/coverage-4107/flight'], 23)
        self.assertEqual(runs['clock-wake-audit/short/coverage-4107/flight'], 23)
        self.assertIn(Path('gazebo/assess_target_order.py'), sources)
        with self.assertRaises(ValueError):
            planner_inputs(False, False, False, late_views=True, distant_first=True)

    def test_transit_keeps_only_distant_target_and_revalidates_from_fresh_map(self):
        free = set(product(range(20), range(3), range(3)))
        original_free = free.copy()
        start, goal = (3.26, .75, .75), (8.25, .75, .75)
        near, far = (-1, 1, 1), (20, 1, 1)

        def predict(p, cells, *_):
            if p == goal:
                return cells & {far}
            return cells & {near} if 4 < p[0] < 5 else set()

        def survey(p, sections, **options):
            return late_view_survey(
                p, free, set(), ROUTE_BUDGET_M, ENVELOPE_RADIUS_M,
                view_range_m=VIEW_RANGE_M, sensor_height_m=LIDAR_OFFSET[2],
                view_model=predict, excluded_goals=(),
                max_goal_distance_m=remaining_route_budget(p, sections, ROUTE_BUDGET_M),
                **options)

        _, old_path, old = survey(start, 2)
        self.assertEqual(old_path[-1], (4.25, .75, .75))
        self.assertNotIn('survey_passage_forecast', old)
        _, leg, proposal = survey(start, 2, distant_first=True)
        self.assertTrue(proposal['survey_transit'])
        self.assertEqual(leg[-1], (5.75, .75, .75))
        self.assertEqual(proposal['survey_goal_m'], goal)
        self.assertEqual(proposal['survey_target_voxels'], [far])
        self.assertEqual(proposal['survey_passing_targets'], [near])
        self.assertAlmostEqual(proposal['survey_full_route_distance_m'], 5.01)
        self.assertEqual(free, original_free)
        _, onward, retained = survey(leg[-1], 1, previous=proposal, distant_first=True)
        self.assertTrue(retained['survey_goal_retained'])
        self.assertEqual(onward[-1], goal)
        free.remove((14, 1, 0))
        _, revised, _ = survey(leg[-1], 1, previous=proposal, distant_first=True)
        self.assertFalse(revised and revised[-1] == goal)

    def test_flown_comparison_excludes_stationary_views_and_keeps_unknowns(self):
        with TemporaryDirectory() as tmp:
            run = Path(tmp)
            end = [1., 0., 0.]
            leg = dict(outcome='completed', segments=[dict(target_enu_m=end)])
            handoffs = [leg, {}]
            records = {
                'hover_events': dict(registered_sortie=dict(handoffs=handoffs)),
                'handoff_request-01': dict(remaining_route_sections=3),
                'handoff_map-01': dict(path_m=[[0., 0., 0.], end], free=[[0, 0, 0]], blocked=[]),
                'handoff_map-02': dict(free=[], blocked=[]),
            }
            for name, record in records.items():
                (run/(name+'.json')).write_text(json.dumps(record))
            with patch('gazebo.check_moving_views.viewpoint_model') as model:
                model.return_value.visible.side_effect = lambda p, cells, *_: (
                    cells & ({(1, 0, 0)} if .2 < p[0] < .8 else {(0, 1, 0)}))
                row, = evaluate(run, {(1, 0, 0)})['rows']
                self.assertEqual(row['cell'], (1, 0, 0))
                self.assertEqual(row['outcome'], 'unknown')
                self.assertTrue(row['reference_free'])

    def test_sight_line_must_survive_offsets_and_scan_phases(self):
        path = [(0., 0., 0.), (1., 0., 0.)]
        hit = passage(path, lambda p: 0.2 < p[0] < .8)
        self.assertEqual(hit['cases'], 28)
        self.assertGreater(hit['minimum_count'], 0)
        fragile = passage(path, lambda p: p[2] == 0)
        self.assertGreater(min(fragile['nominal_counts']), 0)
        self.assertEqual(fragile['minimum_count'], 0)

    def test_separate_passes_do_not_accumulate(self):
        path = [(0., 0., 0.), (1., 0., 0.), (0., 0., 0.)]
        self.assertEqual(passage(path, lambda p: True), passage(path[:2], lambda p: True))

    def decide(self, visited=(), near=True, sections=2):
        free = set(product(range(20), range(3), range(3)))
        selected = {(-1, 1, 1)}

        def predict(p, cells, *_):
            if p == (8.25, .75, .75):
                return cells & {(20, 1, 1)}
            return cells & selected if near and 4 < p[0] < 5 else set()

        return compare((3.26, .75, .75), selected, sections, free, set(), set(visited), predict)

    def test_direct_route_preserves_passing_view_without_extra_stop(self):
        result = self.decide()
        self.assertEqual(result['first'], (5.75, .75, .75))
        self.assertEqual(result['second'], (8.25, .75, .75))
        self.assertAlmostEqual(result['first_m'], 2.51)
        self.assertEqual(result['onward_m'], result['onward_limit_m'])
        self.assertGreater(result['passage']['minimum_count'], 0)

    def test_decline_if_visited_unseen_or_over_budget(self):
        self.assertIsNone(self.decide(visited=[(8.25, .75, .75)]))
        self.assertIsNone(self.decide(near=False))
        self.assertIsNone(self.decide(sections=1))
