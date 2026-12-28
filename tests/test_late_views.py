"""Late exploration decisions on a synthetic, descent-clear corridor."""
from itertools import product
import unittest

from gazebo.above_floor import above_floor_survey
from gazebo.check_floor_junction import planner_inputs
from gazebo.late_views import (
    ENVELOPE_RADIUS_M, LIDAR_OFFSET, ROUTE_BUDGET_M, VIEW_RANGE_M,
    choose, eligible, late_view_survey, remaining_route_budget,
)


class LateViewsTest(unittest.TestCase):
    def setUp(self):
        self.free = set(product(range(18), range(3), range(3)))
        self.original = (2.75, .75, .75)
        self.first = (4.25, .75, .75)
        self.second = (6.75, .75, .75)
        self.selected = {(-1, 1, 1)}
        self.views = {self.original: self.selected, self.first: self.selected,
                      self.second: {(18, 1, 1)}}

    def decide(self, visited=()):
        return choose((3.26, .75, .75), self.original, self.selected, 2,
                      self.free, set(), set(visited),
                      lambda p, targets, *_: self.views.get(p, set()) & targets)

    def survey(self, planner, sections=2, adjustment=0):
        start = (3.26, .75, .75)
        limit = remaining_route_budget(start, sections, ROUTE_BUDGET_M)
        return planner(start, self.free, set(), ROUTE_BUDGET_M, ENVELOPE_RADIUS_M,
                       view_range_m=VIEW_RANGE_M, sensor_height_m=LIDAR_OFFSET[2],
                       max_goal_distance_m=limit + adjustment, excluded_goals=(),
                       view_model=lambda p, cells, *_: self.views.get(p, set()) & cells)

    def test_only_first_leg_is_proposed(self):
        _, baseline, _ = self.survey(above_floor_survey)
        self.assertEqual(baseline[-1], self.original)
        outcome, path, proposal = self.survey(late_view_survey)
        self.assertEqual(outcome, 'route_proposed')
        self.assertEqual(path[-1], self.first)
        self.assertEqual(proposal['survey_goal_m'], self.first)
        self.assertEqual(proposal['survey_original_goal_m'], self.original)
        self.assertEqual(proposal['survey_next_view_m'], self.second)
        self.assertEqual(proposal['survey_target_voxels'], sorted(self.selected))
        self.assertAlmostEqual(proposal['survey_full_route_distance_m'], 1.01)
        self.assertFalse(proposal['survey_transit'])

    def test_other_budgets_pass_through(self):
        for args in ((1, 0), (5, 0), (2, -.01)):
            self.assertEqual(self.survey(late_view_survey, *args),
                             self.survey(above_floor_survey, *args))

    def test_experiment_requires_matching_replays(self):
        runs, files = planner_inputs(False, False, False, late_views=True)
        self.assertEqual(runs['clock-wake-audit/short/coverage-4107/flight'], 23)
        self.assertEqual({p.name for p in files}, {'late_views.py', 'inspect_verification_budget.py'})
        self.assertEqual(planner_inputs(False, False, False), ({}, []))
        with self.assertRaises(ValueError):
            planner_inputs(False, False, True, late_views=True)

    def test_preserves_target_and_fits_exact_second_section(self):
        choice = self.decide()
        self.assertEqual(choice['first'], self.first)
        self.assertEqual(choice['second'], self.second)
        self.assertAlmostEqual(choice['first_m'], 1.01)
        self.assertEqual(choice['onward_m'], 2.5)
        self.assertEqual(choice['legs'][0][-1], choice['legs'][1][0])

    def test_no_change_if_original_can_reach_any_second_view(self):
        self.views[5.25, .75, .75] = self.views[self.second]
        self.assertEqual(self.decide()['status'], 'already_reachable')

    def test_visited_endpoints_are_excluded_on_both_legs(self):
        self.assertEqual(self.decide([self.first])['status'], 'stranded')
        self.assertEqual(self.decide([self.second])['status'], 'no_second_view')

    def test_unused_first_distance_cannot_extend_second_section(self):
        self.views[7.25, .75, .75] = self.views.pop(self.second)
        self.assertEqual(self.decide()['status'], 'stranded')

    def test_missing_floor_support_blocks_second_view(self):
        self.free.remove((11, 1, 0))
        self.assertEqual(self.decide()['status'], 'no_second_view')

    def test_scope(self):
        row = dict(survey_kind='unknown', survey_goal_retained=False,
                   survey_transit=False, survey_target_voxels=list(self.selected))
        self.assertTrue(eligible(row, 3))
        for sections in (1, 5):
            self.assertFalse(eligible(row, sections))
        for key in ('survey_goal_retained', 'survey_transit', 'survey_resume'):
            self.assertFalse(eligible(dict(row, **{key: True}), 3))
        self.assertFalse(eligible(dict(row, survey_kind='verification'), 3))
