from itertools import product
import unittest
from unittest.mock import patch

from drone_inspection.frontier_3d import remaining_route_budget
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, leg_envelope_confirmed
from gazebo.check_floor_junction import planner_inputs
from gazebo.cross_check import cross_check_survey, sight_angle


class CrossCheckTests(unittest.TestCase):
    def setUp(self):
        self.start = (7.749, 1.25, 2.25)
        self.goal = (7.25, 1.75, 1.75)
        self.cell = (13, 0, 3)
        self.free = set(product(range(10, 20), range(8), range(6)))
        self.previous = dict(survey_kind='conflicts', survey_transit=False,
                             survey_goal_m=(7.75, 1.25, 2.25), survey_required_free_scans=236,
                             survey_target_voxels=[self.cell], blocked=[self.cell],
                             scan_history=dict(returns=[[self.cell, 37]]))
        self.original = ('no_frontier_within_budget', (), {})

    def decide(self, sections=1, excluded=(), hits=None):
        def visible(point, cells, grid, *_):
            self.assertNotIn(self.cell, grid)
            return cells if point == self.goal else set()

        with patch('gazebo.cross_check.shortcut_survey', return_value=self.original):
            return cross_check_survey(
                self.start, self.free, hits or set(), ROUTE_BUDGET_M, ENVELOPE_RADIUS_M,
                max_goal_distance_m=remaining_route_budget(self.start, sections, ROUTE_BUDGET_M),
                view_range_m=VIEW_RANGE_M, sensor_height_m=LIDAR_OFFSET[2],
                excluded_goals=excluded, previous=self.previous, verification_refine=visible)

    def test_rechecks_without_using_target_for_clearance(self):
        before = self.free.copy()
        result, path, survey = self.decide()
        self.assertEqual(result, 'route_proposed')
        self.assertTrue(leg_envelope_confirmed(path, self.free - {self.cell}))
        self.assertEqual(path[-1], self.goal)
        self.assertEqual(survey['survey_target_voxels'], [self.cell])
        self.assertAlmostEqual(survey['survey_full_route_distance_m'], 1.501)
        self.assertGreater(survey['survey_min_angle_deg'], 30)
        self.assertEqual(self.free, before)
        self.assertIs(self.decide(excluded={self.goal}), self.original)
        self.assertIs(self.decide(hits={(14, 3, 0)}), self.original)

    def test_only_freshly_reconfirmed_long_holds(self):
        self.assertIs(self.decide(sections=2), self.original)
        self.assertIs(self.decide(hits={self.cell}), self.original)
        for change in (dict(survey_transit=True), dict(blocked=[]), dict(survey_kind='unknown'),
                       dict(scan_history=dict(returns=[[self.cell, 1]])),
                       dict(survey_required_free_scans=29), dict(survey_goal_m=self.goal)):
            with patch.dict(self.previous, change):
                self.assertIs(self.decide(), self.original)
        self.free.remove(self.cell)
        self.assertIs(self.decide(), self.original)

    def test_does_not_override_other_outcomes_or_repeat_same_angle(self):
        for outcome in ('route_proposed', 'insufficient_start_clearance', 'blocked_grid_connector'):
            self.original = (outcome, (), {})
            self.assertIs(self.decide(), self.original)
        self.original = ('no_frontier_within_budget', (), {})
        self.goal = (8.25, 1.75, 2.25)
        self.assertLess(sight_angle(self.start, self.goal, self.cell), 30)
        self.assertIs(self.decide(), self.original)

    def test_replay_extends_calibrated_checks(self):
        earlier, sources = planner_inputs(False, False, False, calibration='calibrated_corners')
        runs, files = planner_inputs(False, False, False, calibration='cross_check')
        self.assertEqual(sum(runs.values()) - sum(earlier.values()), 279)
        self.assertEqual(files[:-1], sources)
        self.assertEqual(files[-1].name, 'cross_check.py')
