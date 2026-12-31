from itertools import product
import unittest
from unittest.mock import patch

from gazebo.assess_retained_views import choose, eligible
from gazebo.check_floor_junction import planner_inputs
from gazebo.retained_shortcut import (
    ENVELOPE_RADIUS_M, LIDAR_OFFSET, ROUTE_BUDGET_M, VIEW_RANGE_M, shortcut_survey,
)


class RetainedViewTests(unittest.TestCase):
    def setUp(self):
        self.goal = (6.75, .75, .75)
        self.near = (4.75, .75, .75)
        self.first = (5.75, .75, .75)
        self.selected = (19, 1, 1)
        self.extra = (-1, 1, 1)
        self.transit = (0, 1, 3)
        self.snapshot = dict(position_m=(3.26, .75, .75), survey_kind='unknown',
                             survey_goal_retained=True, survey_transit=True,
                             survey_full_route_distance_m=3.51, survey_goal_m=self.goal,
                             survey_target_voxels=[self.selected], path_m=[self.first],
                             free=list(product(range(19), range(3), range(3))), blocked=[])

    def decide(self, passing=True, visited=()):
        def visible(p, cells, *_):
            if p == self.goal:
                return cells & {self.selected}
            if p == self.near:
                return cells & {self.selected, self.extra}
            if p == self.first or passing and 3.6 < p[0] < 4.2:
                return cells & {self.transit}
            return set()
        with patch('gazebo.assess_retained_views.viewpoint_model') as model:
            model.return_value.visible.side_effect = visible
            return choose(self.snapshot, dict(visited_goals=visited))

    def test_retains_goal_and_preserves_transit_sight_line(self):
        result = self.decide()
        self.assertEqual(result['point'], self.near)
        self.assertEqual(result['added'], [self.extra])
        self.assertEqual(result['passing'][0]['cell'], self.transit)
        self.assertIsNone(self.decide(passing=False))
        self.assertIsNone(self.decide(visited=[self.near]))

    def test_scope_requires_two_sections_and_retained_exploration(self):
        self.assertTrue(eligible(self.snapshot, 2))
        self.assertFalse(eligible(self.snapshot, 1))
        for change in (dict(survey_kind='conflicts'), dict(survey_goal_retained=False),
                       dict(survey_full_route_distance_m=5.51), dict(survey_resume=True)):
            self.assertFalse(eligible(dict(self.snapshot, **change), 3))

    def test_live_shortcut_only_changes_the_plan(self):
        snapshot = self.snapshot
        free = set(snapshot['free'])
        original = ('ok', snapshot['path_m'], snapshot)
        def predict(point, cells, *_):
            return cells & ({self.selected, self.extra} if point == self.near else {self.selected})

        def run(limit, visited=()):
            return shortcut_survey(snapshot['position_m'], free, set(), ROUTE_BUDGET_M,
                                   ENVELOPE_RADIUS_M, max_goal_distance_m=limit,
                                   view_range_m=VIEW_RANGE_M, sensor_height_m=LIDAR_OFFSET[2],
                                   excluded_goals=visited, view_model=predict)

        with patch('gazebo.retained_shortcut.late_view_survey', return_value=original) as base:
            _, path, survey = run(6)
            self.assertTrue(base.call_args.kwargs['distant_first'])
            self.assertEqual(path[-1], self.near)
            self.assertFalse(survey['survey_goal_retained'] or survey['survey_transit'])
            self.assertEqual(survey['survey_shortcut_original_goal_m'], self.goal)
            self.assertEqual(survey['survey_target_voxels'], [self.extra, self.selected])
            self.assertEqual(free, set(snapshot['free']))
            self.assertIs(run(3), original)
            self.assertIs(run(6, [self.near]), original)

    def test_replay_inputs_extend_distant_first(self):
        runs, files = planner_inputs(False, False, False, retained_shortcut=True)
        previous, sources = planner_inputs(False, False, False, distant_first=True)
        self.assertEqual(sum(runs.values()) - sum(previous.values()), 48)
        self.assertEqual(files[:-1], sources)
        self.assertEqual(files[-1].name, 'retained_shortcut.py')
        with self.assertRaises(ValueError):
            planner_inputs(False, False, False, distant_first=True, retained_shortcut=True)
