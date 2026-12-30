from itertools import product
import unittest
from unittest.mock import patch

from gazebo.assess_retained_views import choose, eligible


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
