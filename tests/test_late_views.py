"""Late exploration decisions on a synthetic, descent-clear corridor."""
from itertools import product
import unittest

from gazebo.assess_late_views import choose, eligible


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
