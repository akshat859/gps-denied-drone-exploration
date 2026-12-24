import unittest
from unittest.mock import patch

from gazebo.late_review import review_survey


class ReviewTests(unittest.TestCase):
    def setUp(self):
        self.start = (.25, .25, 1.25)
        self.goal = (5.25, .25, 1.25)
        self.local = (.25, 1.25, 1.25)
        self.end = (2.75, .25, 1.25)
        self.cell = (2, 2, 2)
        self.original = ('route_proposed', (self.start, self.end), dict(
            survey_kind='unknown', survey_transit=True, survey_goal_retained=True,
            survey_goal_m=self.goal, survey_full_route_distance_m=5.,
            survey_target_voxels=[(10, 2, 1)]))
        self.previous = dict(blocked=[list(self.cell)])
        self.options = dict(previous=self.previous, max_goal_distance_m=10.,
            reobserve={self.cell}, verification_score=lambda *args: (.2, .2),
            verification_refine=lambda p, targets, *args: targets.copy() if p == self.local else set(),
            verification_view_model=lambda *args: {self.cell}, excluded_goals=set(),
            view_range_m=5., sensor_height_m=.1)
        self.routes = [('route_proposed', (self.start, self.local)),
                       ('route_proposed', (self.local, self.start, self.goal))]

    def decide(self):
        with (patch('gazebo.late_review.above_floor_survey', return_value=self.original),
              patch('gazebo.late_review.plan', side_effect=self.routes) as planner):
            result = review_survey(self.start, set(), {self.cell}, 3., .65, **self.options)
            for call in planner.call_args_list:
                self.assertTrue(call.kwargs['require_clear_descent'])
            return result

    def test_preserves_goal_and_only_reviews_once(self):
        _, path, decision = self.decide()
        self.assertEqual(path[-1], self.local)
        self.assertEqual(decision['survey_resume']['survey_goal_m'], self.goal)
        self.assertEqual(decision['survey_target_voxels'], [self.cell])
        self.previous.update(decision)
        self.routes = []
        _, path, decision = self.decide()
        self.assertEqual(path[-1], self.end)
        self.assertTrue(decision['survey_review_used'])

    def test_rejects_unreachable_or_long_return(self):
        for onward in ((), (self.local, (0, 7, 1), self.goal)):
            self.routes[1] = ('unused', onward)
            self.assertIs(self.decide(), self.original)

    def test_requires_spare_budget_and_late_transit(self):
        self.routes = []
        for limit in (None, 7.5, 22.5):
            self.options['max_goal_distance_m'] = limit
            self.assertIs(self.decide(), self.original)

    def test_skip_new_disputes_slow_holds_and_visible_targets(self):
        self.routes = []
        for change in (dict(previous={}), dict(verification_score=lambda *args: (.1, .1)),
                       dict(verification_refine=lambda p, targets, *args: targets.copy())):
            with patch.dict(self.options, change):
                self.assertIs(self.decide(), self.original)
