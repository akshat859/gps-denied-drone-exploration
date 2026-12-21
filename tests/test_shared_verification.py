import unittest
from itertools import product

from drone_inspection.frontier_3d import center, plan_survey
from drone_inspection.gps_free_map import ReplayState
from gazebo.shared_verification import shared_survey


class SharedVerificationTests(unittest.TestCase):
    def setUp(self):
        self.free = set(product(range(-2, 14), range(-3, 4), range(6)))
        self.start = center((0, 0, 2))
        self.local = center((0, 1, 2))
        self.shared = center((0, 2, 2))
        self.goal = center((8, 0, 2))
        self.trigger, self.extra = (20, 1, 2), (21, 1, 2)
        self.state = ReplayState()
        self.previous = dict(survey_goal_m=self.goal, survey_kind='unknown',
                             survey_target_voxels=[(20, 0, 2)], free=[self.trigger])

    def view(self, point, targets, *args):
        if point == self.shared:
            return targets
        return targets & {self.trigger} if point == self.local else set()

    def propose(self, planner=shared_survey, **overrides):
        options = dict(view_range_m=5., sensor_height_m=0., view_model=self.view,
                       verification_view_model=self.view, verification_refine=self.view,
                       verification_score=lambda p, cells, d: self.state.verification_plan(cells, d)['score'],
                       early_verification=True, reobserve={self.trigger, self.extra},
                       excluded_goals=set(), previous=self.previous, max_goal_distance_m=10.)
        return planner(self.start, self.free, set(), 1., .1, **dict(options, **overrides))

    def test_detour_keeps_original_targets_and_resume(self):
        # The combined view is on a shortest route to the exploration goal.
        self.previous['survey_goal_m'] = center((8, 2, 2))
        _, path, original = self.propose(plan_survey)
        self.assertEqual(path[-1], self.local)
        _, route, survey = self.propose()
        self.assertEqual(route[-1], self.shared)
        self.assertEqual(survey['survey_resume'], original['survey_resume'])
        self.assertEqual(survey['survey_original_targets'], [self.trigger])
        self.assertEqual(survey['survey_target_voxels'], [self.trigger, self.extra])
        self.assertEqual(survey['survey_full_route_distance_m'], 1.)

    def test_avoid_backtracking_without_changing_the_exploration_goal(self):
        _, route, survey = self.propose()
        self.assertEqual(survey['survey_goal_m'], self.goal)
        self.assertEqual(survey['survey_skipped_detour_extra_m'], 2.)
        self.assertEqual(survey['survey_skipped_detour_goal_m'], self.shared)
        self.assertEqual(route, self.propose(plan_survey, early_verification=False)[1])
        self.assertNotIn('survey_resume', survey)

    def test_exactly_one_extra_section_still_allows_verification(self):
        _, route, survey = self.propose(excluded_goals={self.shared})
        self.assertEqual(route[-1], self.local)
        self.assertEqual(survey['survey_resume']['survey_goal_m'], self.goal)

    def test_followup_stays_bounded(self):
        prior = dict(survey_goal_m=self.start, survey_kind='conflicts', survey_target_voxels=[self.trigger])
        _, route, survey = self.propose(previous=prior)
        self.assertTrue(survey['survey_followup'])
        self.assertEqual(route[-1], self.shared)
        self.assertEqual(self.propose(previous=prior, excluded_goals={self.shared})[1][-1], self.local)

    def test_reject_lost_target_long_hold_or_unreachable_resume(self):
        def refined(point, cells, *args):
            return self.view(point, cells) - ({self.trigger} if point == self.shared else set())

        for options in (dict(verification_refine=refined), dict(max_goal_distance_m=5.5)):
            self.assertEqual(self.propose(**options), self.propose(plan_survey, **options))
        self.state.history.returns[self.extra] = 10
        self.assertEqual(self.propose(), self.propose(plan_survey))

    def test_unclear_descent_prevents_combination(self):
        self.free.remove((0, 2, 0))
        self.assertEqual(self.propose()[1][-1], self.local)
