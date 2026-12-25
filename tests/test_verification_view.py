from itertools import product
import unittest
from unittest.mock import patch

from drone_inspection.registered_handoff import leg_envelope_confirmed
from gazebo.verification_view import verification_view_survey


class VerificationViewTests(unittest.TestCase):
    def setUp(self):
        self.start = (.25, .25, 1.25)
        self.old = (.75, .25, 1.25)
        self.new = (.25, .75, 1.25)
        self.goal = (1.25, 1.25, 1.25)
        self.free = set(product(range(-2, 6), range(-2, 6), range(5)))
        self.required, self.other = (6, 1, 1), (6, 1, 2)
        self.conflicts = {self.required, self.other}
        self.seen, self.extra, self.below = (1, 6, 0), (2, 6, 0), (2, 6, -1)
        self.views = {self.old: {self.seen}, self.new: {self.seen, self.extra, self.below}}
        self.stable = {self.old: self.conflicts, self.new: self.conflicts}
        self.resume = dict(survey_kind='unknown', survey_goal_m=self.goal)
        self.survey = dict(survey_kind='conflicts', survey_transit=False, survey_resume=self.resume,
                           survey_target_voxels=[self.required], survey_goal_m=self.old,
                           survey_full_route_distance_m=.5)
        self.original = ('route_proposed', (self.start, self.old), self.survey)
        self.options = dict(max_goal_distance_m=5., excluded_goals=set(), reobserve=self.conflicts,
                            view_range_m=5., sensor_height_m=.1,
                            view_model=lambda p, cells, *args: self.views.get(p, set()) & cells,
                            verification_view_model=lambda p, cells, *args: cells,
                            verification_refine=lambda p, cells, *args: self.stable.get(p, set()) & cells,
                            verification_score=lambda *args: (.1, .1))

    def decide(self):
        with (patch('gazebo.verification_view.above_floor_survey', return_value=self.original),
              patch('gazebo.verification_view.unknown_frontiers',
                    return_value={self.seen, self.extra, self.below})):
            return verification_view_survey(self.start, self.free, self.conflicts, 3., .65, **self.options)

    def test_equal_distance_preserves_targets_and_resume(self):
        _, path, survey = self.decide()
        self.assertEqual(path[-1], self.new)
        self.assertTrue(leg_envelope_confirmed(path, self.free))
        self.assertEqual(survey['survey_target_voxels'], [self.required])
        self.assertEqual(survey['survey_extra_frontiers'], [self.extra])
        self.assertEqual(survey['survey_full_route_distance_m'], .5)
        self.assertEqual(survey['survey_revised_onward_m'], survey['survey_original_onward_m'])
        self.assertEqual(survey['survey_resume'], self.resume)
        self.assertEqual(self.survey['survey_goal_m'], self.old)

    def test_incidental_conflict_or_frontier_loss_rejects_swap(self):
        self.stable[self.new] = {self.required}
        self.assertIs(self.decide(), self.original)
        self.stable[self.new] = self.conflicts
        self.views[self.new] = {self.extra}
        self.assertIs(self.decide(), self.original)
        self.views[self.new] = {self.seen, self.below}
        self.assertIs(self.decide(), self.original)

    def test_return_distance_and_reserve(self):
        self.resume['survey_goal_m'] = (1.25, .25, 1.25)
        self.assertIs(self.decide(), self.original)
        self.resume['survey_goal_m'] = self.goal
        self.options['max_goal_distance_m'] = 4.
        self.assertIs(self.decide(), self.original)

    def test_excluded_and_unclear_descent(self):
        self.options['excluded_goals'] = {self.new}
        self.assertIs(self.decide(), self.original)
        self.options['excluded_goals'] = set()
        self.free.remove((0, 2, 0))
        self.assertIs(self.decide(), self.original)

    def test_no_change_outside_scheduled_verification(self):
        self.survey['survey_transit'] = True
        self.assertIs(self.decide(), self.original)
        self.survey['survey_transit'] = False
        self.survey.pop('survey_resume')
        self.assertIs(self.decide(), self.original)
