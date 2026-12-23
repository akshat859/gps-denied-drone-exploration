import unittest
from unittest.mock import patch

from gazebo.above_floor import above_floor_survey, floor_view


class AboveFloorTests(unittest.TestCase):
    def test_ground_layer_is_visible_and_evidence_unchanged(self):
        cells = {(0, 0, -1), (1, 2, 0), (2, 3, 4)}
        visible = floor_view(lambda point, targets, *args: targets)
        self.assertEqual(visible((0, 0, 1), cells), {(1, 2, 0), (2, 3, 4)})
        self.assertEqual(len(cells), 3)

    @patch('gazebo.above_floor.shared_survey')
    def test_reselection_preserves_mission_budget_and_reuses_predictions(self, planner):
        cells = {(0, 0, -1), (1, 2, 0)}
        calls = []
        def predict(point, targets, *args):
            calls.append(point)
            return targets

        def choose(**options):
            visible = options['view_model']((1, 1, 1), cells, set(), 5., 0.)
            return 'route_proposed', ((1, 1, 1),), dict(
                survey_kind='unknown', survey_target_voxels=sorted(visible),
                survey_full_route_distance_m=2., survey_goal_retained=False)

        planner.side_effect = choose
        _, _, survey = above_floor_survey(view_model=predict, max_goal_distance_m=10.)
        self.assertEqual(calls, [(1, 1, 1)])
        self.assertEqual(planner.call_args.kwargs['max_goal_distance_m'], 2.)
        self.assertEqual(survey['survey_goal_budget_m'], 10.)
        self.assertEqual(survey['survey_target_voxels'], [(1, 2, 0)])

    @patch('gazebo.above_floor.shared_survey')
    def test_only_below_floor_releases_retained_goal(self, planner):
        previous = dict(survey_target_voxels=[(1, 2, -1)])
        planner.side_effect = [
            ('route_proposed', (), dict(previous, survey_kind='unknown', survey_goal_retained=True)),
            ('no_frontier_within_budget', (), {})]
        self.assertEqual(above_floor_survey(view_model=None, previous=previous)[0],
                         'no_frontier_within_budget')
        self.assertEqual(planner.call_args.kwargs['previous']['survey_target_voxels'], [])
        self.assertEqual(previous['survey_target_voxels'], [(1, 2, -1)])
