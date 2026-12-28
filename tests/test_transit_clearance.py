from itertools import product
import unittest
from unittest.mock import patch

from gazebo.inspect_transit_clearance import candidates


class TransitClearanceTests(unittest.TestCase):
    def setUp(self):
        self.path = [[.25 + .5 * i, .25, 1.25] for i in range(6)]
        self.cell = (6, 0, 3)
        self.snapshot = dict(survey_transit=True, survey_kind='unknown',
                             candidate_waypoints_m=self.path, path_m=self.path,
                             survey_goal_m=[4.25, .25, 1.25], survey_goal_budget_m=5.,
                             free=list(product(range(-2, 12), range(-2, 4), range(5))),
                             blocked=[], scan_history=dict(returns=[(self.cell, 2)]),
                             survey_target_voxels=[(3, 4, 1)])
        self.request = dict(visited_goals=[], remaining_route_sections=2)

    def replay(self):
        with patch('gazebo.inspect_transit_clearance.viewpoint_model') as model:
            model.return_value.visible.side_effect = lambda p, cells, *args: cells
            return list(candidates(self.snapshot, self.request))

    def test_endpoint_clearance_is_separate_from_onward_exposure(self):
        rows = self.replay()
        self.assertTrue(rows[0]['original'])
        self.assertEqual(rows[0]['prior_conflicts'], [self.cell])
        self.assertEqual(rows[1]['prior_conflicts'], [])
        self.assertEqual(rows[1]['onward_conflicts'], [self.cell])
        self.assertIsNone(rows[0]['avoiding_original_conflicts'])
        self.assertTrue(all(r['travel_m'] == 4 and r['sections'] == 2 for r in rows))

    def test_turn_early_without_adding_distance(self):
        self.snapshot['survey_goal_m'] = [2.75, 1.75, 1.25]
        self.snapshot['free'].extend(product(range(-2, 12), range(4, 7), range(5)))
        original, shorter, *_ = self.replay()
        alternative = shorter['avoiding_original_conflicts']
        self.assertEqual(alternative['travel_m'], original['travel_m'])
        self.assertEqual(alternative['sections'], original['sections'])
        self.assertNotIn(original['point'], alternative['onward'])

    def test_reject_missing_descent_and_over_budget_paths(self):
        self.snapshot['free'].remove((1, 0, 0))
        self.assertEqual(self.replay(), [])
        self.snapshot['free'].append((1, 0, 0))
        self.snapshot['survey_goal_budget_m'] = 3.
        self.assertEqual(self.replay(), [])
