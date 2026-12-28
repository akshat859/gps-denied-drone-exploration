from itertools import product
import unittest
from unittest.mock import patch

from gazebo.assess_transit_stops import choose, exposure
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
        self.assertEqual(choose(original, [shorter]), shorter)
        self.assertEqual(exposure(original['point'], set(self.snapshot['free']) - {self.cell}), [self.cell])
        self.assertEqual(exposure(shorter['point'], set(self.snapshot['free']) - {self.cell}), [])

    def test_preserve_trip_targets_cost_and_section_count(self):
        base = dict(prior_conflicts=[self.cell], trip_targets=[self.cell], sections=3, travel_m=6.)
        via = dict(trip_targets=[self.cell], sections=3, travel_m=6.)
        row = dict(visited=False, prior_conflicts=[], avoiding_original_conflicts=via)
        for changed in (dict(via, trip_targets=[(0, 0, 1)]), dict(via, sections=4),
                        dict(via, travel_m=6.5), None):
            self.assertIsNone(choose(base, [dict(row, avoiding_original_conflicts=changed)]))
        self.assertIsNone(choose(dict(base, prior_conflicts=[]), [row]))

    def test_skip_visited_and_exposed_stops_in_prefix_order(self):
        base = dict(prior_conflicts=[self.cell], trip_targets=[], sections=2, travel_m=4.)
        first = dict(visited=False, prior_conflicts=[], avoiding_original_conflicts=base)
        rows = [dict(first, visited=True), dict(first, prior_conflicts=[self.cell]),
                first, dict(first)]
        self.assertIs(choose(base, rows), first)

    def test_reject_missing_descent_and_over_budget_paths(self):
        self.snapshot['free'].remove((1, 0, 0))
        self.assertEqual(self.replay(), [])
        self.snapshot['free'].append((1, 0, 0))
        self.snapshot['survey_goal_budget_m'] = 3.
        self.assertEqual(self.replay(), [])
