import unittest
from itertools import product

from gazebo.inspect_verification_budget import distances, restore, summarize


class VerificationBudgetTests(unittest.TestCase):
    def test_alternate_view_preserves_cell(self):
        a, b = (1, 2, 3), (4, 5, 6)
        lost = dict(visible=[a, b], fits=False, score=(.1, .2))
        other = dict(visible=[a], fits=True, score=(.3, .4))
        report = summarize([lost, other])
        self.assertEqual(report['cells_without_remaining_view'], [b])
        self.assertEqual(report['best_lost'], lost)
        self.assertEqual(report['outside_budget'], 1)
        self.assertIsNone(summarize([])['best_lost'])

    def test_connector_exclusions_and_descent(self):
        start = (.26, .25, 1.75)
        goal = (.75, .25, 1.75)
        free = set(product(range(-2, 4), range(-2, 3), range(6)))
        self.assertAlmostEqual(distances(start, free, set(), .51, set())[goal], .51)
        self.assertNotIn(goal, distances(start, free, set(), .50, set()))
        self.assertNotIn(goal, distances(start, free, set(), .51, {goal}))
        self.assertNotIn(goal, distances(start, free, {(2, 0, 0)}, .51, set()))

    def test_pending_hits_keep_recent_scan_requirement(self):
        c = (1, 2, 3)
        snapshot = dict(scan_history=dict(free=[[c, 40]], returns=[[c, 2]]),
                        reconfirmation=dict(clear_scans=[[c, 5]], firm_clear_scans=[[c, 35]],
                                            origins=[], firm_origins=[], diverse=[], firm_diverse=[]),
                        pending_wall_returns=[[c, [], 1]], pending_grazing_returns=[[c, [], 1]])
        state = restore(snapshot)
        self.assertEqual(state.pending_hits()[c], 2)
        self.assertEqual(state.required_free_scans(c), 25)
        snapshot.update(pending_wall_returns=[], pending_grazing_returns=[])
        self.assertEqual(restore(snapshot).required_free_scans(c), 0)
