"""Frozen-map target ordering and in-motion visibility checks."""
from itertools import product
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from gazebo.assess_target_order import compare, passage
from gazebo.check_moving_views import evaluate


class TargetOrderTests(unittest.TestCase):
    def test_flown_comparison_excludes_stationary_views_and_keeps_unknowns(self):
        with TemporaryDirectory() as tmp:
            run = Path(tmp)
            end = [1., 0., 0.]
            leg = dict(outcome='completed', segments=[dict(target_enu_m=end)])
            handoffs = [leg, {}]
            records = {
                'hover_events': dict(registered_sortie=dict(handoffs=handoffs)),
                'handoff_request-01': dict(remaining_route_sections=3),
                'handoff_map-01': dict(path_m=[[0., 0., 0.], end], free=[[0, 0, 0]], blocked=[]),
                'handoff_map-02': dict(free=[], blocked=[]),
            }
            for name, record in records.items():
                (run/(name+'.json')).write_text(json.dumps(record))
            with patch('gazebo.check_moving_views.viewpoint_model') as model:
                model.return_value.visible.side_effect = lambda p, cells, *_: (
                    cells & ({(1, 0, 0)} if .2 < p[0] < .8 else {(0, 1, 0)}))
                row, = evaluate(run, {(1, 0, 0)})['rows']
                self.assertEqual(row['cell'], (1, 0, 0))
                self.assertEqual(row['outcome'], 'unknown')
                self.assertTrue(row['reference_free'])

    def test_sight_line_must_survive_offsets_and_scan_phases(self):
        path = [(0., 0., 0.), (1., 0., 0.)]
        hit = passage(path, lambda p: 0.2 < p[0] < .8)
        self.assertEqual(hit['cases'], 28)
        self.assertGreater(hit['minimum_count'], 0)
        fragile = passage(path, lambda p: p[2] == 0)
        self.assertGreater(min(fragile['nominal_counts']), 0)
        self.assertEqual(fragile['minimum_count'], 0)

    def test_separate_passes_do_not_accumulate(self):
        path = [(0., 0., 0.), (1., 0., 0.), (0., 0., 0.)]
        self.assertEqual(passage(path, lambda p: True), passage(path[:2], lambda p: True))

    def decide(self, visited=(), near=True, sections=2):
        free = set(product(range(20), range(3), range(3)))
        selected = {(-1, 1, 1)}

        def predict(p, cells, *_):
            if p == (8.25, .75, .75):
                return cells & {(20, 1, 1)}
            return cells & selected if near and 4 < p[0] < 5 else set()

        return compare((3.26, .75, .75), selected, sections, free, set(), set(visited), predict)

    def test_direct_route_preserves_passing_view_without_extra_stop(self):
        result = self.decide()
        self.assertEqual(result['first'], (5.75, .75, .75))
        self.assertEqual(result['second'], (8.25, .75, .75))
        self.assertAlmostEqual(result['first_m'], 2.51)
        self.assertEqual(result['onward_m'], result['onward_limit_m'])
        self.assertGreater(result['passage']['minimum_count'], 0)

    def test_decline_if_visited_unseen_or_over_budget(self):
        self.assertIsNone(self.decide(visited=[(8.25, .75, .75)]))
        self.assertIsNone(self.decide(near=False))
        self.assertIsNone(self.decide(sections=1))
