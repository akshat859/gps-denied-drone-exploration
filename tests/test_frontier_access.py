import json
import unittest
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory

from gazebo.inspect_frontier_access import alternative, inspect, opportunities
from gazebo.score_frontier_access import lost_views, sections


class FrontierAccessTests(unittest.TestCase):
    def test_loss_requires_every_old_view_to_disappear(self):
        cell = (3, 2, 0)
        a, b = (1, 2, 1), (2, 2, 1)
        before = dict(checkpoint=1, limit_m=5., cells=[dict(cell=cell, within_budget=2)])
        after = dict(checkpoint=2, cells=[dict(cell=cell, reachable=0)])
        with (TemporaryDirectory() as name,
              patch('gazebo.score_frontier_access.distances', return_value=[1, 2]),
              patch('gazebo.score_frontier_access.viewpoint_model') as view):
            root = Path(name)
            (root/'handoff_request-01.json').write_text(json.dumps(dict(visited_goals=[])))
            (root/'handoff_map-01.json').write_text(json.dumps(
                dict(position_m=[0, 0, 0], free=[a, b], blocked=[])))
            (root/'handoff_map-02.json').write_text(json.dumps(dict(free=[])))
            view.return_value.visible.side_effect = (
                lambda p, cells, free, *args: a in free and (p == 1 or b in free))
            self.assertEqual(lost_views(root, before, after)[0]['single_cell_blockers'], [a])
            after['cells'][0]['reachable'] = 1
            self.assertEqual(lost_views(root, before, after), [])

    def test_section_budget_charges_each_stop_and_reserves_connectors(self):
        start = (.26, .25, 1.75)
        goal = (.75, .25, 1.75)
        self.assertEqual(sections(start, 2.51, 1), 1)
        self.assertIsNone(sections(goal, 2.51, 1))
        self.assertIsNone(sections(goal, .5, 0))
        self.assertEqual(sections(start, 13.51, 13), 6)
        self.assertEqual(sections(start, 3.51, 13) + sections(goal, 13., 11), 8)

    def test_budget_exclusion_and_absent_view_are_distinct(self):
        a, b, c, d = [(i, 0, 0) for i in range(4)]
        routes = {'old': 1., 'far': 2.5, 'edge': 2.}
        visible = {'old': {a}, 'far': {b, c}, 'edge': {c}}
        rows, choices = opportunities({a, b, c, d}, routes, {'old'}, 2.,
                                      lambda p, targets: visible[p] & targets)
        self.assertEqual([(r['reachable'], r['unvisited'], r['within_budget']) for r in rows],
                         [(1, 0, 0), (1, 1, 0), (2, 2, 1), (0, 0, 0)])
        self.assertEqual(rows[1]['nearest_m'], 2.5)
        self.assertEqual(rows[2]['best']['goal'], 'edge')
        self.assertEqual(len(choices), 1)

    def test_shorter_comparison_preserves_gain_floor_and_breaks_ties(self):
        views = [dict(goal=name, gain=gain, distance_m=distance)
                 for name, gain, distance in [('low', 2, .5), ('near', 3, 1.),
                                              ('tie', 4, 1.), ('far', 5, 4.)]]
        self.assertEqual(alternative(views, 'far', 4., 4)['goal'], 'tie')
        self.assertIsNone(alternative(views, 'far', 4., 6))
        self.assertIsNone(alternative(views, 'near', 1., 4))
        self.assertIsNone(alternative(views, 'far', 4., 1))

    def test_incomplete_input_is_rejected(self):
        with TemporaryDirectory() as name:
            root = Path(name)
            with self.assertRaises(ValueError):
                list(inspect(root))
            (root/'handoff_map-02.json').touch()
            with self.assertRaises(ValueError):
                list(inspect(root))
