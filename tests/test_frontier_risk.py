import unittest

from gazebo.inspect_frontier_risk import dependencies, shared_targets, local_stops, transit_view
from gazebo.score_frontier_risk import evaluate


class FrontierRiskTests(unittest.TestCase):
    def test_transit_swap_requires_equal_legs_and_preserved_views(self):
        old = (1, 0, 0)
        assigned = (7, 0, 0)
        m = dict(path_m=[(0, 0, 0), old], survey_full_route_distance_m=4.,
                 survey_target_voxels=[assigned])
        views = {old: {1}, 'drops': {2, 3}, 'assigned': {1, assigned},
                 'longer': {1, 2, 3}, 'shorter': {1, 2, 3}, 'valid': {1, 2}}
        routes = dict(drops=1., assigned=1., longer=1., shorter=.5, valid=1.)
        onward = dict(drops=3., assigned=3., longer=3.5, shorter=3.5, valid=3.)

        def choose():
            return transit_view(m, routes, onward, {1, 2, 3, assigned}, set(),
                                lambda p, cells, free: views[p] & cells)

        self.assertEqual(choose()['goal'], 'valid')
        self.assertEqual(choose()['cells'], [2])
        del onward['valid']
        self.assertIsNone(choose())

    def test_other_rays_and_endpoints_disprove_dependence(self):
        def visible(point, targets, free):
            return any(ray <= free for ray in point)

        rays = [[{1, 2, 3}, {1, 2, 4}], [{1, 3}]]
        self.assertEqual(dependencies(5, rays, {1, 2, 3, 4}, visible), [1])
        self.assertEqual(dependencies(5, rays + [[{4}]], {1, 2, 3, 4}, visible), [])
        self.assertEqual(dependencies(5, rays, set(), visible), [])

    def test_shared_requires_distinct_targets(self):
        rows = [dict(cell=1, weak=[2], disputed=[2])]
        self.assertEqual(shared_targets(rows), set())
        rows.append(dict(cell=3, weak=[], disputed=[2]))
        self.assertEqual(shared_targets(rows), {1, 3})

    def test_reserve_onward_section(self):
        m = dict(survey_kind='unknown', survey_transit=True)
        self.assertEqual(local_stops(m, dict(remaining_route_sections=1),
                                     [], {}, set(), set(), None), {})

    def test_loss_excludes_resolved_and_over_budget_cells(self):
        a, b, c = [(i, 0, 0) for i in range(3)]
        row = dict(checkpoint=5, dependencies=[dict(cell=a, required=[b], weak=[b], disputed=[])],
                   shared=[])
        current = dict(checkpoint=5, cells=[dict(cell=x, within_budget=1) for x in (a, b, c)])
        following = dict(checkpoint=6, cells=[dict(cell=a, reachable=0),
                                             dict(cell=b, reachable=2, within_budget=0)])
        groups, lost = evaluate(row, current, following)
        self.assertEqual(lost, {a})
        self.assertEqual(groups['weak'], dict(count=1, losses=1))
        self.assertEqual(groups['eligible'], dict(count=3, losses=1))
        following['checkpoint'] = 7
        with self.assertRaises(ValueError):
            evaluate(row, current, following)
