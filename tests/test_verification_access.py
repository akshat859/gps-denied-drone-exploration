import unittest

from gazebo.inspect_verification_access import RayAudit, audit_views
from gazebo.score_verification_access import alternatives, conditional_targets


class VerificationAccessTests(unittest.TestCase):
    def audit(self, rays, cleared=()):
        def visible(point, cells, grid):
            return any(ray <= grid for ray in rays[point])

        return audit_views({10}, rays, {1, 2}, {3, 4}, set(cleared), visible)

    def test_rejected_ray_does_not_change_visibility(self):
        grid = RayAudit({1, 2})
        self.assertFalse({1, 3} <= grid)
        self.assertFalse({3, 4} <= grid)
        self.assertEqual(grid.single, {3})
        self.assertTrue({1, 2} <= grid)
        self.assertEqual(grid.witness, {1, 2})
        self.assertEqual(grid, {1, 2})

    def test_counts_distinct_viewpoints_and_requires_one_missing_cell(self):
        openings, deps = self.audit({'a': [{1, 3}, {2, 3}, {3, 4}], 'b': [{3}], 'c': [{5}]})
        self.assertEqual(dict(openings), {3: {10: 2}})
        self.assertFalse(deps)

    def test_existing_view_rules_out_opening(self):
        for rays in [{'a': [{3}], 'b': [{1}]}, {'a': [{3}, {2}]}]:
            openings, _ = self.audit(rays)
            self.assertFalse(openings)

    def test_dependency_must_survive_all_rays_and_all_endpoints(self):
        _, deps = self.audit({'a': [{1, 2}, {1}], 'b': [{1, 2}]}, {1, 2})
        self.assertEqual(dict(deps), {1: {10: 2}})
        _, deps = self.audit({'a': [{1}], 'b': [{2}]}, {1, 2})
        self.assertFalse(deps)

    def test_conditional_target_does_not_reuse_previous_ray(self):
        class View:
            def visible(self, point, targets, grid, *args):
                return {next(iter(targets))[0]} <= grid

        views = [dict(target=(i, 0, 0)) for i in (3, 4, 1)]
        self.assertEqual(conditional_targets(View(), (), RayAudit({1}), 3, views), [(3, 0, 0)])

    def test_only_consider_transit_with_budget_to_resume(self):
        opening = dict(views=[{}, {}])
        m = dict(survey_kind='unknown', survey_transit=True)
        self.assertEqual(alternatives(m, dict(remaining_route_sections=1), [opening]), [])
        self.assertEqual(alternatives(dict(m, survey_transit=False), {}, [opening]), [])
        self.assertEqual(alternatives(dict(m, survey_kind='conflicts'), {}, [opening]), [])
