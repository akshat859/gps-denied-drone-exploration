"""Tests for an optional first waypoint on newly selected exploration routes."""
from itertools import product
import unittest
from unittest.mock import patch

from drone_inspection.registered_handoff import leg_envelope_confirmed
from gazebo.audit_nearby_exploration import audit, follow_up
from gazebo.check_floor_junction import planner_inputs
from gazebo.inspect_nearby_threshold import compare
from gazebo.nearby_exploration import forecast, nearby_survey


class NearbyTests(unittest.TestCase):
    def setUp(self):
        self.start = (.25, .25, 1.25)
        self.direct = (2.75, .25, 1.25)
        self.goal = (6.25, .25, 1.25)
        self.local = (.25, 1.25, 1.25)
        self.free = set(product(range(-2, 16), range(-2, 6), range(5)))
        self.far = {(16, i, 0) for i in range(4)}
        self.near = {(i, 6, 1) for i in range(5)}
        self.views = {self.goal: self.far, self.local: self.near}
        self.survey = dict(survey_kind='unknown', survey_transit=True,
                           survey_goal_retained=False, survey_goal_m=self.goal,
                           survey_target_voxels=sorted(self.far), survey_full_route_distance_m=6.)
        self.original = 'route_proposed', (self.start, self.direct), self.survey
        self.options = dict(view_range_m=5., sensor_height_m=.1, max_goal_distance_m=12.5,
                            excluded_goals=set(),
                            view_model=lambda p, cells, *args: self.views.get(p, set()) & cells)

    def decide(self):
        with patch('gazebo.nearby_exploration.above_floor_survey', return_value=self.original):
            return nearby_survey(self.start, self.free, set(), 3., .65, **self.options)

    def test_first_waypoint_keeps_goal_and_charges_full_travel(self):
        _, path, m = self.decide()
        self.assertTrue(leg_envelope_confirmed(path, self.free))
        self.assertEqual(path[-1], self.local)
        self.assertTrue(m['survey_transit'])
        self.assertEqual(m['survey_goal_m'], self.goal)
        self.assertEqual(m['survey_target_voxels'], sorted(self.far))
        self.assertEqual(m['survey_added_frontiers'], sorted(self.near))
        self.assertEqual(m['survey_full_route_distance_m'], 8.)
        self.assertEqual((m['survey_direct_sections'], m['survey_nearby_sections']), (3, 4))
        self.assertEqual(self.survey['survey_full_route_distance_m'], 6.)

    def test_offline_screen_isolation_preserves_cost_and_live_decision(self):
        snapshot = dict(self.survey, free=self.free, blocked=[], position_m=self.start,
                        path_m=self.original[1], survey_goal_budget_m=12.5)
        request = dict(remaining_route_sections=5, visited_goals=[])
        with patch('gazebo.inspect_nearby_threshold.viewpoint_model') as model:
            model.return_value.visible.side_effect = self.options['view_model']
            self.assertFalse(compare(snapshot, request)[0]['screened'])
            self.views[self.local] = set(sorted(self.near)[:2])
            self.far.add((16, 4, 0))
            self.assertIs(self.decide(), self.original)
            result = compare(snapshot, request)[0]
            self.assertTrue(result['screened'])
            self.assertEqual(result['gain'], [5, 7])
            self.views[self.local] = {(0, 6, 1)}
            self.assertIsNone(compare(snapshot, request))

    def test_follow_up_distinguishes_recovered_cells_from_continuous_confirmation(self):
        a, b, c = sorted(self.near)[:3]
        maps = [dict(time_ns=i, free=cells, path_m=[self.local])
                for i, cells in enumerate([[], [a, b, c], [a], [a, b]])]
        leg = dict(handoff_ns=0, outcome='completed', segments=[dict(target_enu_m=self.local)])
        result = follow_up(maps, leg, dict(added=[a, b], lost=[c]))
        self.assertEqual(result['added'], dict(next_free=[a, b], last_free=[a, b], continuously_free=[a]))
        self.assertEqual(result['lost'], dict(next_free=[c], last_free=[], continuously_free=[]))

    def test_follow_up_rejects_unflown_or_unmatched_proposals(self):
        current = dict(time_ns=10, free=[], path_m=[self.local])
        later = dict(time_ns=11, free=[])
        leg = dict(handoff_ns=10, outcome='completed', segments=[dict(target_enu_m=self.local)])
        for bad in (dict(leg, outcome='aborted'), dict(leg, handoff_ns=9),
                    dict(leg, segments=[dict(target_enu_m=self.direct)])):
            with self.assertRaises(ValueError):
                follow_up([current, later], bad, {})
        for maps in ([current], [current, current], [dict(current, free=self.near), later]):
            with self.assertRaises(ValueError):
                follow_up(maps, leg, dict(added=self.near))

    def test_onward_budget_is_reserved_independently(self):
        self.options['max_goal_distance_m'] = 7.5
        self.assertIs(self.decide(), self.original)

    def test_audit_checks_forecast_and_complete_route(self):
        _, path, m = self.decide()
        m.update(position_m=self.start, path_m=path, free=sorted(self.free),
                 blocked=[], survey_goal_budget_m=12.5)
        request = dict(remaining_route_sections=5, visited_goals=[])
        with (patch('gazebo.audit_nearby_exploration.viewpoint_model') as model,
              patch('gazebo.audit_nearby_exploration.clearance_bound', return_value=.25)):
            model.return_value.visible.side_effect = self.options['view_model']
            result = audit(m, request, (), (), self.near)
            self.assertEqual(result['added_reference'], sorted(self.near))
            self.assertEqual(result['via_sections'], 4)
            with self.assertRaises(ValueError):
                audit(dict(m, survey_nearby_gain=99), request, (), (), self.near)
            with self.assertRaises(ValueError):
                audit(dict(m, survey_full_route_distance_m=6.), request, (), (), self.near)

    def test_excluded_or_blocked_descent(self):
        self.options['excluded_goals'] = {self.local}
        self.assertIs(self.decide(), self.original)
        self.options['excluded_goals'] = set()
        self.free.remove((0, 3, 0))
        self.assertIs(self.decide(), self.original)

    def test_no_changes_to_retained_or_verification_goals(self):
        for key, value in [('survey_goal_retained', True), ('survey_kind', 'conflicts'),
                           ('survey_transit', False), ('survey_resume', {'survey_kind': 'unknown'})]:
            with self.subTest(key=key), patch.dict(self.survey, {key: value}):
                self.assertIs(self.decide(), self.original)

    def test_no_credit_for_overlapping_or_below_floor_targets(self):
        self.views[self.local] = self.far | {(0, 0, -1)}
        self.assertIs(self.decide(), self.original)

    def test_more_cells_but_lower_gain_rate_is_rejected(self):
        self.views[self.local] = self.far | {(0, 6, 1)}
        self.assertIs(self.decide(), self.original)

    def test_forecast_counts_partial_section_and_unique_cells(self):
        onward = tuple((i * .5, 0., 0.) for i in range(7))
        cells, distance, n, rate = forecast(((-1., 0., 0.), onward[0]), onward, 5,
                                            lambda p: {p[0], 99})
        self.assertEqual(cells, {0., 2.5, 3., 99})
        self.assertEqual((distance, n), (4., 3))
        self.assertAlmostEqual(rate, 4 / (6 * 4 + 4 * 3))

    def test_mode_separation_and_recording_counts(self):
        self.assertEqual([sum(planner_inputs(*mode)[0].values()) for mode in
                          [(False, False, False), (True, False, False),
                           (False, True, False), (False, False, True)]], [0, 49, 192, 242])
        with self.assertRaises(ValueError):
            planner_inputs(False, True, True)
