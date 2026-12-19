import csv
import unittest
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

from drone_inspection.frontier_3d import swept_cells, visible_frontiers
from drone_inspection.gps_denied_hover import Hover, registered_hover_settled, timed_sample
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, ReplayState, replay_map
from drone_inspection.registered_handoff import leg_envelope_confirmed, measured_top_targets, route_segments, write_return_trace


class RegisteredHandoffTests(unittest.TestCase):
    def test_verification_hold_collects_the_count_deficit_only_at_the_survey_goal(self):
        state = ReplayState(last_scan=300_000_000)
        target = (12, 3, 2)
        free = set(product(range(16), range(8), range(6))) - {target}
        state.history.free.update({cell: 3 for cell in free})
        state.history.free[target], state.history.returns[target] = 196, 29
        state.clear_scans[target] = 196
        state.diverse_free.add(target)
        position = (1.25, 1.25, 1.25)

        def replay(view):
            with patch("drone_inspection.gps_free_map.mapping_evidence", return_value=iter(())):
                _, decisions = replay_map(None, [(400_000_000, position, ())], [("hold", 400_000_000)], set(),
                                          state=state, reconfirm_conflicts=True, reobserve_conflicts=True,
                                          survey_view_model=view, survey_budget_m=10)
            return decisions[0][0]

        decision = replay(visible_frontiers)
        self.assertEqual(decision["survey_kind"], "conflicts")
        self.assertFalse(decision["survey_transit"])
        self.assertEqual(decision["survey_required_free_scans"], 94)
        self.assertAlmostEqual(decision["survey_hold_s"], 19.2)
        state.history.returns[target] = 100
        self.assertEqual(replay(visible_frontiers)["survey_hold_s"], 60)

        def distant_view(point, targets, traversable, range_m, height):
            return targets if point[0] >= 5.25 else set()

        transit = replay(distant_view)
        self.assertTrue(transit["survey_transit"])
        self.assertEqual(transit["survey_hold_s"], 4)

    def test_mapping_wait_refreshes_cached_telemetry_and_preserves_tracking_guards(self):
        for offboard, lidar_stale in ((True, False), (False, False), (True, True)):
            with self.subTest(offboard=offboard, lidar_stale=lidar_stale):
                flight = object.__new__(Hover)
                flight.position_time = 0
                flight.armed = lambda: True
                flight.offboard = lambda: offboard
                flight.lidar = object() if lidar_stale else None
                flight.feed = True
                flight.turn_scans = None
                flight.position_sim_ms, flight.pose_stamp = 1000, 0
                flight.yaw_setpoint = .2
                flight.pump = Mock(side_effect=lambda *a, **k: setattr(flight, "position_time", 5))
                flight.hold_for_odometry = Mock(return_value=False)
                worker = Mock()
                worker.poll.side_effect = [None, 0]
                with patch("drone_inspection.gps_denied_hover.monotonic", return_value=5), patch(
                    "drone_inspection.sitl_route.monotonic", return_value=5
                ), patch("drone_inspection.gps_denied_hover.sleep"):
                    self.assertFalse(flight.can_track())
                    flight.wait_for_registered_map(worker, (0, 0, -1.25), 4)
                    self.assertEqual(flight.can_track(), offboard and not lidar_stale)
                flight.pump.assert_called_with((0, 0, -1.25), yaw=.2)
                self.assertEqual(flight.hold_for_odometry.call_count, int(offboard and lidar_stale))
                self.assertEqual(worker.poll.call_count, 2 if offboard and not lidar_stale else 1)

    def test_reconfirmation_tracks_transient_free_classification_then_reblocks_on_hit(self):
        cell, origin = (3, 4, 2), (1.25, 1.25, 1.25)
        state = ReplayState()
        state.history.returns[cell] = 2
        state.history.free[cell] = 40
        stamps = [i * 200_000_000 for i in range(1, 33)]
        observations = [(stamp, {cell}, set()) for stamp in stamps[:-1]]
        observations.append((stamps[-1], set(), {cell}))
        poses = [(stamp, origin if i < 20 else (1.75, 1.25, 1.25), ())
                 for i, stamp in enumerate(stamps)]
        final = stamps[-1] + 100_000_000
        poses.append((final, origin, ()))
        with patch("drone_inspection.gps_free_map.mapping_evidence", return_value=iter(observations)):
            _, decisions = replay_map(None, poses, [("final", final)], set(stamps), state=state,
                                      propose_route=False, reconfirm_conflicts=True)
        _, free, blocked, ever_free = decisions[0]
        self.assertNotIn(cell, free)
        self.assertIn(cell, blocked)
        self.assertIn(cell, ever_free)

    def test_departure_waits_for_fresh_agreement_with_lidar(self):
        target = (0, 0, -1.25)
        px4 = (0, 0, -1.275)
        self.assertFalse(registered_hover_settled(px4, target, (0, 0, -1.223), 60_000_000))
        self.assertFalse(registered_hover_settled(px4, target, (0, 0, -1.25), 200_000_000))
        self.assertTrue(registered_hover_settled(px4, target, (0, 0, -1.25), 60_000_000))

    def test_trace_records_the_ray_assigned_to_the_selected_cell(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            beams = root / "beams.csv"
            beams.write_text("scan_time_ns,sensor_x_m,sensor_y_m,sensor_z_m,endpoint_x_m,endpoint_y_m,endpoint_z_m,hit\n"
                             "10,.25,.25,.95,.99,.25,.95,1\n"
                             "10,.25,.25,.95,.99,.75,.95,1\n", encoding="utf-8")
            trace = root / "trace.csv"
            write_return_trace(beams, trace, {(2, 0, 1)})
            with trace.open(encoding="utf-8", newline="") as stream:
                row, = csv.DictReader(stream)
            self.assertEqual((row["east_index"], row["north_index"], row["height_index"]), ("2", "0", "1"))
            self.assertEqual((row["scan_time_ns"], row["endpoint_x_m"]), ("10", ".99"))

    def test_timestamp_pair_uses_a_recent_matching_sample(self):
        samples = [(1_000_000_000, "old"), (1_040_000_000, "matched"), (1_100_000_000, "latest")]
        self.assertEqual(timed_sample(samples, 1_045_000_000), "matched")
        self.assertIsNone(timed_sample(samples, 1_140_000_000))

    def test_landing_space_is_required_below_an_otherwise_clear_leg(self):
        path = ((1.25, 1.25, 1.75), (2.25, 1.25, 1.75))
        free = set(product(range(8), range(8), range(8)))
        floor_cell = (3, 2, 0)
        self.assertNotIn(floor_cell, swept_cells(*path, ENVELOPE_RADIUS_M))
        self.assertTrue(leg_envelope_confirmed(path, free))
        self.assertFalse(leg_envelope_confirmed(path, free - {floor_cell}))

    def test_full_route_keeps_the_connector_corner_and_final_descent(self):
        start = (1.74, 4.73, 1.25)
        route = (start, (1.75, 4.75, 1.25), (2.25, 4.75, 1.25), (2.25, 4.25, 1.25),
                 (2.25, 3.75, 1.25), (2.25, 3.75, 0.75))
        self.assertEqual(route_segments(route), (*route[:3], *route[-2:]))
        free = set(product(range(8), range(12), range(6)))
        self.assertTrue(leg_envelope_confirmed(route_segments(route), free))
        self.assertFalse(leg_envelope_confirmed(route_segments(route), free - {(4, 7, 0)}))

    def test_full_route_can_reobserve_conflicts_after_unknown_frontiers_run_out(self):
        position, target = (1.25, 1.25, 1.25), (4, 3, 2)
        path = (position, (1.25, 1.75, 1.25))
        state = ReplayState(last_scan=300_000_000)
        state.history.free[target] = 3
        state.history.returns[target] = 2
        with patch("drone_inspection.gps_free_map.mapping_evidence", return_value=iter(())), patch(
            "drone_inspection.gps_free_map.plan",
            side_effect=[("no_frontier_within_budget", ()), ("route_proposed", path)],
        ) as planner:
            _, result = replay_map(None, [(400_000_000, position, ())], [("handoff", 400_000_000)], set(),
                                   state=state, require_clear_descent=True, fallback_reobserve_conflicts=True,
                                   surface_targets=measured_top_targets({(2, -1, (4, 3, 1)): 8,
                                                                         (2, -1, (4, 2, 1)): 7,
                                                                         (2, -1, (4, 4, -1)): 10}))
        summary, free, blocked, _ = result[0]
        self.assertTrue(summary["conflict_reobservation"])
        self.assertEqual(summary["candidate_waypoints_m"], path)
        self.assertIn(target, blocked)
        self.assertNotIn(target, free)
        self.assertEqual(planner.call_args_list[0].kwargs["reobserve"], ())
        self.assertEqual(planner.call_args_list[0].kwargs["surface_targets"], ())
        self.assertEqual(planner.call_args_list[1].kwargs["reobserve"], {target})
        self.assertEqual(planner.call_args_list[1].kwargs["surface_targets"], {target})
        self.assertTrue(planner.call_args_list[1].kwargs["require_clear_descent"])

    def test_incremental_handoff_keeps_prior_scan_conflicts_and_transient_history(self):
        cell = (2, 2, 2)
        state = ReplayState()
        prior = [(stamp, {cell}, set()) for stamp in (100_000_000, 200_000_000, 300_000_000)]
        position = (1.25, 1.25, 1.25)
        with patch("drone_inspection.gps_free_map.mapping_evidence", return_value=iter(prior)):
            _, first = replay_map(None, [(400_000_000, position, ())], [("first", 400_000_000)],
                                  {scan[0] for scan in prior}, state=state, propose_route=False)
        self.assertIn(cell, first[0][1])
        new = [(500_000_000, set(), {cell})]
        with patch("drone_inspection.gps_free_map.mapping_evidence", return_value=iter(new)):
            _, second = replay_map(None, [(600_000_000, position, ())], [("second", 600_000_000)],
                                   {500_000_000}, state=state, propose_route=False)
        summary, free, blocked, ever_free = second[0]
        self.assertEqual(summary["scans"], 4)
        self.assertNotIn(cell, free)
        self.assertIn(cell, blocked)
        self.assertIn(cell, ever_free)
