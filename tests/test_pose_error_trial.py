import math
import unittest

from drone_inspection.pose_error_trial import drift_fraction, drifted_point
from drone_inspection.lidar_heading import PlaneTracker, grid_translation, match_planes, wall_heading
from drone_inspection.px4_pose_trial import aligned_poses, angle_difference, heading, px4_orientation, translated_estimates
from drone_inspection.replay import rotate


class PoseErrorTrialTests(unittest.TestCase):
    def test_plane_match_holds_on_equally_supported_half_meter_offsets(self):
        self.assertIsNone(match_planes([0, .5], [-.25], .5, .3))
        self.assertAlmostEqual(match_planes([0, .5, 2], [-.25, 1.75], .5, .3), .25)

    def test_plane_tracker_ignores_later_position_priors_and_holds_without_two_axes(self):
        tracker = PlaneTracker()
        self.assertEqual(tracker.update(0, ([0, 2], [0, 3]), (0, 0)), (0, 0))
        self.assertAlmostEqual(tracker.update(200_000_000, ([-.05, 1.95], [0, 3]), (99, 99))[0], .05)
        self.assertIsNone(tracker.update(500_000_000, ([-.10, 1.90], []), (99, 99)))

    def test_wall_heading_recovers_small_rotation_and_rejects_sparse_evidence(self):
        angle = math.radians(6)
        rows = [{"hit": "1", "bearing_deg": 3 * i, "elevation_deg": 0,
                 "endpoint_x_m": .1 * i * math.cos(angle),
                 "endpoint_y_m": .1 * i * math.sin(angle), "endpoint_z_m": 1.2} for i in range(45)]
        self.assertAlmostEqual(wall_heading(rows), -angle)
        self.assertIsNone(wall_heading(rows[:3]))
        self.assertAlmostEqual(wall_heading(rows[:18], prior=math.radians(-5)), -angle)
        self.assertIsNone(wall_heading(rows[:18], prior=0.0))

    def test_translation_uses_only_axes_supported_by_a_face(self):
        rows = [{"hit": "1", "bearing_deg": 3 * b, "elevation_deg": 15 * e,
                 "endpoint_x_m": .13 + .1 * b, "endpoint_y_m": 2.04, "endpoint_z_m": .22 + .17 * e}
                for b in range(15) for e in range(4)]
        x, y, z = grid_translation(rows)
        self.assertEqual((x, z), (0, 0))
        self.assertAlmostEqual(y, -.04)

    def test_handoff_translation_uses_only_recent_past_scans(self):
        pose = (1, 2, 3)
        stamps = (110_000_000, 140_000_000, 360_000_000)
        estimates = [(t, pose, (1, 0, 0, 0)) for t in stamps]
        shifts = {100_000_000: (.1, 0, 0)}
        self.assertEqual(list(translated_estimates(estimates, shifts)),
                         list(zip(stamps, (pose, (1.1, 2, 3), pose), strict=True)))

    def test_lidar_horizontal_ignores_recorded_xy_after_initialization(self):
        stamps = (140_000_000, 160_000_000, 360_000_000)
        estimates = [(t, (index, -index, 2), (1, 0, 0, 0)) for index, t in enumerate(stamps)]
        fixes = {100_000_000: (1, 2, .1)}
        self.assertEqual(list(translated_estimates(estimates, fixes, lidar_horizontal=True)),
                         [(t, (1, 2, 2.1)) for t in stamps[:2]])

    def test_px4_north_facing_attitude_projects_forward_and_up(self):
        attitude = dict(zip("wxyz", px4_orientation((1, 0, 0, 0)), strict=True))
        for direction, expected in (((1, 0, 0), (0, 1, 0)), ((0, 0, 1), (0, 0, 1))):
            for actual, value in zip(rotate(direction, attitude), expected, strict=True):
                self.assertAlmostEqual(actual, value)
        self.assertAlmostEqual(heading(px4_orientation((1, 0, 0, 0))), math.pi / 2)
        self.assertAlmostEqual(angle_difference(math.radians(-179), math.radians(179)), math.radians(2))

    def test_initial_translation_alignment_does_not_remove_later_drift(self):
        q = (1, 0, 0, 0)
        truth = [(t, (2, 3, 1.25), q) for t in (2_500_000_000, 20_000_000_000)]
        estimate = [(2_500_000_000, (0, 0, 1), q), (20_000_000_000, (.3, 0, .95), q)]
        aligned, _, offset, count = aligned_poses(estimate, truth, 20_000_000_000)
        self.assertEqual((offset, count), ((2, 3, .25), 1))
        self.assertEqual(aligned[-1][1], (2.3, 3, 1.2))

    def test_drift_starts_and_stops_at_recorded_checkpoints(self):
        self.assertEqual([drift_fraction(t, 10, 30) for t in (5, 10, 20, 30, 35)], [0, 0, .5, 1, 1])

    def test_heading_changes_beam_direction_and_preserves_range(self):
        pivot = (1, 2, 3)
        sensor, hit = (2, 2, 3), (3, 2, 3)
        drifted_sensor = drifted_point(sensor, pivot, .25, math.pi / 2)
        drifted_hit = drifted_point(hit, pivot, .25, math.pi / 2)
        for actual, expected in zip((*drifted_sensor, *drifted_hit), (1.25, 3, 3, 1.25, 4, 3), strict=True):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(math.dist(drifted_sensor, drifted_hit), math.dist(sensor, hit))

    def test_zero_drift_preserves_recorded_coordinates(self):
        point = (0.000000001, 2.002, 3.56)
        self.assertEqual(drifted_point(point, (10, 20, 30), 0, 0), point)
