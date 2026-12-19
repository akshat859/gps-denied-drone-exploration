import math
import unittest

from drone_inspection.lidar_gap_trial import (
    NS_PER_SECOND, add_steps, advance_attitude, lidar_velocity, predictions, withhold_moving_fixes,
)
from drone_inspection.px4_pose_trial import heading


class LidarGapTrialTests(unittest.TestCase):
    def test_acceleration_and_gyro_propagation(self):
        pos, velocity = add_steps((0, 0), (1, 0), (0, 2), .5)
        self.assertEqual((pos, velocity), ((.5, .25), (1, 1)))
        self.assertAlmostEqual(heading(advance_attitude((1, 0, 0, 0), (0, 0, math.pi), .5)), math.pi/2)

    def test_velocity_uses_only_recent_consecutive_fixes(self):
        fixes = [(i * 200_000_000, (.04*i, -.02*i)) for i in range(5)]
        fixes.append((2 * NS_PER_SECOND, (50, 50)))
        self.assertAlmostEqual(lidar_velocity(fixes, 4)[0], .2)
        self.assertEqual(lidar_velocity(fixes, 5), (0, 0))

    def test_predictions_ignore_the_fix_that_ends_the_gap(self):
        samples = [(i * 20_000_000, (0, 0, 0), (1, 0, -9.8)) for i in range(1, 50)]
        fixes = [(0, (0, 0)), (NS_PER_SECOND, (100, 100))]
        data = list(predictions(fixes, samples, (0, 0, 0), lambda _: (1, 0, 0, 0), 0, NS_PER_SECOND))
        _, _, t, (hold, velocity, imu) = data[-1]
        self.assertEqual(hold, velocity)
        self.assertAlmostEqual(imu[0], .5 * (t / NS_PER_SECOND)**2)

    def test_moving_dropout_keeps_boundary_fixes(self):
        fixes = [(i * 200_000_000, (0, 0)) for i in range(31)]
        remaining, before, after = withhold_moving_fixes(fixes, {"start_ns": 0, "end_ns": 6 * NS_PER_SECOND})
        self.assertEqual((before, after), (1_800_000_000, 4_200_000_000))
        self.assertEqual(len(fixes) - len(remaining), 11)
        self.assertFalse(any(before < t < after for t, _ in remaining))
