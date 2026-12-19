import math
import tempfile
import unittest
from pathlib import Path

from drone_inspection.clearance import AIRFRAME_RADIUS_M, obstacle_distance, write_clearance


class ClearanceTests(unittest.TestCase):
    def test_distance_to_box_uses_height_and_corners(self):
        box = ((1, 1, 1), (2, 2, 2))
        self.assertEqual(obstacle_distance((1.5, 1.5, 1.5), box), 0)
        self.assertEqual(obstacle_distance((1.5, 1.5, 2.5), box), 0.5)
        self.assertAlmostEqual(obstacle_distance((0, 0, 2.5), box), math.sqrt(2.25))

    def test_scores_airborne_samples_and_records_sampling_gap(self):
        poses = [(0, (1, 1, 0.2)), (500_000_000, (1, 1, 0.5)), (750_000_000, (1.5, 1, 1))]
        with tempfile.TemporaryDirectory() as directory:
            result = write_clearance(poses, (5, 5, 3), (((2, 0.5, 0), (3, 1.5, 1)),), Path(directory))
        self.assertEqual(result["airborne_samples"], 2)
        self.assertEqual(result["max_pose_gap_s"], 0.25)
        self.assertEqual(result["min_wall_clearance_m"], 1)
        self.assertEqual(result["min_obstacle_clearance_m"], 0.5)
        self.assertEqual(result["min_ceiling_clearance_m"], 2)
        self.assertAlmostEqual(result["min_airframe_obstacle_bound_m"], 0.5 - AIRFRAME_RADIUS_M)
        self.assertAlmostEqual(result["min_airframe_wall_bound_m"], 1 - AIRFRAME_RADIUS_M)
