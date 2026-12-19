import math
import unittest
from itertools import pairwise

from drone_inspection.stage1 import (
    MAX_RANGE_M, ROUTE, Coverage, cell_at, cells_along, endpoint, reference_floor, scan,
)


class Stage1Tests(unittest.TestCase):
    def test_cardinal_beams_at_nonzero_yaw(self):
        pose = ROUTE[0]
        beams = {beam.bearing_deg: beam for beam in scan(pose)}
        north = beams[0]
        self.assertTrue(north.hit)
        self.assertAlmostEqual(north.distance_m, 1.75)
        x, y = endpoint(pose, north)
        self.assertAlmostEqual(x, pose.x_m)
        self.assertAlmostEqual(y, 4.0)
        self.assertAlmostEqual(beams[90].distance_m, 1.25)
        self.assertFalse(beams[270].hit)
        self.assertEqual(beams[270].distance_m, MAX_RANGE_M)

    def test_occluded_floor_stays_unknown_until_seen_from_branch(self):
        hidden = (5.25, 5.25)
        self.assertLess(math.dist(ROUTE[0].position, hidden), MAX_RANGE_M)
        self.assertIn(cell_at(hidden), reference_floor())
        coverage = Coverage()
        coverage.record_scan(ROUTE[0], scan(ROUTE[0]))
        self.assertNotIn(cell_at(hidden), coverage.observations)
        coverage.record_scan(ROUTE[2], scan(ROUTE[2]))
        self.assertIn(cell_at(hidden), coverage.observations)

    def test_repeated_scan_counts_once_per_cell_per_scan(self):
        pose = ROUTE[0]
        beams = scan(pose)
        coverage = Coverage()
        observed = coverage.record_scan(pose, beams)
        self.assertEqual(coverage.observations, dict.fromkeys(observed, 1))
        coverage.record_scan(pose, beams)
        self.assertEqual(coverage.observations, dict.fromkeys(observed, 2))
        self.assertEqual(len(coverage.traveled), 0)

    def test_scripted_route_and_observations_stay_inside_reference_floor(self):
        floor = reference_floor()
        self.assertEqual(len(floor), 252)
        coverage = Coverage()
        for start, end in pairwise(ROUTE):
            coverage.record_motion(start.position, end.position)
        self.assertEqual(len(coverage.observations), 0)
        self.assertLessEqual(coverage.traveled, floor)
        for pose in ROUTE:
            coverage.record_scan(pose, scan(pose))
        self.assertLessEqual(coverage.observations.keys(), floor)
        self.assertGreater(len(coverage.observations), len(coverage.traveled))

    def test_grid_corner_touches_do_not_claim_adjacent_cells(self):
        expected = {(0, 0), (1, 1)}
        self.assertEqual(cells_along((0.25, 0.25), (0.75, 0.75)), expected)
        self.assertEqual(cells_along((0.75, 0.75), (0.25, 0.25)), expected)


if __name__ == "__main__":
    unittest.main()
