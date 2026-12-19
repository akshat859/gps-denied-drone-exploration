import math
import unittest
from itertools import pairwise

from drone_inspection.frontier import explore, neighbors, path_distance, wall_cells, wall_clearance
from drone_inspection.stage1 import CELL_SIZE_M, ROUTE, Coverage, cell_at, reference_floor, scan


class FrontierTests(unittest.TestCase):
    def test_routes_use_only_clear_space_known_before_departure(self):
        stops, _ = explore(6, 22)
        coverage = Coverage()
        occupied = set()
        scanned = set()
        for previous, current in pairwise(stops):
            coverage.record_scan(previous.pose, previous.beams)
            occupied.update(wall_cells(previous.pose, previous.beams))
            free = coverage.observations.keys() - occupied
            start = cell_at(previous.pose.position)
            scanned.add(start)
            cells = tuple(map(cell_at, current.path))
            self.assertEqual(cells[0], start)
            self.assertEqual(current.path[-1], current.pose.position)
            self.assertNotIn(cells[-1], scanned)
            self.assertTrue(all(b in neighbors(a) for a, b in pairwise(cells)))
            for cell in cells:
                self.assertIn(cell, free)
                self.assertLessEqual(set(neighbors(cell)), free)

    def test_respects_budgets_and_beats_scripted_coverage_in_reference_layout(self):
        scripted = Coverage()
        for pose in ROUTE:
            scripted.record_scan(pose, scan(pose))
        budget = path_distance(tuple(pose.position for pose in ROUTE))
        stops, coverage = explore(len(ROUTE), budget)
        distance = sum(path_distance(stop.path) for stop in stops)
        self.assertEqual(stops[-1].distance_m, distance)
        self.assertLessEqual(distance, budget)
        self.assertLessEqual(len(stops), len(ROUTE))
        self.assertGreater(len(coverage.observations), len(scripted.observations))
        self.assertLessEqual(coverage.observations.keys(), reference_floor())
        self.assertGreaterEqual(min(wall_clearance(stop.path) for stop in stops),
                                CELL_SIZE_M / math.sqrt(2) - 1e-9)

    def test_stops_at_initial_scan_with_no_motion_or_scan_budget_remaining(self):
        for scan_limit, distance_limit in ((1, 22), (6, 0)):
            with self.subTest(scan_limit=scan_limit, distance_limit=distance_limit):
                stops, coverage = explore(scan_limit, distance_limit)
                self.assertEqual(len(stops), 1)
                self.assertEqual(stops[0].distance_m, 0)
                self.assertEqual(coverage.traveled, {cell_at(ROUTE[0].position)})


if __name__ == "__main__":
    unittest.main()
