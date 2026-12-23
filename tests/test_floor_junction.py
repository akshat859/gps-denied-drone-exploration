import unittest

from drone_inspection.gps_free_map import RANGE_AWARE_MIN_SCANS
from gazebo.floor_junction import junction_axis, supported_wall


class FloorJunctionTests(unittest.TestCase):
    # Rounded registered endpoints from the two clearance stops.
    points = {
        (-3, -35): (6.2775, 5.0105, .1117),
        (-3, -34): (6.3316, 5.0105, .0888),
        (-3, -33): (6.3877, 5.0114, .0659),
        (-3, -32): (6.4638, 5.0130, .0146),
        (-3, -31): (6.5082, 5.0358, .0006),
        (-4, -32): (6.2035, 5.3588, -.0001),
    }
    key = (-3, -32)

    def test_axis_independent_of_heading_and_ring_direction(self):
        self.assertEqual(junction_axis(self.points, self.key), 1)
        reverse = {(e, -b): (y, x, z) for (e, b), (x, y, z) in self.points.items()}
        self.assertEqual(junction_axis(reverse, (-3, 32)), 0)

    def test_missing_neighbors_do_not_support_a_wall(self):
        for key in self.points.keys() - {self.key}:
            points = self.points.copy()
            del points[key]
            self.assertIsNone(junction_axis(points, self.key))

    def test_discontinuity_floor_and_corner_vetoes(self):
        for key, value in [((-3, -34), (6.3316, 5.04, .0888)),
                           ((-3, -33), (6.1, 5.01, .0659)),
                           ((-4, -32), (6.2, 5.35, .03)),
                           (self.key, (6.49, 5.01, .015))]:
            self.assertIsNone(junction_axis({**self.points, key: value}, self.key))

    def test_both_faces_need_same_side_history(self):
        wall = (1, -1, (12, 9, 0))
        floor = (2, -1, (12, 10, -1))
        counts = dict.fromkeys((wall, floor), RANGE_AWARE_MIN_SCANS)
        for start, point in [((5.8324, 5.8356, 1.0527), self.points[self.key]),
                             ((5.8403, 5.8359, 1.0515), (6.4676, 5.0118, .0162))]:
            self.assertEqual(supported_wall(start, point, counts, 1), wall)
            self.assertIsNone(supported_wall(start, point, counts, None))
            for face in counts:
                weak = {**counts, face: RANGE_AWARE_MIN_SCANS - 1}
                self.assertIsNone(supported_wall(start, point, weak, 1))
            self.assertIsNone(supported_wall((5.84, 4.1, 1.05), point, counts, 1))
