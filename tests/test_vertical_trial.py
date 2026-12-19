import math
import unittest

from drone_inspection.vertical_trial import AZIMUTHS, ELEVATIONS, first_return, scan_rays


class VerticalTrialTests(unittest.TestCase):
    def test_first_return_uses_obstacle_before_wall_and_checks_floor_and_ceiling(self):
        origin = (1.25, 1.25, 1.25)
        room = (4, 4, 3)
        obstacle = ((2, 1, 1), (3, 2, 2))
        self.assertEqual(first_return(origin, (1, 0, 0), room, (obstacle,)), 0.75)
        self.assertEqual(first_return(origin, (0, 0, -1), room, (obstacle,)), 1.25)
        self.assertEqual(first_return(origin, (0, 0, 1), room, (obstacle,)), 1.75)

    def test_vertical_channels_add_evidence_in_other_altitude_bins(self):
        room = (4, 4, 3)
        rays = list(scan_rays((1.25, 1.25, 1.25), {"w": 1}, room, ()))
        self.assertEqual(len(rays), len(AZIMUTHS) * len(ELEVATIONS))
        horizontal = set().union(*(free for elevation, (free, _) in rays if elevation == 0))
        multi = set().union(*(free for _, (free, _) in rays))
        self.assertEqual({z for _, _, z in horizontal}, {2})
        self.assertEqual({z for _, _, z in multi}, set(range(6)))

    def test_attitude_rotates_horizontal_scan_plane(self):
        attitude = {"y": math.sqrt(0.5), "w": math.sqrt(0.5)}
        rays = scan_rays((1.25, 1.25, 1.25), attitude, (4, 4, 3), ())
        horizontal = set().union(*(free for elevation, (free, _) in rays if elevation == 0))
        self.assertEqual({x for x, _, _ in horizontal}, {2})
        self.assertGreater(len({z for _, _, z in horizontal}), 1)
