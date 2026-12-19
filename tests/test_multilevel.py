import unittest
from itertools import pairwise
from pathlib import Path

from drone_inspection.multilevel import (
    FIXED_HEIGHTS, VARIABLE_HEIGHTS, free_voxels, read_room, route_legs, survey,
)


class MultilevelTests(unittest.TestCase):
    def test_partitioned_room_has_its_own_scoring_geometry(self):
        world = Path(__file__).resolve().parents[1] / "gazebo/worlds/partitioned_inspection.sdf"
        room, obstacles = read_room(world)
        free = free_voxels(room, obstacles)
        self.assertNotIn((12, 9, 4), free)  # Full-height divider.
        self.assertIn((12, 11, 4), free)  # Opening north of the divider.
        self.assertEqual(len(free), 1788)

    def test_three_heights_add_coverage_with_the_same_scan_budget(self):
        room, obstacles = read_room()
        free = free_voxels(room, obstacles)
        fixed_path, fixed = survey(FIXED_HEIGHTS, room, obstacles)
        variable_path, variable = survey(VARIABLE_HEIGHTS, room, obstacles)
        self.assertEqual([p[:2] for p in fixed_path], [p[:2] for p in variable_path])
        self.assertEqual({voxel[2] for voxel in fixed}, {1})
        self.assertEqual({voxel[2] for voxel in variable}, {1, 3, 4})
        self.assertLessEqual(variable.keys() | fixed.keys(), free)
        self.assertGreater(len(variable), len(fixed))

    def test_scripted_legs_stay_in_room_and_clear_obstacle_boxes(self):
        room, obstacles = read_room()
        for heights in (FIXED_HEIGHTS, VARIABLE_HEIGHTS):
            stops, _ = survey(heights, room, obstacles)
            path = route_legs(stops)
            self.assertTrue(all(0 < p < size for point in path for p, size in zip(point, room)))
            for start, end in pairwise(path):
                self.assertEqual(sum(a != b for a, b in zip(start, end)), 1)
                for low, high in obstacles:
                    self.assertTrue(any(max(a, b) < l or min(a, b) > h
                                        for a, b, l, h in zip(start, end, low, high)))
