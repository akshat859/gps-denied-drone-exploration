import math
import unittest
from unittest.mock import patch

from drone_inspection import gps_free_map, lidar_views, replay
from drone_inspection.registered_handoff import FREE_INTERIOR_MARGIN_M
from drone_inspection.voxel_coverage import ray_evidence
from gazebo import azimuth_corner as candidate, rear_seam
from gazebo.check_floor_junction import planner_inputs


class AzimuthCornerTests(unittest.TestCase):
    def test_level_ray_no_longer_clears_overhead_obstruction(self):
        # First of the three clearing rays at handoff 2 of the 4108 comparison.
        # Hold registered XY fixed to isolate the elevation error.
        start = (8.8358814179, 6.7693639451, 2.0521101381)
        q = dict(zip('wxyz', (-.9322804497471531, -.007563718214791586,
                              .0028620594563842014, -.36164625985694165)))
        bearing = math.radians(146.99999999999997)
        direction = math.cos(bearing), math.sin(bearing), 2.220446049250313e-16

        def crossed(project):
            dz = replay.rotate(project(direction, 128), q)[2]
            end = (.0023114269, 5.069216379, start[2] + 8.9957637787 * dz)
            return ray_evidence(start, end, True, FREE_INTERIOR_MARGIN_M, True)[0]

        self.assertIn((3, 10, 4), crossed(candidate.pixel_ray))
        self.assertNotIn((3, 10, 4), crossed(candidate.calibrated_ray))
        runs, files = planner_inputs(False, False, False, calibration='calibrated_corners')
        self.assertEqual(runs['azimuth-corner-audit/coverage-4108/flight'], 20)
        self.assertEqual(files[-1].name, 'azimuth_corner.py')

    def test_duplicate_columns_use_same_pixel_without_changing_elevation(self):
        for pitch in (0, 15, 30, 60, 75):
            x = -math.cos(math.radians(pitch))
            z = math.sin(math.radians(pitch)) or 2.22e-16
            expected = rear_seam.pixel_ray((x, 0., z), 128)
            for y in (-1.22e-16, 1.22e-16):
                self.assertEqual(candidate.pixel_ray((x, y, z), 128), expected)
        for ray, size in [((1., 1e-16, 0.), 256), ((.8, .6, 0.), 128)]:
            self.assertEqual(candidate.pixel_ray(ray, size), rear_seam.pixel_ray(ray, size))

    def setUp(self):
        self.start = (1.8, 1.75, 1.7)
        self.end = (.035, .050, 1.7)
        self.x = (0, -1, (-1, 0, 3))
        self.y = (1, -1, (0, -1, 3))
        self.counts = {self.x: 8, self.y: 8}

    def test_first_supported_tile_receives_hit(self):
        face = candidate.corner_face(self.start, self.end, self.counts)
        self.assertEqual(face, self.x)
        free, hit = ray_evidence(self.start, self.end, True, grid_faces=True,
                                 surface_patch=(face[0], face[2]))
        self.assertEqual(hit, self.x[2])
        self.assertNotIn(hit, free)
        self.assertTrue(all(min(c) >= 0 for c in free))

    def test_rejects_unsupported_or_already_crossed_plane(self):
        for counts in ({self.x: 8}, {self.x: 8, self.y: 7},
                       {self.x: 8, (1, -1, (0, -1, 2)): 8}):
            self.assertIsNone(candidate.corner_face(self.start, self.end, counts))
        self.assertIsNone(candidate.corner_face(self.start, (-.01, .05, 1.7), self.counts))

    def test_existing_matches_and_normals_take_precedence(self):
        with (patch.object(gps_free_map, 'nearby_supported_plane', return_value=None) as old,
              patch.object(replay, 'ogre2_pixel_ray'), patch.object(lidar_views, 'ogre2_pixel_ray')):
            candidate.install()
            self.assertIs(replay.ogre2_pixel_ray, candidate.calibrated_ray)
            self.assertIs(lidar_views.ogre2_pixel_ray, candidate.calibrated_ray)
            match = gps_free_map.nearby_supported_plane
            args = self.start, self.end, self.counts
            self.assertIsNone(match(*args))
            self.assertIsNone(match(*args, normal=1, neighboring_tiles=True))
            self.assertEqual(match(*args, neighboring_tiles=True), self.x)
            old.return_value = self.y
            self.assertEqual(match(*args, neighboring_tiles=True), self.y)
