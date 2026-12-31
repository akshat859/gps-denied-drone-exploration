import math
import unittest

from gazebo import level_ray, rear_seam
from gazebo.audit_pixel_rays import directions
from gazebo.check_floor_junction import planner_inputs


class LevelRayTests(unittest.TestCase):
    def test_recorded_horizontal_row_matches_view_prediction(self):
        scan = dict(count=121, verticalCount=11, angleMin=-math.pi, angleStep=math.pi/60,
                    verticalAngleMin=-1.3089969389957472, verticalAngleStep=0.26179938779914946)
        rays = list(directions(scan))
        self.assertEqual(len(rays), 117)
        for _, original, corrected in rays:
            self.assertGreater(original[2], 0)
            self.assertLess(corrected[2], 0)
            self.assertEqual(original[:2], corrected[:2])
            self.assertEqual(corrected, level_ray.pixel_ray((*corrected[:2], 0.), 128))

    def test_preserves_nonlevel_channels_and_rear_seam(self):
        for sign in (-1, 1):
            for pitch in (-60, -15, 15, 60):
                z = math.sin(math.radians(pitch))
                ray = (-math.cos(math.radians(pitch)), sign*1e-16, z)
                self.assertEqual(level_ray.pixel_ray(ray, 128), rear_seam.pixel_ray(ray, 128))
        ray = (1., 0., 2.22e-16)
        self.assertEqual(level_ray.pixel_ray(ray, 256), rear_seam.pixel_ray(ray, 256))

    def test_preflight_includes_all_recorded_series_two_handoffs(self):
        runs, sources = planner_inputs(False, False, False, calibration='level_ray')
        self.assertEqual(sum(n for k, n in runs.items() if k.startswith('reference-series-02/')), 206)
        self.assertEqual(sources[-1].name, 'level_ray.py')
        with self.assertRaises(ValueError):
            planner_inputs(False, False, False, calibration='level_ray', retained_shortcut=True)
