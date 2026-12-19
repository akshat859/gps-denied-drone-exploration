import math
import unittest
from itertools import product

from drone_inspection.lidar_views import SampledLidarView
from drone_inspection.replay import rotate
from gazebo.verification_stability import StableVerificationView, TiltedLidarView


class VerificationStabilityTests(unittest.TestCase):
    def test_tilted_calibrated_ray_matches_quaternion_projection(self):
        # A 4-degree nose-down rotation, compared with the mapper's independent
        # quaternion rotation, checks the full calibrated vector rather than yaw.
        angle = math.radians(4)
        q = dict(w=math.cos(angle/2), x=0, y=math.sin(angle/2), z=0)
        expected = rotate(SampledLidarView(0, .08).direction(-1, 11), q)
        measured = TiltedLidarView(0, .08, pitch_rad=angle).direction(-1, 11)
        for a,b in zip(expected, measured):
            self.assertAlmostEqual(a, b, places=14)

    def test_zero_perturbations_preserve_nominal_and_blind_channel_filter(self):
        target = (13, 0, 2)
        free = set(product(range(10, 20), range(6), range(6))) - {target}
        position, yaw = (9.25, 1.75, 1.75), .7398563454621948
        allowed = set(product(range(-5, 6), range(120))) - {(-1, 115), (-1, 116)}
        for mask in (None, allowed):
            model = StableVerificationView(yaw, .08, position_m=0, attitude_deg=0, available_channels=mask)
            expected = SampledLidarView(yaw, .08, available_channels=mask).verification_visible(position, {target}, free, 5, .315)
            self.assertEqual(model.verification_visible(position, {target}, free, 5, .315), expected)

    def test_clear_view_survives_samples_but_empty_mask_cannot_restore_it(self):
        target = (8, 0, 1)
        free = set(product(range(-2, 12), range(-3, 4), range(-2, 5))) - {target}
        for mask, expected in ((None, {target}), (set(), set())):
            model = StableVerificationView(0, .08, position_m=.02, attitude_deg=.25, available_channels=mask)
            self.assertEqual(model.verification_visible((.13, .25, .75), {target}, free, 5, 0), expected)

    def test_invalid_sample_sizes_are_rejected(self):
        for position, attitude in ((-.1, 0), (math.nan, 0), (0, math.inf), (0, -1), (0, 6)):
            with self.assertRaises(ValueError):
                StableVerificationView(0, .08, position_m=position, attitude_deg=attitude)
