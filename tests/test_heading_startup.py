import math
import unittest

from gazebo.analyze_heading_startup import heading_continuity
from gazebo.heading_startup_candidate import add_heading_startup


class HeadingStartupTests(unittest.TestCase):
    def test_native_default_alignment_path_is_retained(self):
        original = '#include "ekf.h"\n\t\t\t\tif ((checkHaglYawResetReq() && ready) || update) { resetMagStates(sample, true); }'
        source = add_heading_startup(original)
        self.assertIn('CONFIG_ARCH_BOARD_PX4_SITL', source)
        self.assertIn('std::strcmp(world, "partitioned_inspection") == 0', source)
        self.assertIn('resetMagStates(_mag_lpf.getState(), false)', source)
        self.assertIn(original.splitlines()[1], source)

    def test_heading_proof_wraps_angles_and_detects_any_reset(self):
        timestamps = (10000, 50000, 100000, 150000, 200000, 250000)
        headings = (0, math.pi - .002, -math.pi + .002, -math.pi + .003, -math.pi + .004, 0)
        continuous, step = heading_continuity(timestamps, headings, (0, 1, 1, 1, 1, 2), 50000, 200000, 100000)
        self.assertTrue(continuous)
        self.assertAlmostEqual(step, .004)
        self.assertFalse(heading_continuity(timestamps, headings, (0, 1, 1, 2, 2, 2), 50000, 200000, 100000)[0])
