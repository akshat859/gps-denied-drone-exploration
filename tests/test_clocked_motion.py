import unittest

from gazebo.capture_clocked_hover import ClockedHover
from gazebo.capture_clocked_motion import ClockedMotionHover, PROTOCOL
from gazebo.capture_supervised_motion_slow import SLOW_PROTOCOL, SlowMotionHover
from gazebo.supervised_motion import MotionHover


class ClockedMotionTests(unittest.TestCase):
    def test_uses_original_map_gate_and_clocked_pump(self):
        order = ClockedMotionHover.__mro__
        self.assertLess(order.index(MotionHover), order.index(ClockedHover))
        self.assertIs(ClockedMotionHover.run_leg, MotionHover.run_leg)
        self.assertIs(ClockedMotionHover.pump, MotionHover.pump)
        self.assertEqual(ClockedMotionHover.ramp_ms, SlowMotionHover.ramp_ms)

    def test_clocking_does_not_change_the_moving_stop_requirements(self):
        for name in ('movement_offset_ned_m', 'movement_ramp_ms', 'peak_setpoint_speed_m_s',
                     'horizontal_stop_speed_m_s', 'horizontal_stop_dwell_sim_s',
                     'horizontal_stop_completion_limit_sim_s', 'maximum_post_command_horizontal_displacement_m',
                     'extra_clearance_minimum_m', 'path_and_pose_error_limit_m'):
            self.assertEqual(PROTOCOL[name], SLOW_PROTOCOL[name])
        self.assertTrue(PROTOCOL['healthy_pose_during_injected_silence'])
        self.assertTrue(PROTOCOL['mapped_envelope_required'])
