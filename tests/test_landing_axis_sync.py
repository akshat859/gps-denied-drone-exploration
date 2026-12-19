import unittest
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from gazebo.analyze_landing_axis_sync import activation_in_landing, audit
from gazebo.landing_axis_sync_candidate import AUTO_TASK, HEADER, SMOOTHER, add_landing_axis_sync, add_landing_brake_target


class LandingAxisSyncTests(unittest.TestCase):
    def test_smoother_defaults_to_three_axes_and_keeps_xy_together(self):
        header = add_landing_axis_sync(HEADER, 'class PositionSmoothing {\npublic:\n\tVelocitySmoothing _trajectory[3];\n};')
        cpp = add_landing_axis_sync(SMOOTHER, 'VelocitySmoothing::timeSynchronization(_trajectory, 3);')
        self.assertIn('_sync_vertical{true}', header)
        self.assertIn('_sync_vertical ? 3 : 2', cpp)

    def test_auto_task_limits_the_change_to_landing_in_the_owned_simulator(self):
        original = '#include "FlightTaskAuto.hpp"\n\tPositionSmoothing::PositionSmoothingSetpoints smoothed_setpoints;'
        result = add_landing_axis_sync(AUTO_TASK, original)
        self.assertIn('CONFIG_ARCH_BOARD_PX4_SITL', result)
        self.assertIn('inspection_owned_sim && _type == WaypointType::land', result)
        self.assertIn('setVerticalSynchronization(!inspection_land_xy_only)', result)

    def test_missing_duplicate_and_out_of_phase_activation_fail(self):
        timing = dict(native_land_command_us=1000, native_auto_land_us=2000)
        self.assertTrue(activation_in_landing([3000], timing))
        for markers in ([], [999], [3000, 4000], [102001]):
            self.assertFalse(activation_in_landing(markers, timing))

    def test_brake_target_applies_before_smoothing_only_in_owned_auto_land(self):
        original = ('#include "FlightTaskAuto.hpp"\n\t_checkEmergencyBraking();\n\tVector3f waypoints[];\n'
                    '\tPositionSmoothing::PositionSmoothingSetpoints smoothed_setpoints;')
        baseline = add_landing_axis_sync(AUTO_TASK, original)
        result = add_landing_brake_target(baseline)
        self.assertNotIn('LAND_BRAKE', baseline)
        self.assertIn('NAVIGATION_STATE_AUTO_LAND', result)
        self.assertEqual(result.count('std::getenv'), 1)
        self.assertLess(result.index('_position_setpoint.xy() = Vector2f(NAN, NAN)'), result.index('Vector3f waypoints[]'))
        self.assertIn('_velocity_setpoint.xy() = Vector2f(0.f, 0.f)', result)

    def test_brake_audit_requires_one_brake_marker_at_landing_transition(self):
        with TemporaryDirectory() as directory:
            run = Path(directory)
            score, clock, console = (run / name for name in ('score.json', 'clock.json', 'px4.log'))
            score.write_text(json.dumps(dict(case='clean', qualification_passed=True, failed_checks=[],
                lifecycle=dict(mode_timing=dict(native_land_command_us=1000, native_auto_land_us=2000)))))
            clock.write_text(json.dumps(dict(clocked_hover_qualified=True)))
            for brake, passed in (('', False), ('LAND_BRAKE,XY_ZERO,2008\n', True), ('LAND_BRAKE,XY_ZERO,2000\n', True),
                ('LAND_BRAKE,XY_ZERO,2009\n', False), ('LAND_BRAKE,XY_ZERO,2008\n' * 2, False)):
                console.write_text(brake + 'LAND_SYNC,XY_ONLY,2008\n')
                result = audit(run, score, clock, require_brake_target=True)
                self.assertEqual(result['landing_brake_qualified'], passed)
                self.assertTrue(result['landing_xy_sync_qualified'])
