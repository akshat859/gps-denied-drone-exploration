import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from gazebo.capture_supervised_lifecycle import raw_logger_startup, wait_for_simulated_imu


class LoggerStartupTest(unittest.TestCase):
    @unittest.skipUnless(os.name == 'posix', 'SITL uses a POSIX startup script')
    def test_ready_requires_positive_imu_time_and_both_intervals(self):
        # Shorten only the retry loop in this isolated shell test.
        script = wait_for_simulated_imu(b'\n. px4-rc.mavlink\n')
        script = script.replace(b'-ge 150', b'-ge 1').replace(b'. px4-rc.mavlink', b'echo started')
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / 'px4.log'
            for record, ok in [('V,1,4,4000,4000,0', False), ('P,1,0,4000,4000,0', False),
                               ('P,1,4,4000,8000,0', False), ('P,1,4,4000,4000,0', True)]:
                log.write_text('SUPERVISOR,' + record + '\n')
                run = subprocess.run(['sh'], input=script, capture_output=True,
                                     env=dict(os.environ, INSPECTION_STARTUP_LOG=str(log)))
                self.assertEqual(run.returncode == 0, ok)
                self.assertEqual(b'started' in run.stdout, ok)

    def test_wait_precedes_mavlink_and_requires_unique_marker(self):
        script = b"setup\n. px4-rc.mavlink\nfinish"
        result = wait_for_simulated_imu(script)
        self.assertLess(result.index(b'SUPERVISOR,P,'), result.index(b'. px4-rc.mavlink'))
        self.assertIn(b'exit 1', result)
        self.assertTrue(result.endswith(b'. px4-rc.mavlink\nfinish'))
        for invalid in (b'', script + script):
            with self.assertRaises(ValueError):
                wait_for_simulated_imu(invalid)

    def test_only_ekf_branch_changes(self):
        original = b'set LOGGER_ARGS "-p ekf2_timestamps"\nelse\nset LOGGER_ARGS "-p vehicle_attitude"'
        self.assertEqual(raw_logger_startup(original),original.replace(b'ekf2_timestamps',b'sensor_accel'))
        for invalid in (b'',original+original):
            with self.assertRaises(ValueError):
                raw_logger_startup(invalid)
