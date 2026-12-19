import unittest
from gazebo.capture_supervised_lifecycle import raw_logger_startup


class LoggerStartupTest(unittest.TestCase):
    def test_only_ekf_branch_changes(self):
        original = b'set LOGGER_ARGS "-p ekf2_timestamps"\nelse\nset LOGGER_ARGS "-p vehicle_attitude"'
        self.assertEqual(raw_logger_startup(original),original.replace(b'ekf2_timestamps',b'sensor_accel'))
        for invalid in (b'',original+original):
            with self.assertRaises(ValueError):
                raw_logger_startup(invalid)
