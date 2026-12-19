import unittest
from gazebo.imu_integrity_monitor import ImuIntegrityMonitor


class ImuIntegrityMonitorTests(unittest.TestCase):
    def test_valid_integrals_can_cover_more_than_one_raw_sample(self):
        m=ImuIntegrityMonitor()
        m.packet(1000000,4000,4000)
        m.packet(1008000,8000,8000)
        self.assertTrue(m.continue_allowed)

    def test_recorded_4ms_omission_latches_and_does_not_auto_recover(self):
        m=ImuIntegrityMonitor()
        m.packet(61916000,4000,4000)
        m.packet(61924000,4000,4000)
        m.packet(61928000,4000,4000)
        self.assertFalse(m.continue_allowed)
        self.assertEqual(m.faults["uncovered_or_overlapping_gyro_time"]["timestamp_interval_us"],8000)

    def test_voter_fault_latches_before_missing_next_input(self):
        m=ImuIntegrityMonitor()
        m.voter(62016000,-1,0,4,0)
        m.voter(62020000,0,0,0,0)
        self.assertFalse(m.continue_allowed)

    def test_oversized_and_nonmonotonic_packets_are_rejected(self):
        m=ImuIntegrityMonitor()
        m.packet(1000000,36000,36000)
        m.packet(1000000,4000,4000)
        self.assertIn("oversized_integral",m.faults)
        self.assertIn("nonmonotonic_sample",m.faults)

    def test_acceleration_need_not_have_gyro_sampling_period(self):
        m=ImuIntegrityMonitor()
        m.packet(1000000,4000,8000)
        m.packet(1004000,4000,8000)
        self.assertTrue(m.continue_allowed)

    def test_invalid_fields_fail_closed(self):
        for values in ((1000000,0,4000),(1000000,4000,-1),(1000000,4000.0,4000)):
            with self.subTest(values=values):
                m=ImuIntegrityMonitor()
                m.packet(*values)
                self.assertFalse(m.continue_allowed)


if __name__=="__main__":
    unittest.main()
