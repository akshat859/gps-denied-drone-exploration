import unittest
from gazebo.live_imu_supervisor import LiveImuSupervisor


def primed():
    m=LiveImuSupervisor("test",silence_ns=250_000_000)
    m.feed("SUPERVISOR,B,1000000000,1000000",1000000001)
    m.feed("SUPERVISOR,P,1000000002,1000000,4000,4000,0",1000000003)
    m.activate(1100000000,1100000)
    m.feed("SUPERVISOR,V,1100000000,1100000,0,0,0,0",1100000001)
    m.feed("SUPERVISOR,P,1100000002,1100000,4000,4000,0",1100000003)
    m.feed("SUPERVISOR,P,1100000004,1104000,4000,4000,0",1100000005)
    return m


class LiveSupervisorTests(unittest.TestCase):
    def test_healthy_stream_opens_without_conflating_clocks(self):
        self.assertEqual(primed().state,"OPEN")

    def test_native_fault_latches_and_stop_is_once(self):
        m=primed()
        m.feed("SUPERVISOR,V,1100000006,1108000,-1,0,4,0",1100000007)
        m.feed("SUPERVISOR,V,1100000008,1112000,0,0,0,0",1100000009)
        m.tick(1500000000)
        self.assertEqual(m.state,"LATCHED")
        self.assertEqual(len(m.actions),1)

    def test_wall_clock_watchdog_runs_without_simulation_progress(self):
        m=primed()
        m.tick(1350000006)
        self.assertIn("input_silence",m.faults)
        self.assertEqual(m.state,"LATCHED")

    def test_native_reset_does_not_clear_latch(self):
        m=primed()
        m.feed("SUPERVISOR,P,1100000006,1108000,4000,4000,1",1100000007)
        self.assertIn("estimator_reset",m.faults)

    def test_restart_and_time_rewind_require_new_session(self):
        m=primed()
        m.feed("SUPERVISOR,B,1100000006,1000",1100000007)
        self.assertIn("native_session_restart",m.faults)
        with self.assertRaises(RuntimeError): m.activate(1200000000,1200000)
        self.assertEqual(primed().state,"OPEN")

    def test_mavlink_reset_and_time_rewind_are_recorded(self):
        m=primed()
        m.odometry(1104000,0,1100000006)
        m.odometry(1100000,1,1100000007)
        self.assertIn("mavlink_estimator_reset",m.faults)
        self.assertIn("mavlink_time_rewind",m.faults)

    def test_transport_stale_data_cannot_refresh_stream(self):
        m=primed()
        last=m.last_packet_ns
        m.feed("SUPERVISOR,P,1100000006,1108000,4000,4000,0",1300000007)
        self.assertEqual(m.last_packet_ns,last)
        self.assertIn("diagnostic_delivery_stale",m.faults)

    def test_missing_handshake_and_malformed_message_fail_closed(self):
        m=LiveImuSupervisor("test")
        m.activate(1000,1000)
        self.assertEqual(m.state,"LATCHED")
        m=primed()
        m.feed("SUPERVISOR,P,bad",1100000010)
        self.assertIn("malformed_diagnostic",m.faults)

    def test_packet_omission_detected_even_without_invalid_voter_record(self):
        m=primed()
        m.feed("SUPERVISOR,P,1100000006,1112000,4000,4000,0",1100000007)
        self.assertIn("uncovered_or_overlapping_gyro_time",m.faults)


if __name__=="__main__": unittest.main()
