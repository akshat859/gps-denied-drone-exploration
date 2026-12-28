import sys
import threading
import unittest
from unittest.mock import Mock, patch

from gazebo.capture_clock_wake_motion import WakeTransport, switching
from gazebo.inspect_clock_expiries import wake_summary
from gazebo.simulator_clock_sync import ClockGuard


class WakeTests(unittest.TestCase):
    def test_switch_interval_restored_after_failure(self):
        original = sys.getswitchinterval()
        with self.assertRaises(RuntimeError):
            with switching(True) as interval:
                self.assertEqual(interval, 1000)
                raise RuntimeError
        self.assertEqual(sys.getswitchinterval(), original)

    def test_notice_is_request_specific_and_does_not_extend_deadline(self):
        owner = WakeTransport.__new__(WakeTransport)
        owner.pending_timesync = (4_000_000, 100_000)
        owner.wake = threading.Event()
        owner.clock_guard = ClockGuard()
        owner.observer = Mock()
        owner.raw = Mock()
        with patch('gazebo.clocked_timesync_exchange.host_ns', return_value=110_000):
            owner.service_io()
        owner.observation_ready(3_000_000)
        self.assertFalse(owner.wake.is_set())
        owner.clock_guard.clock(4_000_000, 120_000)
        owner.observation_ready(4_000_000)
        owner.observation_ready(8_000_000)
        self.assertTrue(owner.wake.is_set())
        with patch('gazebo.clocked_timesync_exchange.host_ns', return_value=10_100_001):
            owner.service_io()
        owner.raw.mav.timesync_send.assert_not_called()
        result = owner.observer.event.call_args.kwargs
        self.assertEqual(result['notify_sim_ns'], 4_000_000)
        self.assertEqual(result['outcome'], 'observation_wait_expired')
        self.assertEqual(result['service_attempts'], 2)
        owner.record_exchange('superseded', (4_000_000, 200_000), 300_000)
        self.assertNotIn('notify_start_ns', owner.observer.event.call_args.kwargs)

    def test_overlapping_service_is_not_a_negative_wake_delay(self):
        peer = dict(host_ns=12, native_received_host_ns=11, simulation_ns=4, suppressed=False)
        event = dict(request_host_ns=10, native_origin_ns=4, notify_sim_ns=4,
                     notify_start_ns=14, first_service_ns=11, last_service_ns=13,
                     decision_host_ns=20, service_attempts=2)
        summary = wake_summary([event], [peer])
        self.assertEqual(summary['service_already_started'], 1)
        self.assertIsNone(summary['notice_to_last_service']['max_ms'])
        self.assertEqual(summary['read_to_notice']['max_ms'], 2e-6)
        summary = wake_summary([dict(event, last_service_ns=18)], [peer])
        self.assertEqual(summary['notice_to_last_service']['max_ms'], 4e-6)
        with self.assertRaises(ValueError):
            wake_summary([event], [])
