import unittest
import threading
from unittest.mock import Mock, patch

from gazebo.clocked_timesync_exchange import OBSERVATION_WAIT_NS, OwnerClockTransport, select_reply
from gazebo.simulator_clock_sync import ClockGuard, EPOCH_NS


class OwnerClockExchangeTests(unittest.TestCase):
    def test_recorded_handoff_20_wake(self):
        owner = OwnerClockTransport.__new__(OwnerClockTransport)
        owner.wake = threading.Event()
        owner.raw = Mock()
        owner.observer = Mock()
        owner.sent = {'timesync_send': 0}
        owner.clock_guard = ClockGuard()
        request, received, observed = 784104000000, 2321789669623, 2321796973550
        owner.observation_ready(request)
        self.assertFalse(owner.wake.is_set())
        owner.pending_timesync = (request, received)
        owner.observation_ready(request-4_000_000)
        self.assertFalse(owner.wake.is_set())
        owner.clock_guard.clock(request, observed)
        owner.observation_ready(request)
        self.assertTrue(owner.wake.is_set())
        owner.raw.mav.timesync_send.assert_not_called()
        with patch('gazebo.clocked_timesync_exchange.host_ns', return_value=observed+100_000):
            owner.service_io()
            owner.service_io()
        owner.raw.mav.timesync_send.assert_called_once_with(request+EPOCH_NS, request)
        self.assertIsNone(owner.pending_timesync)
        self.assertEqual(select_reply(owner.clock_guard,request,received,2321802148958),
                         (None, 'observation_wait_expired'))

    def test_waits_for_real_clock_then_uses_observed_epoch(self):
        guard = ClockGuard()
        request = 32_000_000_000
        guard.clock(request - 4_000_000, 100)
        self.assertEqual(select_reply(guard, request, 100, 110), (None, 'awaiting_clock_observation'))
        guard.clock(request + 4_000_000, 120)
        self.assertEqual(select_reply(guard, request, 100, 130), (request + 4_000_000 + EPOCH_NS, 'eligible'))

    def test_wait_limit_lead_limit_and_latched_clock_reject(self):
        guard = ClockGuard()
        request = 32_000_000_000
        guard.clock(request, 100)
        self.assertEqual(select_reply(guard, request, 100, 100 + OBSERVATION_WAIT_NS + 1), (None, 'observation_wait_expired'))
        guard.clock(request + 12_000_000, 120)
        self.assertEqual(select_reply(guard, request, 100, 130), (None, 'observation_outside_guard'))
        guard.fault('clock_rewind', 140)
        self.assertEqual(select_reply(guard, request + 12_000_000, 100, 150), (None, 'observation_outside_guard'))
