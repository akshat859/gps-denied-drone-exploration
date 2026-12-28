import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from gazebo.capture_timesync_motion import TimedTransport
from gazebo.capture_floor_junction import TIMING_SOURCE, base, verify_timing
from gazebo.simulator_clock_sync import ClockGuard, EPOCH_NS


class CoverageTimingTests(unittest.TestCase):
    def test_legacy_motion_only_allows_untimed_coverage(self):
        with TemporaryDirectory() as folder:
            capture = Path(folder)
            (capture / 'declared-protocol.json').write_text('{}')
            self.assertEqual(verify_timing(capture, False), {})
            with self.assertRaisesRegex(RuntimeError, 'modes differ'):
                verify_timing(capture, True)

    def test_timed_coverage_requires_matching_motion_source(self):
        with TemporaryDirectory() as folder:
            capture = Path(folder)
            (capture / 'declared-protocol.json').write_text('{"timesync_phase_timing":true}')
            pins = capture / 'source-hashes.json'
            pins.write_text(json.dumps({TIMING_SOURCE: 'stale'}))
            with self.assertRaisesRegex(RuntimeError, 'instrumentation differs'):
                verify_timing(capture, True)
            with self.assertRaisesRegex(RuntimeError, 'modes differ'):
                verify_timing(capture, False)
            pins.write_text(json.dumps({TIMING_SOURCE: base.sha(Path(TIMING_SOURCE))}))
            self.assertEqual(verify_timing(capture, True), {str(pins): base.sha(pins)})
            (capture / 'declared-protocol.json').write_text(
                '{"timesync_phase_timing":true,"clock_wake_timing":true}')
            with self.assertRaisesRegex(RuntimeError, 'different transport'):
                verify_timing(capture, True)


class TimedMotionTests(unittest.TestCase):
    def setUp(self):
        self.writer = Mock(return_value=5)
        raw = SimpleNamespace(write=self.writer)
        raw.mav = SimpleNamespace(file=raw, timesync_send=lambda a, b: raw.write((a, b)))
        self.owner = TimedTransport.__new__(TimedTransport)
        self.owner.install_timing(raw)
        self.owner.raw = raw
        self.owner.clock_guard = ClockGuard()
        self.owner.sent = {'timesync_send': 0}
        self.owner.observer = Mock()
        self.owner.pending_timesync = (4000000, 100000)

    def test_wait_then_send_once_and_leave_other_writes_alone(self):
        owner = self.owner
        with patch('gazebo.clocked_timesync_exchange.host_ns', return_value=200000):
            owner.service_io()
            self.writer.assert_not_called()
            owner.clock_guard.clock(4000000, 150000)
            owner.service_io()
            owner.service_io()
        self.writer.assert_called_once_with((EPOCH_NS + 4000000, 4000000))
        self.assertEqual(owner.sent['timesync_send'], 1)
        marks = owner.observer.event.call_args.kwargs['reply_timing_ns']
        self.assertEqual(len(marks), 6)
        before = marks.copy()
        self.assertEqual(owner.raw.write(b'other'), 5)
        self.assertEqual(marks, before)

    def test_send_failure_propagates_without_recording_success(self):
        self.writer.side_effect = OSError('test')
        self.owner.clock_guard.clock(4000000, 150000)
        with patch('gazebo.clocked_timesync_exchange.host_ns', return_value=200000):
            with self.assertRaises(OSError):
                self.owner.service_io()
        self.assertFalse(self.owner.in_reply)
        self.assertEqual(self.owner.sent['timesync_send'], 0)
        self.owner.observer.event.assert_not_called()
