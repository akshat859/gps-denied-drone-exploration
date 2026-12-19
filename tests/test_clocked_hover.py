import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from gazebo.analyze_clocked_hover import command_join
from gazebo.capture_clocked_hover import FlightObserver, FlightTransport, reset_ready


class ClockedHoverTests(unittest.TestCase):
    def test_reset_stream_requires_matching_fresh_observations(self):
        view = dict(streams_ready=True, native=7, mavlink=7, received_ns=1000)
        self.assertTrue(reset_ready(view, 250_001_000))
        self.assertFalse(reset_ready(view, 250_001_001))
        self.assertFalse(reset_ready(view, 999))
        self.assertFalse(reset_ready(dict(view, mavlink=8), 1100))
        self.assertFalse(reset_ready(dict(view, streams_ready=False), 1100))

    def test_final_arm_requires_the_checked_clock_and_reset_stream(self):
        transport = FlightTransport.__new__(FlightTransport)
        transport.thread = threading.current_thread()
        transport.observer = SimpleNamespace(reset_view=dict(streams_ready=True, native=7, mavlink=7, received_ns=1000))
        transport._owner_admission = {'host_ns': 1100}
        arm = (1, 1, 400, 0, 1)
        with patch('gazebo.capture_clocked_hover.host_ns', return_value=1200), patch(
                'gazebo.capture_quiesced_lidar_drain.QuiescedDrainTransport.admit', return_value=True):
            self.assertTrue(transport.admit('command_long_send', arm))
            self.assertEqual(transport._owner_admission['arm']['checked_host_ns'], 1200)
            transport.observer.reset_view = dict(transport.observer.reset_view, mavlink=8)
            self.assertFalse(transport.admit('command_long_send', arm))
        with patch('gazebo.capture_quiesced_lidar_drain.QuiescedDrainTransport.admit', return_value=False):
            self.assertFalse(transport.admit('command_long_send', arm))

    def test_flight_observer_has_no_synthetic_positions(self):
        observer = FlightObserver('.', 'clean')
        self.assertFalse(observer.synthetic_pose_feed)
        self.assertFalse(observer.reset_stream_ready())
        self.assertEqual(observer.duration, 150)

    def test_arm_audit_rejects_mismatched_send_and_stale_reset_at_entry(self):
        event = dict(kind='command_api_completed', command=400, params=[1], started_host_ns=1300,
            completed_host_ns=1500)
        reset = dict(streams_ready=True, native=7, mavlink=7, received_ns=1000)
        proof = dict(checked_host_ns=1150, reset=reset)
        row = dict(name='command_long_send', host_ns=1200, send_completed_host_ns=1600,
            admission=dict(host_ns=1100, arm=proof))
        self.assertTrue(command_join([row], [event])[0])
        self.assertFalse(command_join([row], [dict(event, started_host_ns=1100)])[0])
        row['host_ns'] = 250_001_001
        row['send_completed_host_ns'] = 250_001_010
        event.update(started_host_ns=250_001_002, completed_host_ns=250_001_004)
        self.assertFalse(command_join([row], [event])[0])
