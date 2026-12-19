import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from gazebo.admitted_lidar_transport import AdmissionWire, AdmittedLidarTransport, clock_snapshot_ready
from gazebo.analyze_lidar_admission import audit_rows


class LidarAdmissionEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.native = dict(confirmed=True, fault=None, session=15, sent_ns=900_000_000,
            received_ns=990_000_000, sequence=700)
        self.source = dict(sim_ns=4_000_000_000, advance_host_ns=996_000_000, peer_host_ns=997_000_000,
            first_fault=None, probe_phase=True)
        self.observer = SimpleNamespace(native_gate=SimpleNamespace(view=self.native), wire_mission=[], wire_poses=[])
        self.owner = AdmittedLidarTransport.__new__(AdmittedLidarTransport)
        self.owner.thread = threading.current_thread()
        self.owner.observer = self.observer
        self.owner._owner_admission = None
        self.owner.clock_guard = SimpleNamespace(view=self.source)
        self.owner.qualification = 'OPEN'

    def test_send_retains_the_view_checked_before_native_clock_update(self):
        name = 'set_position_target_local_ned_send'

        def write():
            self.observer.native_gate.view = dict(self.native, sequence=701, sent_ns=1_000_000_003)

        wire = AdmissionWire(SimpleNamespace(**{name: write}), self.owner)
        with patch('gazebo.admitted_lidar_transport.host_ns', side_effect=[999_999_999, 1_000_000_000, 1_000_000_004]):
            self.assertTrue(self.owner.admit(name, ()))
            getattr(wire, name)()
        self.assertEqual(self.observer.wire_mission[0]['native']['sequence'], 700)
        self.assertEqual(self.observer.native_gate.view['sequence'], 701)
        seen = {(900_000_000, 15, 990_000_000): 700}
        self.assertEqual(audit_rows([], self.observer.wire_mission, seen, 999_999_998, None), [])
        self.observer.wire_mission[0]['host_ns'] += 1
        result = audit_rows([], self.observer.wire_mission, seen, 999_999_998, None)
        self.assertEqual(result[0]['reasons'], ['clock_ready_at_entry'])

    def test_missing_proof_cannot_dispatch_and_fails_offline_audit(self):
        name = 'set_position_target_local_ned_send'
        wire = AdmissionWire(SimpleNamespace(**{name: lambda: self.fail('unverified dispatch')}), self.owner)
        with self.assertRaisesRegex(RuntimeError, 'requires its own admission'):
            getattr(wire, name)()
        result = audit_rows([], [{'name': name}], {}, 0, None)
        self.assertEqual(result[0]['reasons'], ['missing_admission'])

    def test_clock_and_source_freshness_fail_closed(self):
        self.assertTrue(clock_snapshot_ready(self.native, self.source, 1_000_000_000, mission=True))
        self.assertFalse(clock_snapshot_ready(self.native, self.source, 1_000_000_001, mission=True))
        future = dict(self.native, sent_ns=1_000_000_001)
        self.assertFalse(clock_snapshot_ready(future, self.source, 1_000_000_000, mission=True))
        self.assertFalse(clock_snapshot_ready(self.native, dict(self.source, probe_phase=False),
            1_000_000_000, mission=True))

    def test_pose_boundary_and_post_inhibition_rejection(self):
        admission = dict(name='odometry_send', host_ns=999_999_999, native=self.native, source=self.source)
        pose = dict(admission=admission, send_host_ns=1_000_000_000, send_completed_host_ns=1_000_000_002,
            input_sample_us=8_820_000, native_session=15, native_sequence=700, native_confirmed=True)
        seen = {(900_000_000, 15, 990_000_000): 699}
        self.assertEqual(audit_rows([pose], [], seen, 0, None), [])
        pose['input_sample_us'] -= 1
        result = audit_rows([pose], [], seen, 0, 999_999_999)
        self.assertEqual(result[0]['reasons'], ['before_inhibition', 'measurement_age'])
