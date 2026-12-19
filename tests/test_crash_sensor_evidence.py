import unittest

from gazebo.analyze_crash_sensor_evidence import audit_poses


class CrashSensorEvidenceTests(unittest.TestCase):
    def check(self, sends, rows, truth_at=lambda _: (0, 0, 0)):
        return audit_poses(sends, rows, loss_ns=50, exit_ns=90, truth_at=truth_at, origin=(0, 0, 0))

    def test_unlogged_native_pose_still_requires_error_bound(self):
        send = dict(send_host_ns=10)
        pose = dict(acquisition_us=10, classification='published_without_ulog_record', lineage_valid=True,
            published=dict(host_ns=20, position=(.01, 0, 0)))
        self.assertTrue(self.check([send], [pose])['qualified'])
        pose['published']['position'] = (.151, 0, 0)
        self.assertFalse(self.check([send], [pose])['qualified'])

    def test_pre_request_gap_is_rejected_but_post_request_gap_stays_visible(self):
        observed = dict(acquisition_us=10, classification='all_stages_recorded', lineage_valid=True,
            published=dict(host_ns=20, position=(0, 0, 0)))
        missing = dict(acquisition_us=15, classification='no_native_decode_record', lineage_valid=False, published=None)
        result = self.check([dict(send_host_ns=10), dict(send_host_ns=55)], [observed, missing])
        self.assertTrue(result['qualified'])
        self.assertEqual(result['poses_checked_against_trajectory'], 1)
        self.assertEqual(result['post_request_not_confirmed'][0]['acquisition_us'], 15)
        self.assertFalse(self.check([dict(send_host_ns=10), dict(send_host_ns=49)], [observed, missing])['qualified'])

    def test_missing_truth_and_publication_after_exit_fail(self):
        send = dict(send_host_ns=10)
        pose = dict(acquisition_us=10, classification='published_without_ulog_record', lineage_valid=True,
            published=dict(host_ns=20, position=(0, 0, 0)))
        self.assertFalse(self.check([send], [pose], truth_at=lambda _: None)['qualified'])
        pose['published']['host_ns'] = 91
        self.assertFalse(self.check([send], [pose])['qualified'])
