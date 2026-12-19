import unittest

from gazebo.analyze_abrupt_lidar_loss import account_poses, check_estimator_window


class AbruptLidarLossTests(unittest.TestCase):
    def setUp(self):
        self.wire = dict(input_sample_us=5_001_000, send_host_ns=10, send_completed_host_ns=11,
                         position_ned_m=[0, 0, 0])
        self.rx = dict(remote_us=5_001_000, stage='R', host_ns=15, session=3, system=255, component=190,
                       position=[0, 0, 0])
        self.pub = dict(remote_us=5_001_000, stage='P', host_ns=16, session=3, published=1,
                        position=[0, 0, 0], sample_us=1000, publication_us=1200)

    def test_pre_loss_native_publication_and_missing_file_are_distinct(self):
        audit = account_poses([self.wire], [self.rx, self.pub], [], 20, 30)
        self.assertTrue(audit['all_pre_loss_native_qualified'])
        self.assertEqual(audit['ulog_omissions'][0]['classification'], 'published_without_ulog_record')

    def test_pre_loss_native_gap_fails_and_terminal_gap_remains_visible(self):
        audit = account_poses([self.wire], [], [], 20, 30)
        self.assertFalse(audit['all_pre_loss_native_qualified'])
        self.assertEqual(len(audit['incomplete_pre_loss_native']), 1)
        audit = account_poses([self.wire], [], [], 10, 30)
        self.assertFalse(audit['incomplete_pre_loss_native'])
        self.assertEqual(audit['terminal_sends'][0]['classification'], 'no_native_decode_record')

    def test_terminal_ownership_and_latch_crossing(self):
        audit = account_poses([self.wire], [dict(self.rx, system=3)], [], 10, 30)
        self.assertEqual(len(audit['inconsistent_terminal_native']), 1)
        audit = account_poses([self.wire], [], [], 6, 10)
        self.assertEqual(len(audit['after_latch_sends']), 1)
        self.assertEqual(audit['terminal_sends'], [])

    def test_estimator_window_retains_final_sample(self):
        source = [4000, 8000, 12000]
        reads = [(4000, 4000, 4000), (8000, 4000, 4000), (12000, 4000, 4000)]
        self.assertTrue(check_estimator_window(source, reads, 4000, 12000)['qualified'])
        self.assertEqual(check_estimator_window(source, reads[:-1], 4000, 12000)['missing_estimator_stamps'], [12000])
        self.assertFalse(check_estimator_window(source[:-1], reads[:-1], 4000, 12000)['qualified'])
        reads[-1] = (12000, 8000, 4000)
        self.assertEqual(check_estimator_window(source, reads, 4000, 12000)['invalid_integration_stamps'], [12000])
