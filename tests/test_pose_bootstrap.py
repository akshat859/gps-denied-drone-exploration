import unittest

from gazebo.analyze_pose_bootstrap import check_generation, parse_advertisement
from gazebo.pose_topic_preannounce import PREANNOUNCE, RECEIVER_START, preannounce_pose_topic


class PoseBootstrapTests(unittest.TestCase):
    def setUp(self):
        self.advertisements = [parse_advertisement('POSEBOOT,A,10,5,1')]
        self.registrations = [dict(added=1, host_ns=30)]
        self.publications = [dict(published=1, host_ns=50, publication_us=41, sample_us=37)]
        self.logged = [(41, 37)]

    def audit(self):
        return check_generation(self.advertisements, self.registrations, self.publications, self.logged)

    def test_early_subscription_preserves_an_exact_real_measurement(self):
        result = self.audit()
        self.assertTrue(result['bootstrap_complete'])
        self.assertEqual(result['missing_timestamp_pairs'], [])

    def test_no_packet_process_contains_no_placeholder(self):
        self.publications.clear()
        self.logged.clear()
        self.assertTrue(self.audit()['bootstrap_complete'])
        self.logged.append((0, 0))
        self.assertFalse(self.audit()['bootstrap_complete'])

    def test_late_and_missing_registration_fail(self):
        self.registrations[0]['host_ns'] = 51
        self.assertFalse(self.audit()['ordered_startup'])
        self.registrations.clear()
        self.assertFalse(self.audit()['ordered_startup'])

    def test_failed_or_duplicate_advertisement_fails(self):
        self.advertisements[0]['success'] = 0
        self.assertFalse(self.audit()['ordered_startup'])
        self.advertisements[0]['success'] = 1
        self.advertisements.append(self.advertisements[0])
        self.assertFalse(self.audit()['ordered_startup'])

    def test_missing_mismatched_and_duplicate_rows_fail(self):
        for logged in ([], [(41, 38)], [(41, 37), (41, 37)]):
            with self.subTest(logged=logged):
                self.logged = logged
                self.assertFalse(self.audit()['bootstrap_complete'])

    def test_failed_native_publication_fails_even_with_empty_log(self):
        self.publications[0]['published'] = 0
        self.logged.clear()
        self.assertFalse(self.audit()['bootstrap_complete'])

    def test_preparation_is_sitl_only_before_receiver_start(self):
        source = '// INSPECTION_POSE_TRACE_HELPER_BEGIN\n' + RECEIVER_START + '\tpthread_create();\n}\n'
        candidate = preannounce_pose_topic(source)
        self.assertEqual(candidate.replace(PREANNOUNCE, ''), source)
        self.assertIn('CONFIG_ARCH_BOARD_PX4_SITL', PREANNOUNCE)
        self.assertIn('_mavlink.get_instance_id() == 0', PREANNOUNCE)
        self.assertIn('_visual_odometry_pub.advertise()', PREANNOUNCE)
        self.assertNotIn('_visual_odometry_pub.publish(', PREANNOUNCE)
