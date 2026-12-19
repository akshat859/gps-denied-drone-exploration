import unittest
from gazebo.pose_receiver_instrumentation import (
    instrument_pose_receiver, remove_pose_trace, RECEIVED, PUBLISHED)
from gazebo.analyze_pose_receiver_trace import parse_pose_line, join_stages


class PoseReceiverTraceTests(unittest.TestCase):
    def test_removing_diagnostics_restores_original_receiver(self):
        original = ('#include "mavlink_receiver.h"\n'
            '\tmavlink_msg_odometry_decode(msg, &odom_in);\n'
            '\t\t_visual_odometry_pub.publish(odom);\n')
        traced = instrument_pose_receiver(original)
        self.assertEqual(remove_pose_trace(traced), original)
        self.assertLess(traced.index(RECEIVED), traced.index('_visual_odometry_pub.publish'))
        self.assertGreater(traced.index(PUBLISHED), traced.index('_visual_odometry_pub.publish'))
        self.assertEqual(traced.count('_visual_odometry_pub.publish(odom)'), 1)

    def test_repeated_or_missing_anchors_are_rejected(self):
        for original in ('', '#include "mavlink_receiver.h"\n'*2):
            with self.assertRaises(AssertionError): instrument_pose_receiver(original)

    def test_native_publication_can_be_proven_without_fabricating_ulog(self):
        wire=[dict(input_sample_us=6000000,send_host_ns=10,position_ned_m=[.1,.2,.3])]
        records=[parse_pose_line('POSETRACE,R,11,9,6000000,.1,.2,.3,1,255,190'),
                 parse_pose_line('POSETRACE,P,12,9,6000000,1000000,1040000,.1,.2,.3,1')]
        joined, extra=join_stages(wire,records,[])
        self.assertEqual(extra,[])
        self.assertEqual(joined[0]['classification'],'published_without_ulog_record')
        self.assertTrue(joined[0]['lineage_valid'])
        self.assertIsNone(joined[0]['ulog'])

    def test_missing_decode_or_failed_publication_cannot_pass(self):
        wire=[dict(input_sample_us=6000000,send_host_ns=10,position_ned_m=[.1,.2,.3])]
        joined,_=join_stages(wire,[],[])
        self.assertFalse(joined[0]['lineage_valid'])
        self.assertEqual(joined[0]['classification'],'no_native_decode_record')
        records=[parse_pose_line('POSETRACE,R,11,9,6000000,.1,.2,.3,1,255,190'),
                 parse_pose_line('POSETRACE,P,12,9,6000000,1000000,1040000,.1,.2,.3,0')]
        joined,_=join_stages(wire,records,[])
        self.assertFalse(joined[0]['lineage_valid'])
        self.assertEqual(joined[0]['classification'],'publication_failed')

    def test_malformed_or_ambiguous_trace_is_rejected(self):
        with self.assertRaises(ValueError): parse_pose_line('POSETRACE,R,1')
        wire=[dict(input_sample_us=6000000,send_host_ns=10,position_ned_m=[.1,.2,.3])]
        r=parse_pose_line('POSETRACE,R,11,9,6000000,.1,.2,.3,1,255,190')
        with self.assertRaises(ValueError): join_stages(wire,[r,r],[])


if __name__ == '__main__': unittest.main()
