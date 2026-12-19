import unittest
from unittest.mock import patch

from gazebo.analyze_final_topic_drain import FINAL_TOPICS, audit_topics, parse_drain
from gazebo.capture_quiesced_lidar_drain import QuiescedDrainTransport


class FinalTopicDrainTests(unittest.TestCase):
    def setUp(self):
        self.logged = {topic: [200, 204, 208] for topic in FINAL_TOPICS}
        self.records = [parse_drain(f'ULOGDRAIN,{topic},10,11,1,2,2,1,204,208') for topic in FINAL_TOPICS]

    def check(self, topic='sensor_accel'):
        return audit_topics(self.records, self.logged, 5, 12)[topic]['queue_snapshot_complete']

    def test_counts_and_ulog_suffix_agree(self):
        self.assertTrue(all(self.check(topic) for topic in FINAL_TOPICS))

    def test_missing_queued_measurement_fails(self):
        row = self.records[1]
        row['copied'] = 1
        self.assertFalse(self.check())

    def test_wrong_file_suffix_and_late_snapshot_fail(self):
        self.logged['sensor_accel'][-1] += 1
        self.assertFalse(self.check())
        self.logged['sensor_accel'][-1] -= 1
        self.records[1]['snapshot_end_ns'] = 13
        self.assertFalse(self.check())

    def test_no_pending_generation_is_recorded_explicitly(self):
        self.records[0] = parse_drain('ULOGDRAIN,vehicle_visual_odometry,10,11,1,0,0,1,0,0')
        self.assertTrue(self.check('vehicle_visual_odometry'))
        self.records.pop()
        self.assertFalse(self.check('vehicle_imu'))

    def test_planned_barrier_inhibits_pose_and_setpoint(self):
        transport = QuiescedDrainTransport.__new__(QuiescedDrainTransport)
        transport.planned_inhibition_ns = 10
        with patch('gazebo.admitted_lidar_transport.AdmittedLidarTransport.admit', return_value=True):
            self.assertFalse(transport.admit('odometry_send', ()))
            self.assertFalse(transport.admit('set_position_target_local_ned_send', ()))
            self.assertTrue(transport.admit('heartbeat_send', ()))
            self.assertTrue(transport.admit('command_long_send', (1, 1, 21)))
