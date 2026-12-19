import unittest

from gazebo.analyze_logger_boundaries import TOPICS, diagnostic_timing, parse_logger_line, summarize_boundaries


class LoggerBoundaryEvidenceTests(unittest.TestCase):
    def setUp(self):
        lines = ['ULOGTRACE,start,1,100']
        lines.extend(f'ULOGTRACE,register,2,101,{topic},1' for topic in TOPICS)
        lines.append('ULOGTRACE,sampling_exit,3,120')
        lines.extend(f'ULOGTRACE,summary,4,120,{topic},1,2,0,104,112' for topic in TOPICS)
        lines.append('ULOGTRACE,writer_stopped,5,120')
        self.events = [parse_logger_line(line) for line in lines]
        self.logged = {topic: [104, 112] for topic in TOPICS}

    def test_native_queue_boundaries_match_file(self):
        result = summarize_boundaries(self.events, self.logged)
        self.assertTrue(result['complete_lifecycle'])
        self.assertTrue(result['all_queue_summaries_agree'])

    def test_missing_registration_or_writer_stop_fails(self):
        for index in (1, -1):
            with self.subTest(index=index):
                events = self.events.copy()
                events.pop(index)
                self.assertFalse(summarize_boundaries(events, self.logged)['all_queue_summaries_agree'])

    def test_rejected_write_and_missing_file_tail_fail(self):
        self.events[-2]['rejected'] = 1
        self.logged['sensor_gyro'].pop()
        result = summarize_boundaries(self.events, self.logged)['topics']
        self.assertFalse(result['sensor_gyro']['queue_and_file_agree'])
        self.assertFalse(result['sensor_combined']['queue_and_file_agree'])
        self.assertTrue(result['sensor_accel']['queue_and_file_agree'])

    def test_failed_registration_and_malformed_record(self):
        self.events[1] = parse_logger_line('ULOGTRACE,register,2,101,vehicle_visual_odometry,0')
        self.assertFalse(summarize_boundaries(self.events, self.logged)['all_queue_summaries_agree'])
        self.assertIsNone(parse_logger_line('PX4 Exiting...'))
        with self.assertRaises(ValueError):
            parse_logger_line('ULOGTRACE,register,2,101,vehicle_visual_odometry,2')

    def test_timing_distinguishes_late_read_from_worker_delay(self):
        imu = [dict(record='SUPERVISOR,P,100000000,100', received_host_ns=400000000,
                    processed_host_ns=401000000, suppressed=False),
               dict(record='SUPERVISOR,P,500000000,104', received_host_ns=501000000,
                    processed_host_ns=510000000, suppressed=False)]
        clock = [dict(record='CLOCKSYNC,S,100000000,0', host_ns=399000000, suppressed=False)]
        result = diagnostic_timing(imu, clock, 0, 600000000, 250000000)
        self.assertEqual(result['imu_emit_to_read']['delay_ms'], 300)
        self.assertEqual(result['imu_read_to_process']['delay_ms'], 9)
        self.assertEqual(result['imu_emit_to_process']['delay_ms'], 301)
        self.assertEqual(result['clock_emit_to_observer']['delay_ms'], 299)
        self.assertEqual(result['estimator_fault_edges']['read_ns']['first_after_ns'], 400000000)
