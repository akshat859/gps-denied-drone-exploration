import unittest

from gazebo.inspect_timesync_pause import longest_exchange, native_match, native_peak, owner_window, phase_times


class TimesyncPauseTests(unittest.TestCase):
    def setUp(self):
        self.exchange = dict(kind='owner_timesync_exchange', outcome='eligible',
                             request_host_ns=10, decision_host_ns=20, observed_host_ns=100,
                             native_origin_ns=1000000, remote_response_ns=5001000000)
        self.record = dict(record='CLOCKSYNC,S,95,1,37000,5001000,42,1,-5000000,36000',
                           host_ns=130, suppressed=False)
        self.open = dict(kind='measured_clock_gate_open')
        self.land = dict(kind='command_api_completed', command=21)

    def test_mission_excludes_warmup_timeouts_and_later_landings(self):
        long = dict(self.exchange, observed_host_ns=500)
        rows = [long, self.open, self.exchange, dict(long, outcome='observation_wait_expired'),
                dict(self.exchange, observed_host_ns=80), self.land, long, self.land]
        self.assertEqual(longest_exchange(rows), (self.exchange, 2))
        for invalid in (rows[:5], [self.open, self.land],
                        [self.open, dict(self.exchange, decision_host_ns=101), self.land]):
            with self.assertRaises(ValueError):
                longest_exchange(invalid)

    def test_timed_exchange_tracks_wall_and_cpu_separately(self):
        marks = dict(service_start=(15, 1), send_start=(22, 4), write_start=(30, 8),
                     write_end=(80, 9), send_end=(82, 10), record_start=(90, 14))
        row = dict(self.exchange, reply_timing_ns=marks)
        peaks = {}
        longest_exchange([self.open, row, self.land], peaks=peaks)
        self.assertEqual(peaks['write'], dict(wall_ms=50 / 1e6, cpu_ms=1 / 1e6, decision_host_ns=20))
        summary = native_peak([self.record], [row, dict(row, native_origin_ns=2000000)])
        self.assertEqual((summary['matched'], summary['missing']), (1, 1))
        self.assertEqual(summary['longest']['sequence'], 42)
        self.assertEqual(summary['unmatched'][0]['candidate_origin_ns'], [1000000])
        self.assertEqual(summary['unmatched'][0]['native_origin_ns'], 2000000)
        with self.assertRaisesRegex(ValueError, 'Repeated'):
            native_peak([self.record], [row, row])
        with self.assertRaisesRegex(ValueError, 'Partial'):
            longest_exchange([self.open, row, self.exchange, self.land])
        for bad in ({}, dict(marks, write_end=(81, 7)), dict(marks, record_start=(101, 20))):
            with self.assertRaises(ValueError):
                phase_times(dict(row, reply_timing_ns=bad))

    def test_high_rtt_is_evidence_even_when_it_does_not_refresh_the_gate(self):
        match = native_match([self.record], self.exchange)
        self.assertEqual(match['simulation_rtt_us'], 36000)
        self.assertEqual(match['decision_to_px4_ms'], 75 / 1e6)
        self.assertEqual(match['px4_to_event_ms'], 5 / 1e6)
        # The owner can record its event before PX4 responds.
        earlier = dict(self.exchange, observed_host_ns=90)
        self.assertEqual(native_match([self.record], earlier)['px4_to_event_ms'], -5 / 1e6)

    def test_require_both_stamps_and_unique_native_match(self):
        for key in ('native_origin_ns', 'remote_response_ns'):
            self.assertIsNone(native_match([self.record], dict(self.exchange, **{key: 0})))
        for rows in ([self.record, self.record], [dict(self.record, host_ns=90)]):
            with self.assertRaises(ValueError):
                native_match(rows, self.exchange)

    def test_counters_use_nearest_complete_brackets(self):
        def sample(t):
            return dict(role='owner', tid=7, before_ns=t, after_ns=t+1, cpu_ns=t, wait_ns=0)
        rows = [sample(t) for t in (1, 10, 20, 50, 100, 110)]
        self.assertEqual(owner_window(rows, 7, 20, 100),
                         dict(window_ms=91 / 1e6, cpu_ms=90 / 1e6, runnable_wait_ms=0))
        self.assertIsNone(owner_window(rows[2:], 7, 20, 100))
        self.assertIsNone(owner_window(rows[:4], 7, 20, 100))
        with self.assertRaises(ValueError):
            owner_window(rows, 8, 20, 100)
