import unittest

from gazebo.inspect_clock_gap import admission_timing, gazebo_steps, interval, prelanding_clock, px4_intervals


def receipt(host, sent, sim_us, seq):
    return dict(host_ns=host, suppressed=False,
                record=f'CLOCKSYNC,S,{sent},123,{sim_us},5000000,{seq},1,0,0')


def tick(sim, real):
    return dict(sim=dict(nsec=sim), real=dict(nsec=real))


class ClockGapTests(unittest.TestCase):
    def test_admission_age_precedes_warmup_and_uses_only_matched_anchor(self):
        rejection = dict(kind='clock_admission_rejected', name='route_entry',
                         checked_host_ns=110_000_000, native=dict(received_ns=9_000_000))
        warmup = dict(kind='clock_transport_qualification_changed', previous='OPEN',
                      current='WARMUP', checked_host_ns=150_000_000)
        land = dict(kind='command_api_completed', command=21, observed_host_ns=154_000_000)
        admissions = {}
        _, stop, end = prelanding_clock([rejection, warmup, land], admissions=admissions)
        self.assertEqual(stop, 150_000_000)
        self.assertIsNone(admission_timing(admissions, stop, end))
        timing = admission_timing(admissions, 110_000_000, end)
        self.assertEqual(timing['receipt_age_ms'], 101.)
        self.assertEqual(timing['to_land_completion_ms'], 44.)
        self.assertIsNone(admission_timing(admissions, 110_000_000, end + 300_000_000))

    def test_px4_streams_bracket_stop_independently(self):
        rows = ['PX4 startup', 'SUPERVISOR,V,1000000,4000,0,0',
                'SUPERVISOR,P,2000000,4000,4000,4000',
                'SUPERVISOR,V,142000000,68000,-1,-1',
                'SUPERVISOR,V,142100000,68000,0,0',
                'SUPERVISOR,P,151000000,8000,4000,4000']
        gaps = px4_intervals(rows, 100000000)
        self.assertEqual(gaps['voter'], dict(wall_ms=141, simulation_ms=64))
        self.assertEqual(gaps['packet'], dict(wall_ms=149, simulation_ms=4))
        self.assertIsNone(px4_intervals(rows[:-1], 100000000)['packet'])

    def test_use_first_landing_and_ignore_late_fault_or_unrelated_expiry(self):
        expiry = dict(kind='clock_transport_qualification_changed', previous='OPEN',
                      current='WARMUP', checked_host_ns=100)
        land = dict(kind='command_api_completed', command=21, observed_host_ns=200)
        self.assertEqual(prelanding_clock([expiry, land, dict(kind='stop_requested'), land]),
                         ('clock_transport_returned_to_warmup', 100, 200))
        self.assertIsNone(prelanding_clock([land, expiry, land]))
        self.assertIsNone(prelanding_clock([expiry, dict(land, observed_host_ns=300_000_000)]))

    def test_receipt_at_stop_is_current_and_time_units_are_distinct(self):
        rows = [receipt(10_000_000, 9_000_000, 4000, 1),
                receipt(150_000_000, 145_000_000, 12000, 2)]
        gap = interval(rows, 10_000_000)
        self.assertEqual(gap['receipt_age_ms'], 0)
        self.assertEqual(gap['receipt_gap_ms'], 140)
        self.assertEqual(gap['send_gap_ms'], 136)
        self.assertEqual(gap['end_sim_ns'] - gap['start_sim_ns'], 8_000_000)

    def test_incomplete_or_discontinuous_receipts_are_rejected(self):
        a = receipt(10, 9, 4000, 1)
        b = receipt(20, 19, 8000, 2)
        for rows in ([a], [b], [a, dict(b, suppressed=True)], [a, receipt(20, 19, 8000, 3)]):
            with self.assertRaises(ValueError):
                interval(rows, 15)

    def test_missing_tick_is_not_a_stall(self):
        a, b, c = tick(0, 0), tick(4_000_000, 122_000_000), tick(8_000_000, 130_000_000)
        for rows in ([a, c], [b, c], [a, b], [a, b, b, c]):
            self.assertIsNone(gazebo_steps(rows, 0, 8_000_000))
        self.assertEqual(gazebo_steps([a, b, c], 0, 8_000_000),
                         dict(ticks=2, max_tick_wall_ms=122, total_wall_ms=130))
