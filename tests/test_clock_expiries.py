import unittest

from gazebo.inspect_clock_expiries import expiries, mission, replacement


def expiry(origin, wait=11):
    return dict(kind='owner_timesync_exchange', outcome='observation_wait_expired',
                native_origin_ns=origin, request_host_ns=100_000_000,
                decision_host_ns=(100 + wait) * 1_000_000)


def sample(origin, native, reader):
    return dict(simulation_ns=origin, native_received_host_ns=native * 1_000_000,
                host_ns=reader * 1_000_000, suppressed=False)


class ClockExpiryTests(unittest.TestCase):
    def test_exact_deadline_negative_offsets_and_streak_boundaries(self):
        rows = [expiry(1), expiry(2), dict(expiry(3), outcome='superseded'),
                expiry(4), expiry(5), expiry(6)]
        peers = [sample(1, 90, 110), sample(2, 111, 112), sample(4, 95, 111),
                 dict(sample(5, 99, 100), suppressed=True), sample(6, 110, 110)]
        result = expiries(rows, peers)
        self.assertEqual(result['expired'], 5)
        self.assertEqual(result['stages'], dict(both_in_time=2, reader_late=1, native_late=1, missing=1))
        self.assertEqual([r['origin_ns'] for r in result['longest_streak']], [4, 5, 6])
        self.assertEqual(result['longest_streak'][0]['native_ms'], -5)

    def test_invalid_or_ambiguous_timing_is_rejected(self):
        for rows, peers in [([expiry(1, 10)], []), ([expiry(1)], [sample(1, 102, 101)]),
                            ([expiry(1)], [sample(1, 100, 101)] * 2)]:
            with self.assertRaises(ValueError):
                expiries(rows, peers)

    def test_mission_excludes_startup_and_post_landing(self):
        land = dict(kind='command_api_completed', command=21)
        reject = dict(kind='clock_admission_rejected', checked_host_ns=120)
        rows = [expiry(1), dict(kind='measured_clock_gate_open'), expiry(2),
                reject, dict(reject, checked_host_ns=130), land, expiry(3)]
        self.assertEqual(mission(rows), ([expiry(2)], 120))
        with self.assertRaises(ValueError):
            mission(rows[:-2])

    def test_confirmation_sent_before_check_can_arrive_late(self):
        def record(sequence, sent, received, rtt):
            return dict(host_ns=received, suppressed=False,
                        record=f'CLOCKSYNC,S,{sent},1,20000,5020000,{sequence},1,-5000000,{rtt}')
        rows = [record(501, 80, 100, 0), record(501, 90, 101, 12000), record(502, 95, 102, 0)]
        self.assertEqual(replacement(rows, 100),
                         dict(sent_from_check_ms=-5e-6, received_from_check_ms=2e-6))
        self.assertIsNone(replacement(rows, 102))
