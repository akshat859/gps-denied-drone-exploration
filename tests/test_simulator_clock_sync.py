import unittest
from gazebo.simulator_clock_sync import ClockGuard,ClockUnavailable,EPOCH_NS


class SimulatorClockTests(unittest.TestCase):
    def ready(self):
        guard=ClockGuard()
        guard.clock(1_000_000,1)
        guard.clock(21_000_000_000,2)
        guard.peer(21_000_000_000,2)
        for _ in range(600): guard.replied(2)
        self.assertEqual(guard.state,"PROBING")
        return guard

    def test_reply_uses_observed_remote_clock_epoch(self):
        guard=self.ready()
        guard.clock(21_004_000_000,3)
        self.assertEqual(guard.reply_stamp(21_000_000_000,3),21_004_000_000+EPOCH_NS)

    def test_replies_alone_do_not_prove_native_convergence_or_skip_warmup(self):
        guard=ClockGuard(); guard.clock(1_000_000,1); guard.peer(1_000_000,1)
        for _ in range(600): guard.replied(2)
        self.assertEqual(guard.state,"PRIMING")
        with self.assertRaises(ClockUnavailable): guard.require_probe(2)

    def test_loss_latches_and_healthy_clock_does_not_reopen(self):
        guard=self.ready(); guard.check(250_000_003)
        self.assertEqual(guard.first_fault["reason"],"clock_silence")
        guard.clock(21_004_000_000,250_000_004); guard.peer(21_004_000_000,250_000_004)
        with self.assertRaises(ClockUnavailable): guard.require_probe(250_000_004)

    def test_clock_rewind_is_permanent(self):
        guard=self.ready(); guard.clock(20_000_000_000,3)
        self.assertEqual(guard.first_fault["reason"],"clock_rewind")

    def test_peer_restart_is_permanent(self):
        guard=self.ready(); guard.peer(1000,3)
        self.assertEqual(guard.first_fault["reason"],"peer_clock_rewind_or_restart")

    def test_future_and_old_measurements_cannot_be_retimed(self):
        for stamp,reason in ((26_001_000,"future_measurement"),(25_800_000,"stale_measurement")):
            guard=self.ready()
            with self.assertRaises(ClockUnavailable): guard.require_sample(stamp,3)
            self.assertEqual(guard.first_fault["reason"],reason)

    def test_valid_acquisition_timestamp_is_returned_unchanged(self):
        guard=self.ready()
        self.assertEqual(guard.require_sample(25_920_000,3),25_920_000)

    def test_duplicate_clock_does_not_refresh_age(self):
        guard=self.ready(); guard.clock(21_000_000_000,150_000_000)
        with self.assertRaises(ClockUnavailable): guard.reply_stamp(21_000_000_000,150_000_000)

    def test_stale_request_is_skipped_instead_of_faking_remote_time(self):
        guard=self.ready()
        with self.assertRaises(ClockUnavailable): guard.reply_stamp(20_980_000_000,3)


if __name__=="__main__": unittest.main()
