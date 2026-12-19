import unittest
from gazebo.analyze_supervised_lifecycle import declared_feed_silence


class FeedSilenceValidationTests(unittest.TestCase):
    def setUp(self):
        self.window=dict(start_host_ns=100,end_host_ns=550)
        self.phase=dict(injection_ns=1000)

    def test_either_declared_stream_can_expire_first(self):
        for reason in ("input_silence","voter_silence"):
            self.assertTrue(declared_feed_silence(dict(reason=reason,observed_host_ns=350),self.window,self.phase))

    def test_unrelated_fault_is_not_reclassified_as_expected_silence(self):
        for reason in ("native_sensor_invalid","estimator_reset","diagnostic_delivery_stale"):
            self.assertFalse(declared_feed_silence(dict(reason=reason,observed_host_ns=350),self.window,self.phase))

    def test_fault_outside_injection_or_without_hover_injection_fails(self):
        for time in (99,551):
            self.assertFalse(declared_feed_silence(dict(reason="voter_silence",observed_host_ns=time),self.window,self.phase))
        self.assertFalse(declared_feed_silence(dict(reason="voter_silence",observed_host_ns=350),self.window,{}))


if __name__=="__main__": unittest.main()
