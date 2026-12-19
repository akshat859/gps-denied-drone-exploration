import unittest
from gazebo.audit_landing_response import dwell


class LandingResponseAuditTests(unittest.TestCase):
    def test_dwell_requires_half_a_second_after_last_excursion(self):
        samples=[(i*100000,.02 if i!=4 else .04) for i in range(12)]
        self.assertEqual(dwell(samples,0),1.)

    def test_gap_restarts_evidence_window(self):
        samples=[(0,0),(100000,0),(200000,0),(500000,0),(600000,0),(700000,0),(800000,0),(900000,0),(1000000,0)]
        self.assertEqual(dwell(samples,0),1.)

    def test_nonfinite_signal_cannot_confirm_stopping(self):
        self.assertIsNone(dwell([(i*100000,float("nan")) for i in range(20)],0))

    def test_precommand_samples_do_not_supply_dwell(self):
        samples=[(i*100000,0) for i in range(10)]
        self.assertEqual(dwell(samples,400000),.5)


if __name__=="__main__": unittest.main()
