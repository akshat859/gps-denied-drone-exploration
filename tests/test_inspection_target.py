import unittest

from gazebo.audit_inspection_target import MINIMUM_CONFIRMED,evaluate_summary


def recorded_summary(**overrides):
    values=dict(reference=1788,final=1771,passed=True,accepted_trial=True,
        landed_and_disarmed=True,gps_fused=False,lidar_continuous=True,
        false_free=[],unsafe_proposals=[],min_clearance_m=.15,max_path_error_m=.15,
        completed_routes=24,requested_routes=24)
    values.update(overrides)
    return values


class InspectionTargetTests(unittest.TestCase):
    def test_integer_boundary_uses_fixed_denominator_and_current_map(self):
        self.assertEqual(MINIMUM_CONFIRMED,1771)
        self.assertTrue(evaluate_summary(recorded_summary())["coverage_target_met"])
        below=recorded_summary(final=1770,observed_reference=1788,ever_confirmed_reference=1788,best_checkpoint_confirmed=1788)
        self.assertFalse(evaluate_summary(below)["coverage_target_met"])

    def test_smaller_or_missing_reference_cannot_pass(self):
        for reference in (1771,None):
            with self.subTest(reference=reference):
                self.assertIsNone(evaluate_summary(recorded_summary(reference=reference))["coverage_target_met"])

    def test_rejected_flight_stays_rejected_above_target(self):
        value=evaluate_summary(recorded_summary(final=1788,passed=False,accepted_trial=False))
        self.assertTrue(value["coverage_target_met"])
        self.assertFalse(value["target_and_original_score_passed"])
        self.assertFalse(value["revised_target_summary_screen_passed"])

    def test_coverage_cannot_compensate_for_safety_or_estimator_failure(self):
        cases=(dict(min_clearance_m=.1499),dict(max_path_error_m=.1501),dict(gps_fused=True),
            dict(lidar_continuous=False),dict(landed_and_disarmed=False),dict(false_free=[[3,10,4]]),
            dict(unsafe_proposals=[{"route":1}]),dict(completed_routes=23))
        for override in cases:
            with self.subTest(override=override):
                self.assertFalse(evaluate_summary(recorded_summary(**override))["revised_target_summary_screen_passed"])

    def test_missing_required_safety_evidence_is_not_a_pass(self):
        value=recorded_summary()
        del value["unsafe_proposals"]
        report=evaluate_summary(value)
        self.assertFalse(report["revised_target_summary_screen_passed"])
        self.assertIn("unsafe_proposals",report["missing_required_summary_evidence"])

    def test_nonfinite_and_noninteger_counts_do_not_pass(self):
        for final in (float("nan"),1771.0,True,-1,1789):
            with self.subTest(final=final):
                self.assertIsNone(evaluate_summary(recorded_summary(final=final))["coverage_target_met"])
        self.assertFalse(evaluate_summary(recorded_summary(min_clearance_m=float("nan")))["revised_target_summary_screen_passed"])

    def test_saved_summary_screen_never_recertifies_a_flight(self):
        report=evaluate_summary(recorded_summary())
        self.assertTrue(report["revised_target_summary_screen_passed"])
        self.assertFalse(report["recertified_flight"])


if __name__=="__main__":
    unittest.main()
