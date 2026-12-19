import math
import unittest
from gazebo.velocity_response_timing import fit_models,quaternion_at,quaternion_error_deg,interpolate,tilt_error_deg
from drone_inspection.px4_pose_trial import px4_orientation


class VelocityTimingTests(unittest.TestCase):
    def curve(self,t): return (math.sin(5*t),.4*math.cos(3*t))
    def samples(self,lag=0,gain=1):
        return [(i*.008,tuple(gain*v for v in self.curve(i*.008-lag))) for i in range(330)]

    def test_positive_lag_means_estimate_is_delayed(self):
        result=fit_models(self.samples(.08),self.curve)
        self.assertAlmostEqual(result["fitted_lag_s"],.08)
        self.assertLess(result["validation_lag_rmse"],1e-12)

    def test_negative_lag_is_detected_without_sign_reversal(self):
        self.assertAlmostEqual(fit_models(self.samples(-.06),self.curve)["fitted_lag_s"],-.06)

    def test_gain_alternative_distinguishes_amplitude_error(self):
        result=fit_models(self.samples(gain=.7),self.curve)
        self.assertAlmostEqual(result["fitted_gain"],.7)
        self.assertLess(result["validation_gain_only_rmse"],1e-12)

    def test_validation_samples_do_not_select_lag(self):
        original=self.samples(.08)
        changed=[(t,v if t<1.2 else tuple(7*x for x in v)) for t,v in original]
        self.assertEqual(fit_models(original,self.curve)["fitted_lag_s"],fit_models(changed,self.curve)["fitted_lag_s"])

    def test_quaternion_interpolation_handles_opposite_signs(self):
        q=quaternion_at(([0,2],[(1,0,0,0),(-1,0,0,0)]),1,2)
        self.assertAlmostEqual(quaternion_error_deg(q,(1,0,0,0)),0)

    def test_interpolation_rejects_extrapolation_and_missing_intervals(self):
        s=([0,10],[(0,0),(1,1)])
        self.assertIsNone(interpolate(s,-1,10))
        self.assertIsNone(interpolate(s,11,10))
        self.assertIsNone(interpolate(s,5,2))
        self.assertIsNone(quaternion_at(([0,10],[(1,0,0,0)]*2),5,2))

    def test_ned_frd_to_enu_flu_conversion_matches_level_north(self):
        q=px4_orientation((1,0,0,0))
        expected=(math.sqrt(.5),0,0,math.sqrt(.5))
        self.assertAlmostEqual(quaternion_error_deg(q,expected),0)
        self.assertAlmostEqual(tilt_error_deg(q,expected),0)


if __name__=="__main__": unittest.main()
