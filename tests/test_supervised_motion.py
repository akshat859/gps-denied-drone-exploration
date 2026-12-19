import unittest
from types import SimpleNamespace
from unittest.mock import patch

from drone_inspection.frontier_3d import swept_cells,landing_cells
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M
from gazebo.supervised_motion import proposal,MotionHover,OFFSET_NED,validate_profile
from gazebo.motion_stop_metrics import stopping
from gazebo.capture_supervised_lifecycle import validated_response_parameters


class MotionTests(unittest.TestCase):
    def geometry(self):
        a=(8.65,6.10,1.25)
        b=(8.65,6.60,1.25)
        return swept_cells(a,b,ENVELOPE_RADIUS_M),landing_cells(a,b,ENVELOPE_RADIUS_M)

    def test_full_measured_envelope_allows_bounded_proposal(self):
        flight,descent=self.geometry()
        self.assertTrue(proposal((0,0,-1.25),(8.65,6.10,0),flight|descent)["envelope_and_descent_confirmed"])

    def test_missing_descent_cell_refuses_motion(self):
        flight,descent=self.geometry()
        free=flight|descent
        free.remove(next(iter(descent-flight)))
        result=proposal((0,0,-1.25),(8.65,6.10,0),free)
        self.assertFalse(result["envelope_and_descent_confirmed"])
        self.assertFalse(result["missing_flight_cells"])
        self.assertTrue(result["missing_descent_cells"])

    def test_missing_swept_cell_refuses_motion(self):
        flight,descent=self.geometry()
        free=flight|descent
        free.remove(next(iter(flight-descent)))
        self.assertFalse(proposal((0,0,-1.25),(8.65,6.10,0),free)["envelope_and_descent_confirmed"])

    def test_nonfinite_or_overbudget_proposal_is_rejected(self):
        for offset in ((3.01,0,0),(float("nan"),0,0),(0,0,0)):
            with self.assertRaises(ValueError): proposal((0,0,-1.25),(8.65,6.10,0),set(),offset)

    def controller(self,stop=None):
        controller=MotionHover.__new__(MotionHover)
        controller.motion_active=True
        controller.case="diagnostic_silence"
        controller.motion=dict(start_ned_m=[0,0,-1.25],offset_ned_m=OFFSET_NED)
        controller.motion_events={"lifecycle_hover":{}}
        controller.supervision=SimpleNamespace(stop_request=stop)
        controller.position_sim_ms=3000
        controller.position=(.2,0,-1.25)
        controller.injections=0
        def inject(): controller.injections+=1
        controller.observer=SimpleNamespace(event=lambda *args,**kwargs:None,suppress_diagnostics=inject)
        return controller

    def test_injection_waits_for_mid_ramp_and_occurs_once(self):
        controller=self.controller()
        with patch("gazebo.supervised_motion.LifecycleHover.pump",return_value=None):
            controller.pump((.249,0,-1.25))
            self.assertEqual(controller.injections,0)
            controller.pump((.25,0,-1.25))
            controller.pump((.26,0,-1.25))
        self.assertEqual(controller.injections,1)
        self.assertEqual(controller.motion["injection_command_progress"],.5)

    def test_unrelated_fault_cannot_be_hidden_by_late_injection(self):
        controller=self.controller(dict(reason="estimator_reset"))
        with patch("gazebo.supervised_motion.LifecycleHover.pump",return_value=None): controller.pump((.25,0,-1.25))
        self.assertEqual(controller.injections,0)
        self.assertNotIn("injection_ns",controller.motion)

    def poses(self,function):
        return [(i*100_000_000,(function(i/10),0,1.25)) for i in range(21)]

    def test_stop_requires_sustained_low_horizontal_speed(self):
        result=stopping(self.poses(lambda t:.1*min(t,1)),1_000_000_000)
        self.assertAlmostEqual(result["precommand_horizontal_speed_m_s"],.1)
        self.assertEqual(result["command_to_stop_confirmation_sim_s"],.5)

    def test_brief_pause_is_not_accepted_as_a_stop(self):
        def position(t):
            if t<=1: return .1*t
            if t<=1.2: return .1
            if t<=1.4: return .1+.1*(t-1.2)
            return .12
        result=stopping(self.poses(position),1_000_000_000)
        self.assertGreaterEqual(result["command_to_stop_confirmation_sim_s"],.9)

    def test_continued_translation_does_not_qualify_as_stopped(self):
        result=stopping(self.poses(lambda t:.1*t),1_000_000_000)
        self.assertIsNone(result["stop_confirmed_ns"])

    def test_only_declared_simulator_response_parameter_is_accepted(self):
        self.assertEqual(validated_response_parameters(None),{})
        self.assertEqual(validated_response_parameters({"MPC_XY_VEL_P_ACC":3.6}),{"MPC_XY_VEL_P_ACC":3.6})

    def test_parameter_candidate_cannot_change_estimator_or_safety_limits(self):
        for parameters in ({"EKF2_GPS_CTRL":1},{"MPC_XY_VEL_P_ACC":float("nan")},{"MPC_ACC_HOR_MAX":10},{"MPC_XY_VEL_P_ACC":5.4}):
            with self.assertRaises(ValueError): validated_response_parameters(parameters)

    def test_reference_ramp_cannot_exceed_declared_speed(self):
        validate_profile(6000,.125)
        validate_profile(12000,.0625)
        for duration,speed in ((3000,.125),(6000,.0625),(0,.125),(6000,float("nan"))):
            with self.assertRaises(ValueError): validate_profile(duration,speed)


if __name__=="__main__": unittest.main()
