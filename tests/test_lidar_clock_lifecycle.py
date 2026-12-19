import unittest
from types import SimpleNamespace
from unittest.mock import patch
from gazebo.lidar_clock_lifecycle import odometry_with_epoch,LidarClockObserver,UnarmedLidarController
from gazebo.native_clock_transport import NativeClockObserver
from gazebo.capture_supervised_lifecycle import validated_logger_topics


class LidarClockLifecycleTests(unittest.TestCase):
    def test_boundary_adds_epoch_without_changing_position_or_covariance(self):
        covariance=[.1,.2]
        original=(123456,1,12,.1,.2,.3,covariance)
        converted=odometry_with_epoch(original)
        self.assertEqual(converted[0],5123456)
        self.assertEqual(converted[1:],original[1:])
        self.assertIs(converted[-1],covariance)
        self.assertEqual(original[0],123456)

    def test_missing_or_invalid_measurement_timestamp_is_rejected(self):
        for args in ((),(0,),(-1,),(1.5,)):
            with self.assertRaises(ValueError): odometry_with_epoch(args)

    def test_measured_observer_disables_synthetic_pose_feed(self):
        observer=LidarClockObserver("unused","clean")
        calls=[]
        observer.transport=SimpleNamespace(mav=SimpleNamespace(odometry_send=lambda *a,**k:calls.append(a)))
        message=SimpleNamespace(get_type=lambda:"ATTITUDE_QUATERNION",time_boot_ms=25000)
        with patch("gazebo.live_supervisor_observer.LiveSupervisorObserver.on_message"):
            NativeClockObserver.on_message(observer,message)
        self.assertFalse(observer.synthetic_pose_feed)
        self.assertEqual(calls,[])

    def test_unarmed_controller_rejects_arm_takeoff_and_mode_requests(self):
        controller=UnarmedLidarController.__new__(UnarmedLidarController)
        for command in (400,22,176):
            with self.assertRaises(RuntimeError): controller.command(command,1)

    def test_timesync_status_logging_is_an_explicit_allowed_selection(self):
        self.assertEqual(validated_logger_topics(("timesync_status",)),("timesync_status",))
        with self.assertRaises(ValueError): validated_logger_topics(("timesync_status","../other",))

    def test_clock_rewind_changes_guard_observation_only_once(self):
        observer=LidarClockObserver("unused","clock_rewind")
        observer.injection={}; observer.rewind_pending=True
        self.assertEqual(observer.transform_clock(5000000000,100),4000000000)
        self.assertEqual(observer.transform_clock(5004000000,101),5004000000)
        self.assertEqual(observer.injection["actual_simulation_ns"],5000000000)

    def test_closed_study_disables_pose_feed_before_logging_tail(self):
        controller=UnarmedLidarController.__new__(UnarmedLidarController)
        controller.observer=SimpleNamespace(closed=True)
        controller.study={}; controller.lidar=SimpleNamespace(anchor_ns=123)
        controller.odometry_alignment={}; controller.scan_stamp=100; controller.pose_stamp=100
        controller.feed=True
        controller.run_hover()
        self.assertFalse(controller.feed)


if __name__=="__main__": unittest.main()
