import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from gazebo.capture_supervised_lifecycle import verify_clean_reference,PROTOCOL,validated_logger_topics
from gazebo.supervised_lifecycle import RecordedMav,LifecycleObserver,LifecycleHover,host_ns
from gazebo.supervised_offboard import SupervisionAbort


class Message(SimpleNamespace):
    def get_type(self): return self.kind


class LifecycleTests(unittest.TestCase):
    def test_extra_logging_is_restricted_to_observation_pair(self):
        self.assertEqual(validated_logger_topics(()),())
        self.assertEqual(validated_logger_topics(["vehicle_local_position_setpoint","vehicle_attitude_setpoint"]),
            ("vehicle_local_position_setpoint","vehicle_attitude_setpoint"))

    def test_extra_logging_cannot_change_sensor_topics_or_inject_paths(self):
        for topics in (("sensor_combined",),("../logger_topics.txt",),("vehicle_local_position_setpoint",)):
            with self.assertRaises(ValueError): validated_logger_topics(topics)

    def test_recording_preserves_setpoint_parameters(self):
        calls=[]
        events=[]
        mav=SimpleNamespace(set_position_target_local_ned_send=lambda *args,**kwargs:calls.append((args,kwargs)))
        observer=SimpleNamespace(event=lambda kind,**data:events.append((kind,data)))
        recorded=RecordedMav(mav,observer)
        args=(123,1,1,1,8,2.,3.,-1.25,0,0,0,0,0,0,.4,0)
        recorded.set_position_target_local_ned_send(*args)
        self.assertEqual(calls,[(args,{})])
        self.assertEqual(events[0][1]["target_ned_m"],[2.,3.,-1.25])

    def test_background_simulation_time_activates_without_controller_loop(self):
        observer=LifecycleObserver(Path("unused"))
        observer.event=lambda *args,**kwargs:None
        now=host_ns()
        observer.core.feed(f"SUPERVISOR,B,{now},1000000",now)
        observer.on_message(Message(kind="ATTITUDE_QUATERNION",time_boot_ms=1000))
        observer.on_message(Message(kind="ATTITUDE_QUATERNION",time_boot_ms=21000))
        self.assertTrue(observer.core.active)
        self.assertEqual(observer.core.minimum_sample_us,21000000)

    def test_reset_after_activation_remains_a_fault(self):
        observer=LifecycleObserver(Path("unused"))
        observer.event=lambda *args,**kwargs:None
        now=host_ns()
        observer.core.feed(f"SUPERVISOR,B,{now},1000000",now)
        observer.on_message(Message(kind="ODOMETRY",time_usec=1000000,reset_counter=7))
        observer.core.activate(now,1000000)
        observer.on_message(Message(kind="ODOMETRY",time_usec=1004000,reset_counter=8))
        self.assertEqual(observer.core.state,"LATCHED")
        self.assertIn("mavlink_estimator_reset",observer.core.faults)

    def test_interrupted_hover_preserves_phase_evidence(self):
        controller=LifecycleHover.__new__(LifecycleHover)
        controller.case="diagnostic_silence"
        controller.position_sim_ms=1000
        controller.yaw_setpoint=0
        controller.can_track=lambda:True
        controller.supervision=SimpleNamespace(stop_request=dict(reason="input_silence"))
        controller.observer=SimpleNamespace(event=lambda *args,**kwargs:None)
        def interrupted(*args,**kwargs): raise SupervisionAbort("latched")
        controller.pump=interrupted
        events={}
        with self.assertRaises(SupervisionAbort): controller.run_leg((0,0,-1.25),events)
        self.assertEqual(events["lifecycle_hover"]["outcome"],"supervisor_aborted")
        self.assertEqual(events["lifecycle_hover"]["end_ns"],1000000000)

    def test_fault_case_rejects_changed_configuration_or_failed_clean(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)
            def write(name,value): (path/name).write_text(json.dumps(value))
            write("qualification.json",dict(qualification_passed=True,case="clean",checks={"independent_reset_stream_received":True}))
            write("source-hashes.json",{"a":"h"})
            write("capture-events.json",dict(px4_binary_sha256="original"))
            write("declared-protocol.json",PROTOCOL)
            verify_clean_reference(path,{"a":"h"},{"px4_binary_sha256":"original"})
            with self.assertRaises(RuntimeError): verify_clean_reference(path,{"a":"h"},{"px4_binary_sha256":"changed"})
            with self.assertRaises(RuntimeError): verify_clean_reference(path,{"a":"changed"},{"px4_binary_sha256":"original"})
            write("qualification.json",dict(qualification_passed=False,case="clean"))
            with self.assertRaises(RuntimeError): verify_clean_reference(path,{"a":"h"},{"px4_binary_sha256":"original"})

    def test_missing_stream_requests_wait_for_known_heartbeat_peer(self):
        observer=LifecycleObserver(Path("unused"))
        observer.event=lambda *args,**kwargs:None
        calls=[]
        observer.transport=SimpleNamespace(set_qualification=lambda state:None,
            mav=SimpleNamespace(command_long_send=lambda *args:calls.append(args)))
        self.assertEqual(calls,[])
        observer.on_message(Message(kind="HEARTBEAT",base_mode=0))
        self.assertEqual([r[4] for r in calls],[31,32,331])
        observer.on_message(Message(kind="HEARTBEAT",base_mode=0))
        self.assertEqual(len(calls),3)

    def test_prearm_reset_baseline_requires_fresh_agreeing_stream(self):
        observer=LifecycleObserver(Path("unused"))
        observer.streams_seen={"ATTITUDE_QUATERNION","LOCAL_POSITION_NED","ODOMETRY"}
        observer.last_odometry_host_ns=host_ns()
        observer.core.last_reset=9
        observer.core.last_odometry_reset=9
        self.assertTrue(observer.reset_stream_ready())
        observer.core.last_odometry_reset=8
        self.assertFalse(observer.reset_stream_ready())
        observer.core.last_odometry_reset=9
        observer.last_odometry_host_ns-=300_000_000
        self.assertFalse(observer.reset_stream_ready())

    def test_arm_command_requires_current_independent_reset_baseline(self):
        controller=LifecycleHover.__new__(LifecycleHover)
        controller.mav=SimpleNamespace(MAV_CMD_COMPONENT_ARM_DISARM=400)
        controller.observer=SimpleNamespace(reset_stream_ready=lambda:False)
        with self.assertRaises(SupervisionAbort): controller.command(400,1)

    def test_independent_reset_stream_silence_latches_without_main_loop(self):
        observer=LifecycleObserver(Path("unused"))
        observer.event=lambda *args,**kwargs:None
        now=host_ns()
        observer.core.feed(f"SUPERVISOR,B,{now},1000000",now)
        observer.core.activate(now,1000000)
        observer.last_odometry_host_ns=now-300_000_000
        observer.publish_state()
        self.assertIn("mavlink_odometry_silence",observer.core.faults)


if __name__=="__main__": unittest.main()
