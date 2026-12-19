import queue
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace

from gazebo.supervised_offboard import SupervisedTransport,SupervisedHover,SupervisionAbort,host_ns


class Message(SimpleNamespace):
    def get_type(self): return self.kind
    def get_srcSystem(self): return 1
    def get_srcComponent(self): return 1


class Raw:
    def __init__(self):
        self.mav=self
        self.messages=queue.Queue()
        self.calls=[]
        self.land=threading.Event()
        self.closed=False

    def __getattr__(self,name):
        if not name.endswith("_send"): raise AttributeError(name)
        def send(*args,**kwargs):
            self.calls.append((name,args,threading.get_ident()))
            if name=="command_long_send" and args[2]==21:
                self.messages.put(Message(kind="COMMAND_ACK",command=21,result=0,target_system=255))
                self.land.set()
        return send

    def recv_match(self):
        try: return self.messages.get_nowait()
        except queue.Empty: return None

    def close(self): self.closed=True


class SupervisedOffboardTests(unittest.TestCase):
    def test_additional_gate_rechecks_queued_messages_at_transmission(self):
        valid={"value":True}
        self.transport.admission_check=lambda name,args:valid["value"]
        with self.transport.lock:
            self.transport.mav.set_position_target_local_ned_send(1)
            valid["value"]=False
        self.transport.stopping.wait(.03)
        self.assertFalse(any(name=="set_position_target_local_ned_send" for name,*_ in self.raw.calls))
        self.assertEqual(self.transport.discarded["set_position_target_local_ned_send"],1)

    def test_additional_gate_blocks_arm_even_when_base_gate_is_open(self):
        self.transport.allow_arming=True  # Fake transport only; no simulator/hardware.
        self.transport.admission_check=lambda name,args:False
        with self.assertRaises(SupervisionAbort): self.transport.mav.command_long_send(1,1,400,0,1)
        self.assertFalse(any(name=="command_long_send" and args[2]==400 for name,args,_ in self.raw.calls))

    def test_route_entry_rechecks_additional_gate(self):
        self.transport.admission_check=lambda name,args:False
        with self.assertRaises(SupervisionAbort): self.transport.require_open()

    def setUp(self):
        self.directory=tempfile.TemporaryDirectory()
        self.raw=Raw()
        self.transport=SupervisedTransport(self.raw,Path(self.directory.name))
        self.transport._receive(Message(kind="HEARTBEAT",autopilot=12,base_mode=0,custom_mode=0))
        self.transport.set_qualification("OPEN")

    def tearDown(self):
        self.transport.close()
        self.directory.cleanup()

    def stop(self):
        self.transport.request_stop(dict(reason="test_fault",detected_host_ns=host_ns()))

    def test_pending_setpoints_are_purged_atomically(self):
        with self.transport.lock:
            for _ in range(3): self.transport.mav.set_position_target_local_ned_send(1)
            self.stop()
        self.assertTrue(self.raw.land.wait(.5))
        self.assertFalse(any(name=="set_position_target_local_ned_send" for name,*_ in self.raw.calls))
        self.assertEqual(self.transport.discarded["set_position_target_local_ned_send"],3)

    def test_stop_dispatch_does_not_wait_for_controller_pump(self):
        self.stop()
        self.assertTrue(self.raw.land.wait(.5))
        self.assertEqual(self.transport.sent["supervisor_land"],1)
        self.assertEqual({identity for _,_,identity in self.raw.calls},{self.transport.thread.ident})

    def test_healthy_state_cannot_clear_latch_and_cleanup_cannot_duplicate_land(self):
        self.stop()
        self.transport.set_qualification("OPEN")
        self.stop()
        self.transport.mav.command_long_send(1,1,21,0)
        self.assertTrue(self.raw.land.wait(.5))
        self.assertEqual(self.transport.qualification,"LATCHED")
        self.assertEqual(self.transport.sent["supervisor_land"],1)

    def test_setpoints_and_mode_changes_rejected_after_stop(self):
        self.stop()
        with self.assertRaises(SupervisionAbort): self.transport.mav.set_position_target_local_ned_send(1)
        with self.assertRaises(SupervisionAbort): self.transport.mav.command_long_send(1,1,176,0,1,6)

    def test_ground_study_rejects_arming_even_when_open(self):
        with self.assertRaises(SupervisionAbort): self.transport.mav.command_long_send(1,1,400,0,1)
        self.assertFalse(any(name=="command_long_send" and args[2]==400 for name,args,_ in self.raw.calls))

    def test_heartbeat_and_pose_feed_remain_available_after_latch(self):
        with self.transport.lock:
            self.stop()
            self.transport.mav.heartbeat_send(1,1,0,0,0)
            self.transport.mav.odometry_send(1)
            self.assertEqual(len(self.transport.pending),2)

    def test_route_and_motion_entry_points_check_gate_before_work(self):
        controller=SupervisedHover.__new__(SupervisedHover)
        controller.supervision=self.transport
        self.stop()
        for operation in (lambda:controller.pump((0,0,0)),lambda:controller.fly_registered_leg(),lambda:controller.move_leg()):
            with self.assertRaises(SupervisionAbort): operation()

    def test_stale_unarmed_heartbeat_prevents_unqualified_landing_attempt(self):
        with self.transport.lock:
            self.transport.last_heartbeat["host_ns"]-=3_000_000_000
            self.stop()
        self.assertTrue(self.transport.stop_finished.wait(.5))
        self.assertEqual(self.transport.qualification,"LATCHED")
        self.assertEqual(self.transport.sent["supervisor_land"],0)
        self.assertIn("fresh unarmed PX4 heartbeat required",self.transport.errors)


if __name__=="__main__": unittest.main()
