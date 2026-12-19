import threading
import unittest
from types import SimpleNamespace
from gazebo.native_clock_gate import NativeClockGate
from gazebo.native_clock_transport import ClockCommandTransport
from gazebo.supervised_offboard import SupervisionAbort,host_ns


class NativeClockTransportTests(unittest.TestCase):
    def transport(self,confirmed):
        now=host_ns()
        native=NativeClockGate()
        native.feed(f"CLOCKSYNC,S,{now},1,20000000,25000000,{500 if confirmed else 499},{int(confirmed)},-5000000,4000",now)
        transport=ClockCommandTransport.__new__(ClockCommandTransport)
        transport.observer=SimpleNamespace(native_gate=native)
        transport.clock_guard=SimpleNamespace(view=dict(sim_ns=20000000000,advance_host_ns=now,
            peer_host_ns=now,first_fault=None,probe_phase=True))
        transport.lock=threading.RLock(); transport.stop_request=None; transport.qualification="WARMUP"
        transport.stopping=threading.Event(); transport.admission_check=transport.admit
        return transport

    def test_ready_peer_cannot_grant_arm_or_route_without_native_confirmation(self):
        transport=self.transport(False)
        transport.set_qualification("OPEN")
        self.assertEqual(transport.qualification,"WARMUP")
        self.assertFalse(transport.admit("command_long_send",(1,1,400,0,1)))
        with self.assertRaises(SupervisionAbort): transport.require_open()

    def test_native_confirmation_does_not_replace_imu_gate(self):
        transport=self.transport(True)
        transport.set_qualification("PRIMING")
        with self.assertRaises(SupervisionAbort): transport.require_open()
        transport.set_qualification("OPEN")
        transport.require_open()

    def test_expired_confirmation_is_rechecked_at_route_entry(self):
        transport=self.transport(True)
        transport.set_qualification("OPEN")
        value=dict(transport.observer.native_gate.view)
        value["sent_ns"]-=150000000
        transport.observer.native_gate.view=value
        with self.assertRaises(SupervisionAbort): transport.require_open()


if __name__=="__main__": unittest.main()
