import unittest
from gazebo.admitted_lidar_transport import clock_snapshot_ready
from gazebo.native_clock_gate import NativeClockGate
from gazebo.clock_confirmation_instrumentation import instrument_clock_confirmation,HELPER,EMIT


class NativeClockGateTests(unittest.TestCase):
    now=10_000_000_000
    def line(self,*,sent=None,session=1,sequence=500,converged=1,offset=-5000000,rtt=4000,remote=25000000):
        return f"CLOCKSYNC,S,{self.now if sent is None else sent},{session},20000000,{remote},{sequence},{converged},{offset},{rtt}"

    def test_rejected_high_rtt_neither_invalidates_nor_refreshes_clock(self):
        gate=NativeClockGate(); gate.feed(self.line(),self.now)
        gate.feed(self.line(sent=self.now+10_000_000,remote=24988000,rtt=12000),self.now+10_000_000)
        self.assertIsNone(gate.first_fault)
        self.assertEqual(gate.last_received_ns,self.now)
        gate.feed(self.line(sent=self.now+20_000_000,sequence=501),self.now+20_000_000)
        self.assertTrue(gate.ready(self.now+20_000_000))

    def test_fresh_gazebo_clock_cannot_mask_stale_native_confirmation(self):
        gate = NativeClockGate()
        gate.feed(self.line(sequence=26619, rtt=0), self.now)
        gate.activate(self.now)

        bad_reply = self.now + 98_607_000
        gate.feed(self.line(sent=bad_reply, sequence=26619, rtt=32_000), bad_reply)
        check_time = self.now + 113_028_000
        source = dict(first_fault=None, sim_ns=276_744_000_000, probe_phase=True,
                      advance_host_ns=check_time - 3_047_000, peer_host_ns=check_time - 14_521_000)
        self.assertIsNone(gate.first_fault)
        self.assertFalse(clock_snapshot_ready(gate.view, source, check_time, mission=True))

        good_reply = check_time + 2_926_000
        gate.feed(self.line(sent=good_reply, sequence=26620, rtt=0), good_reply)
        self.assertTrue(clock_snapshot_ready(gate.view, source, good_reply, mission=True))

    def test_reply_count_cannot_replace_native_convergence(self):
        gate=NativeClockGate(); gate.feed(self.line(sequence=499,converged=0),self.now)
        self.assertFalse(gate.ready(self.now))
        gate.feed(self.line(),self.now)
        self.assertTrue(gate.ready(self.now))

    def test_native_session_change_does_not_reopen(self):
        gate=NativeClockGate(); gate.feed(self.line(),self.now)
        gate.feed(self.line(session=2,sequence=501),self.now)
        self.assertFalse(gate.ready(self.now))
        self.assertEqual(gate.first_fault["reason"],"native_clock_session_changed")

    def test_native_loss_is_latched_after_recovery(self):
        gate=NativeClockGate(); gate.feed(self.line(),self.now); gate.activate(self.now)
        gate.tick(self.now+250_000_001)
        gate.feed(self.line(sent=self.now+260_000_000,sequence=501),self.now+260_000_000)
        self.assertFalse(gate.ready(self.now+260_000_000))
        self.assertEqual(gate.first_fault["reason"],"native_clock_silence")

    def test_stale_delivered_confirmation_is_a_fault(self):
        gate=NativeClockGate(); gate.activate(self.now)
        gate.feed(self.line(),self.now+100_000_001)
        self.assertEqual(gate.first_fault["reason"],"native_clock_delivery_stale")

    def test_false_convergence_or_wrong_offset_cannot_open(self):
        for line in (self.line(sequence=499),self.line(offset=0),"CLOCKSYNC,S,bad"):
            gate=NativeClockGate(); gate.feed(line,self.now)
            self.assertFalse(gate.ready(self.now))

    def test_native_sequence_reset_cannot_open_a_new_session(self):
        gate=NativeClockGate(); gate.feed(self.line(),self.now)
        gate.feed(self.line(sequence=1,converged=0),self.now)
        self.assertFalse(gate.ready(self.now))

    def test_diagnostic_instrumentation_preserves_original_update(self):
        original='#include "Timesync.hpp"\nvoid test() {\n\t\t_timesync_status_pub.publish(tsync_status);\n}\n'
        changed=instrument_clock_confirmation(original)
        self.assertEqual(changed.replace('\n'+HELPER,'').replace(EMIT,''),original)


if __name__=="__main__": unittest.main()
