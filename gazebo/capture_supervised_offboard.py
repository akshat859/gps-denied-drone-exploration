"""Unarmed qualification of an opt-in offboard adapter and direct fault dispatch."""
import argparse
import hashlib
import json
import os
import queue
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.capture_imu_delivery import trial
from gazebo.live_supervisor_observer import LiveSupervisorObserver,host_ns
from gazebo.supervised_offboard import SupervisedTransport,SupervisedHover,SupervisionAbort


CASES={"clean":55,"native_fault":75,"diagnostic_silence":55,"owned_px4_exit":55}
PROTOCOL=dict(simulation_only=True,arming_allowed=False,case_durations_sim_s=CASES,
    startup_warmup_sim_s=20,silence_threshold_wall_ms=250,max_diagnostic_delivery_wall_ms=100,
    detection_to_land_api_limit_wall_ms=50,land_api_to_ack_limit_wall_ms=500,
    ack_result_required=0,mission_writes_after_inhibition_allowed=0,
    diagnostic_silence_wall_ms=450,main_loop_block_wall_ms=650,
    owned_px4_exit_after_sim_s=30,exit_fault_reasons=("diagnostic_transport_closed","input_silence","voter_silence"),
    exit_case_ack_expected=False,physical_landing_qualification=False,
    scope="unarmed inherited Hover.pump setpoint path and guarded route entry; not navigation or airborne response")


class OffboardObserver(LiveSupervisorObserver):
    background_message_delivery=True

    def __init__(self,output,duration,case):
        super().__init__(output,duration,suppress_at_s=30 if case=="diagnostic_silence" else None)
        self.case=case
        self.transport=None
        self.controller=None
        self.processes=None
        self.exit_injected=False
        self.block=None
        self.ground_setpoint_attempts=0
        self.ground_setpoints_rejected=0
        self.route_entries_rejected=0
        self.first_route_rejection=None

    def bind_processes(self,processes): self.processes=processes

    def publish_state(self):
        super().publish_state()
        if self.transport is None: return
        self.transport.set_qualification(self.core.state)
        while True:
            try: request=self.stop_requests.get_nowait()
            except queue.Empty: break
            self.transport.request_stop(request)

    def process_stop_requests(self,*args,**kwargs):
        # The live worker wakes the I/O owner; the receive loop is not the sender.
        pass

    def on_sim_time(self,start_ms,current_ms):
        super().on_sim_time(start_ms,current_ms)
        elapsed=(current_ms-start_ms)/1000
        if self.case=="owned_px4_exit" and not self.exit_injected and elapsed>=30:
            assert self.processes and self.processes[1].poll() is None
            self.exit_injected=True
            self.event("owned_px4_exit_requested",pid=self.processes[1].pid,simulation_ms=current_ms)
            os.kill(self.processes[1].pid,signal.SIGINT)
        if self.case=="diagnostic_silence" and self.suppression is not None and self.block is None:
            self.block=dict(start_host_ns=host_ns(),requested_wall_ms=650,
                scope="deliberate main-loop wait; not a mapping benchmark")
            self.event("main_loop_wait_started",**self.block)
            time.sleep(.650)
            self.block["end_host_ns"]=host_ns()
            self.event("main_loop_wait_ended",**self.block)
        if not self.core.active: return
        self.ground_setpoint_attempts+=1
        try:
            # Exercise the inherited flight pump without arming, changing mode or
            # feeding truth positions into navigation. These are ground commands.
            self.controller.pump((0.,0.,0.),yaw=0.)
        except SupervisionAbort:
            self.ground_setpoints_rejected+=1
            self.controller.pump()
        if self.core.state=="LATCHED":
            try: self.controller.fly_registered_leg()
            except SupervisionAbort:
                self.route_entries_rejected+=1
                if self.first_route_rejection is None:
                    self.first_route_rejection=host_ns()
                    self.event("route_entry_inhibited")
            else: raise AssertionError("latched supervisor admitted a new route")

    def accept_expected_exit(self,processes):
        if not (self.case=="owned_px4_exit" and self.exit_injected and processes[1].poll() is not None and processes[0].poll() is None):
            return False
        deadline=time.monotonic()+1
        while not self.core.transport_ended and time.monotonic()<deadline: time.sleep(.005)
        if self.core.first_fault is None or self.core.first_fault["reason"] not in PROTOCOL["exit_fault_reasons"] or not self.core.transport_ended:
            raise RuntimeError("owned process exit did not produce the expected pipe-closure latch")
        if not self.transport.stop_finished.wait(1): raise RuntimeError("exit stop request was not serviced")
        self.controller.pump()
        try: self.controller.fly_registered_leg()
        except SupervisionAbort: self.route_entries_rejected+=1
        else: raise AssertionError("process exit admitted another route")
        with self.lock:
            self.closed=True
            self.event("study_window_closed",state=self.core.state,reason="expected owned PX4 exit")
        return True

    def finish(self):
        super().finish()
        path=self.output/"offboard-observer.json"
        path.write_text(json.dumps(dict(case=self.case,ground_setpoint_attempts=self.ground_setpoint_attempts,
            ground_setpoints_rejected=self.ground_setpoints_rejected,route_entries_rejected=self.route_entries_rejected,
            first_route_rejection_host_ns=self.first_route_rejection,main_loop_wait=self.block,
            owned_px4_exit_injected=self.exit_injected,external_pose_feed_enabled=False,
            actual_navigation_validated=False,offboard_adapter_connected=True,
            inherited_hover_pump_exercised=True,historical_runner_changed=False),indent=2)+"\n")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build",type=Path,required=True)
    parser.add_argument("--models",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    parser.add_argument("--cases",nargs="+",choices=CASES,default=list(CASES))
    args=parser.parse_args()
    os.environ["MAVLINK20"]="1"
    from pymavlink import mavutil
    assert mavutil.mavlink20()
    if subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==0: raise RuntimeError("PX4 already running")
    if subprocess.check_output(["ss","-H","-lun","sport = :14550"],text=True).strip(): raise RuntimeError("UDP 14550 in use")
    args.output.mkdir(parents=True,exist_ok=False)
    (args.output/"declared-protocol.json").write_text(json.dumps(PROTOCOL,indent=2)+"\n")
    paths=[Path("gazebo")/p for p in ("capture_supervised_offboard.py","supervised_offboard.py",
        "capture_imu_delivery.py","live_supervisor_observer.py","live_imu_supervisor.py","imu_integrity_monitor.py",
        "async_audit_writer.py")]
    paths += [Path("drone_inspection")/p for p in ("gps_denied_hover.py","sitl_route.py")]
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    (args.output/"source-hashes.json").write_text(json.dumps(hashes,indent=2)+"\n")
    for p in paths:
        target=args.output/"source-at-capture"/p
        target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes(p.read_bytes())
    binary=(args.build/"bin/px4").resolve()
    metadata=json.loads((args.build/"build-metadata.json").read_text())
    assert hashlib.sha256(binary.read_bytes()).hexdigest()==metadata["candidate_binary_sha256"]
    for case in args.cases:
        output=args.output/case
        observer=OffboardObserver(output,CASES[case],case)
        def connect(endpoint,**kwargs):
            assert endpoint=="udpin:127.0.0.1:14550"
            raw=mavutil.mavlink_connection(endpoint,**kwargs)
            transport=SupervisedTransport(raw,output,message_listener=observer.on_message)
            observer.transport=transport
            observer.controller=SupervisedHover(mavutil,transport,output)
            observer.controller.feed=False
            return transport
        trial(output.resolve(),args.px4.resolve(),args.models.resolve(),CASES[case],0,binary=binary,
            pause_schedule=[],runtime_etc=(args.build/"runtime/etc").resolve(),capture_tail_s=1,
            diagnostic_env={"INSPECTION_RELAY_DELAY":"1"} if case=="native_fault" else None,
            live_observer=observer,link_factory=connect)
        assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in hashes.items())


if __name__=="__main__": main()
