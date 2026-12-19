"""Join native clock confirmation, observed clock and existing IMU command gates."""
import json
import os
from pathlib import Path
import queue
import signal
import threading

from gazebo.live_supervisor_observer import LiveSupervisorObserver,host_ns
from gazebo.native_clock_gate import NativeClockGate
from gazebo.simulator_clock_sync import ClockGuard,GazeboClockPeer,ClockUnavailable,EPOCH_NS
from gazebo.supervised_offboard import SupervisedTransport,SupervisionAbort,mission_message


class ClockCommandTransport(SupervisedTransport):
    def __init__(self,raw,output,observer,*,partition=None,guard_clock_transform=None):
        self.observer=observer
        self.clock_guard=ClockGuard()
        self.clock_peer=GazeboClockPeer(self.clock_guard,partition or f"inspection_imu_delivery_{os.getpid()}_0",
            guard_clock_transform=guard_clock_transform)
        self.old_peers=[]
        super().__init__(raw,output,message_listener=observer.on_message,admission_check=self.admit)

    def clock_ready(self,now,*,mission=False):
        value=self.clock_guard.view
        return bool(not value["first_fault"] and value["sim_ns"] is not None
            and value["advance_host_ns"] is not None and 0<=now-value["advance_host_ns"]<=100_000_000
            and value["peer_host_ns"] is not None and 0<=now-value["peer_host_ns"]<=100_000_000
            and (not mission or value["probe_phase"]))

    def admit(self,name,args):
        if name in ("heartbeat_send","timesync_send"): return True
        if name=="command_long_send" and (args[2] in (21,511) or args[2]==400 and args[4]==0): return True
        native=self.observer.native_gate
        now=host_ns()
        source=self.clock_guard.view
        fault=native.view["fault"] or source["first_fault"]
        if fault and self.stop_request is None:
            self.request_stop(dict(reason=fault["reason"],detected_host_ns=fault["host_ns"],action="LAND_AND_INHIBIT"))
        if fault or not native.ready(now) or not self.clock_ready(now,mission=mission_message(name,args)): return False
        if name=="odometry_send":
            age=source["sim_ns"]+EPOCH_NS-int(args[0])*1000
            if not 0<=age<=180_000_000:
                reason="future_measurement" if age<0 else "stale_measurement"
                self.request_stop(dict(reason=reason,detected_host_ns=now,action="LAND_AND_INHIBIT"))
                return False
        return True

    def set_qualification(self,state):
        now=host_ns()
        qualified=state=="OPEN" and self.observer.native_gate.ready(now) and self.clock_ready(now,mission=True)
        super().set_qualification("OPEN" if qualified else "LATCHED" if state=="LATCHED" else "WARMUP")

    def close(self):
        super().close()
        self.clock_peer.close(self.output)


class ClockPipe:
    def __init__(self,pipe,observer): self.pipe=pipe; self.observer=observer
    def __iter__(self):
        try:
            for line in self.pipe:
                if "CLOCKSYNC," in line: self.observer.clock_line(line)
                yield line
        finally:
            with self.observer.lock:
                if not self.observer.closed:
                    self.observer.native_gate.fault("native_clock_transport_closed",host_ns())
                    self.observer.publish_state()
    def close(self): self.pipe.close()


class WireMav:
    def __init__(self,mav,observer): self.raw=mav; self.observer=observer
    def __getattr__(self,name):
        method=getattr(self.raw,name)
        if not name.endswith("_send"): return method
        def send(*args,**kwargs):
            now=host_ns()
            result=method(*args,**kwargs)
            if name=="odometry_send":
                native=self.observer.native_gate.view
                self.observer.wire_poses.append(dict(send_host_ns=now,input_sample_us=int(args[0]),x=float(args[3]),
                    position_ned_m=list(args[3:6]),
                    native_sequence=native["sequence"],native_session=native["session"],native_confirmed=native["confirmed"]))
            elif mission_message(name,args):
                self.observer.wire_mission.append(dict(name=name,host_ns=now,native=self.observer.native_gate.view,
                    qualification=self.observer.transport.qualification))
            return result
        return send


class WireRaw:
    def __init__(self,raw,observer): self.raw=raw; self.mav=WireMav(raw.mav,observer)
    def recv_match(self): return self.raw.recv_match()
    def close(self): self.raw.close()


class NativeClockObserver(LiveSupervisorObserver):
    background_message_delivery=True

    def __init__(self,output,case,duration=40,*,synthetic_pose_feed=True):
        super().__init__(output,duration)
        self.case=case
        self.synthetic_pose_feed=synthetic_pose_feed
        self.native_gate=NativeClockGate()
        self.transport=None
        self.controller=None
        self.clock_rows=[]
        self.wire_poses=[]
        self.wire_mission=[]
        self.reply_rows=[]
        self.last_clock_request_ns=0
        self.last_pose_ms=None
        self.pose_index=0
        self.first_open_ms=None
        self.injection=None
        self.suppress_clock_until=0
        self.setpoint_attempts=0
        self.setpoints_rejected=0
        self.route_rejections=0
        self.restart_thread=None
        self.restart_errors=[]

    def start(self,pipe,log_stream): super().start(ClockPipe(pipe,self),log_stream)

    def clock_line(self,line):
        now=host_ns()
        with self.lock:
            suppressed=now<self.suppress_clock_until
            self.clock_rows.append(dict(record=line.strip(),host_ns=now,suppressed=suppressed))
            if not self.closed and not suppressed: self.native_gate.feed(line,now)
            self.publish_state()

    def publish_state(self):
        if not self.closed:
            now=host_ns()
            if self.core.active: self.native_gate.activate(now)
            self.native_gate.tick(now)
        super().publish_state()
        if self.transport is None: return
        self.transport.set_qualification(self.core.state)
        fault=self.native_gate.view["fault"] or self.transport.clock_guard.view["first_fault"]
        if fault and not self.closed:
            self.transport.request_stop(dict(action="LAND_AND_INHIBIT",reason=fault["reason"],detected_host_ns=fault["host_ns"]))
        while True:
            try: request=self.stop_requests.get_nowait()
            except queue.Empty: break
            self.transport.request_stop(request)

    def on_message(self,message):
        super().on_message(message)
        if self.transport is None: return
        kind=message.get_type()
        if kind=="HEARTBEAT" and host_ns()-self.last_clock_request_ns>=1_000_000_000:
            self.transport.mav.command_long_send(1,1,511,0,111,10000,0,0,0,0,0)
            self.last_clock_request_ns=host_ns()
        elif kind=="TIMESYNC" and message.tc1==0:
            self.reply_to_timesync(int(message.ts1))
        elif kind=="ATTITUDE_QUATERNION" and not self.closed and self.synthetic_pose_feed:
            current=int(message.time_boot_ms)
            if self.last_pose_ms is not None and current-self.last_pose_ms<100: return
            self.last_pose_ms=current
            # Synthetic unarmed measurements use a declared 4 ms acquisition age.
            native_acquisition=current*1000-4000-(0,40000,80000)[self.pose_index%3]
            remote_acquisition=native_acquisition+EPOCH_NS//1000
            covariance=[float("nan")]*21
            for i in (0,6,11): covariance[i]=.03**2
            try:
                self.transport.mav.odometry_send(remote_acquisition,1,12,(self.pose_index+1)/10000,0.,0.,
                    [float("nan")]*4,*([float("nan")]*6),covariance,[float("nan")]*21,estimator_type=2,quality=100)
            except SupervisionAbort: pass
            else: self.pose_index+=1

    def reply_to_timesync(self, request_ns):
        guard = self.transport.clock_guard
        with guard.lock:
            now = host_ns()
            guard.peer(request_ns, now)
            try:
                remote = guard.reply_stamp(request_ns, now)
            except ClockUnavailable:
                return
            self.transport.mav.timesync_send(remote, request_ns)
            guard.replied(now)
            self.reply_rows.append(dict(native_origin_ns=request_ns, remote_response_ns=remote, host_ns=now))

    def process_stop_requests(self,*args,**kwargs): pass

    def on_sim_time(self,start_ms,current_ms):
        super().on_sim_time(start_ms,current_ms)
        if self.transport is None or not self.core.active or self.closed: return
        if self.transport.qualification=="OPEN" and self.first_open_ms is None:
            self.first_open_ms=current_ms
            self.event("combined_clock_gate_open",simulation_ms=current_ms,native=self.native_gate.view)
        if (self.case!="clean" and self.first_open_ms is not None and self.injection is None
                and current_ms-self.first_open_ms>=3000):
            now=host_ns()
            self.injection=dict(start_host_ns=now,simulation_ms=current_ms,case=self.case)
            if self.case=="native_confirmation_silence":
                self.suppress_clock_until=now+450_000_000
                self.injection["end_host_ns"]=self.suppress_clock_until
            else:
                self.restart_thread=threading.Thread(target=self.restart_peer,name="owned-clock-peer-restart")
                self.restart_thread.start()
            self.event("clock_gate_injection",**self.injection)
        self.setpoint_attempts+=1
        try: self.controller.pump((0.,0.,0.),yaw=0.)
        except SupervisionAbort:
            self.setpoints_rejected+=1
            self.controller.pump()
        if self.transport.stop_request is not None:
            try: self.controller.fly_registered_leg()
            except SupervisionAbort: self.route_rejections+=1
            else: raise RuntimeError("latched clock gate admitted route work")

    def restart_peer(self):
        try:
            old=self.transport.clock_peer
            os.killpg(old.process.pid,signal.SIGINT)
            old.process.wait(timeout=5)
            path=self.output/"clock-reader-generation-1"
            path.mkdir()
            old.close(path)
            self.transport.old_peers.append(old)
            self.transport.clock_peer=GazeboClockPeer(self.transport.clock_guard,
                f"inspection_imu_delivery_{os.getpid()}_0")
            self.injection["replacement_started_host_ns"]=host_ns()
        except BaseException as error: self.restart_errors.append(repr(error))

    def finish(self):
        if self.restart_thread is not None: self.restart_thread.join(timeout=10)
        super().finish()
        (self.output/"native-clock-records.json").write_text(json.dumps(self.clock_rows)+"\n")
        (self.output/"clock-command-gate.json").write_text(json.dumps(dict(case=self.case,
            native_view=self.native_gate.view,source_view=self.transport.clock_guard.view,
            first_open_sim_ms=self.first_open_ms,injection=self.injection,
            wire_poses=self.wire_poses,timesync_reply_count=len(self.reply_rows),
            wire_mission=self.wire_mission,
            setpoint_attempts=self.setpoint_attempts,setpoints_rejected=self.setpoints_rejected,
            route_rejections=self.route_rejections,clock_reader_errors=self.transport.clock_peer.errors,
            restart_errors=self.restart_errors,arming_allowed=False,navigation_accuracy_qualified=False),indent=2)+"\n")
