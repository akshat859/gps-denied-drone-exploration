"""Recorded local-SITL startup/hover/landing through the existing Hover lifecycle."""
import queue
import json
import time

from gazebo.live_supervisor_observer import LiveSupervisorObserver,host_ns
from gazebo.supervised_offboard import SupervisedHover,SupervisedTransport,SupervisionAbort


class RecordedMav:
    def __init__(self,mav,observer):
        self.mav=mav
        self.observer=observer

    def __getattr__(self,name):
        operation=getattr(self.mav,name)
        if not name.endswith("_send"): return operation
        def send(*args,**kwargs):
            start=host_ns()
            result=operation(*args,**kwargs)
            end=host_ns()
            if name=="command_long_send":
                self.observer.event("command_api_completed",command=int(args[2]),params=list(args[4:]),
                    started_host_ns=start,completed_host_ns=end,
                    supervisor_request_present=self.observer.transport.stop_request is not None)
            elif name=="set_position_target_local_ned_send":
                self.observer.event("setpoint_api_completed",target_ned_m=list(args[5:8]),
                    started_host_ns=start,completed_host_ns=end)
            return result
        return send


class RecordedRaw:
    def __init__(self,raw,observer):
        self.raw=raw
        self.mav=RecordedMav(raw.mav,observer)
    def recv_match(self): return self.raw.recv_match()
    def close(self): self.raw.close()


class LifecycleTransport(SupervisedTransport):
    def __init__(self,raw,output,observer):
        self.observer=observer
        super().__init__(RecordedRaw(raw,observer),output,message_listener=observer.on_message,allow_arming=True)

    def _receive(self,message):
        received=host_ns()
        super()._receive(message)
        if (message.get_srcSystem(),message.get_srcComponent())!=(1,1): return
        if message.get_type()=="COMMAND_ACK":
            self.observer.event("command_ack_received",command=int(message.command),result=int(message.result),
                received_host_ns=received,target_system=int(getattr(message,"target_system",0)))
        elif message.get_type()=="HEARTBEAT":
            self.observer.event("vehicle_heartbeat",received_host_ns=received,
                armed=bool(message.base_mode & 128),main_mode=(message.custom_mode>>16)&255,
                sub_mode=(message.custom_mode>>24)&255)


class LifecycleObserver(LiveSupervisorObserver):
    def __init__(self,output):
        super().__init__(output,150)
        self.transport=None
        self.first_sim_ms=None
        self.latest_sim_ms=None
        self.arming_observed=False
        self.streams_seen=set()
        self.last_stream_request_ns=0
        self.last_odometry_host_ns=None
        self.reported_odometry_reset=None

    def publish_state(self):
        if self.core.active and not self.closed:
            last=self.last_odometry_host_ns if self.last_odometry_host_ns is not None else self.core.started_ns
            now=host_ns()
            if now-last>self.core.silence_ns:
                self.core.fault("mavlink_odometry_silence",now,silence_ns=now-last)
        super().publish_state()
        if self.transport is None: return
        self.transport.set_qualification(self.core.state)
        while True:
            try: action=self.stop_requests.get_nowait()
            except queue.Empty: break
            self.transport.request_stop(action)

    def on_message(self,message):
        super().on_message(message)
        kind=message.get_type()
        if kind in ("ATTITUDE_QUATERNION","LOCAL_POSITION_NED","ODOMETRY"):
            self.streams_seen.add(kind)
        if kind=="ODOMETRY":
            self.last_odometry_host_ns=host_ns()
            self.event("mavlink_odometry_delivered",reset_counter=int(message.reset_counter),
                simulation_us=int(message.time_usec),received_host_ns=self.last_odometry_host_ns)
            if self.reported_odometry_reset!=message.reset_counter:
                self.reported_odometry_reset=int(message.reset_counter)
                self.event("mavlink_reset_counter_observed",reset_counter=self.reported_odometry_reset,
                    simulation_us=int(message.time_usec))
        if message.get_type()=="HEARTBEAT" and message.base_mode & 128:
            self.arming_observed=True
        if kind=="HEARTBEAT" and self.transport is not None:
            now=host_ns()
            if now-self.last_stream_request_ns>=1_000_000_000:
                requested=[]
                for name,message_id,interval in (("ATTITUDE_QUATERNION",31,20000),("LOCAL_POSITION_NED",32,40000),("ODOMETRY",331,50000)):
                    if name not in self.streams_seen:
                        self.transport.mav.command_long_send(1,1,511,0,message_id,interval,0,0,0,0,0)
                        requested.append(name)
                self.last_stream_request_ns=now
                if requested: self.event("streams_requested_after_peer_heartbeat",streams=requested)
        if message.get_type()=="ATTITUDE_QUATERNION":
            self.latest_sim_ms=int(message.time_boot_ms)
            if self.first_sim_ms is None: self.first_sim_ms=self.latest_sim_ms
            self.on_sim_time(self.first_sim_ms,self.latest_sim_ms)

    def reset_stream_ready(self):
        with self.lock:
            return (self.streams_seen=={"ATTITUDE_QUATERNION","LOCAL_POSITION_NED","ODOMETRY"}
                and self.last_odometry_host_ns is not None
                and host_ns()-self.last_odometry_host_ns<=self.core.silence_ns
                and self.core.last_odometry_reset is not None
                and self.core.last_odometry_reset==self.core.last_reset)

    def suppress_diagnostics(self):
        with self.lock:
            now=host_ns()
            self.suppress_until_ns=now+450_000_000
            self.suppression=dict(start_host_ns=now,end_host_ns=self.suppress_until_ns,
                simulation_ms=self.latest_sim_ms,scope="diagnostic feed only; PX4 sensor and pose feeding continue")
            self.event("diagnostic_feed_suppressed",**self.suppression)

    def close_study(self,reason):
        with self.lock:
            if not self.closed:
                self.closed=True
                self.event("study_window_closed",reason=reason,simulation_ms=self.latest_sim_ms,state=self.core.state)

    def finish(self):
        super().finish()
        path=self.output/"live-supervisor.json"
        if path.exists():
            report=json.loads(path.read_text())
            report.update(scope="opt-in local simulator lifecycle",arming_permitted_by_wrapper=True,
                actual_arming_observed=self.arming_observed,
                required_streams_observed=sorted(self.streams_seen),
                transport="owned local SITL diagnostics and opt-in Hover adapter; historical runner unchanged")
            path.write_text(json.dumps(report,indent=2)+"\n")


class LifecycleHover(SupervisedHover):
    def __init__(self,mavutil,transport,run,observer,case,*,scan_file):
        self.observer=observer
        self.case=case
        super().__init__(mavutil,transport,run,live_lidar=True,scan_file=scan_file)

    def run_hover(self,*args,**kwargs):
        deadline=time.monotonic()+90
        while not self.observer.reset_stream_ready():
            if self.supervision.stop_request is not None or time.monotonic()>=deadline:
                raise SupervisionAbort("independent reset telemetry did not qualify before startup")
            self.pump()
            time.sleep(.02)
        self.observer.event("independent_reset_stream_ready_before_startup")
        return super().run_hover(*args,**kwargs)

    def command(self,command,*params):
        if command==self.mav.MAV_CMD_COMPONENT_ARM_DISARM and params and params[0]>0:
            if not self.observer.reset_stream_ready():
                raise SupervisionAbort("fresh agreeing reset telemetry is required at arming")
            self.observer.event("reset_stream_checked_at_arm",native_reset=self.observer.core.last_reset,
                mavlink_reset=self.observer.core.last_odometry_reset,
                odometry_age_ns=host_ns()-self.observer.last_odometry_host_ns)
        return super().command(command,*params)

    def run_leg(self,target,events):
        test=events["lifecycle_hover"]=dict(target_ned_m=list(target),
            settled_start_ns=self.position_sim_ms*1_000_000,settled_start_host_ns=host_ns(),
            requested_clean_hold_sim_s=8 if self.case=="clean" else 4)
        self.observer.event("settled_hover_started",**test)
        end=self.position_sim_ms+test["requested_clean_hold_sim_s"]*1000
        deadline=time.monotonic()+45
        try:
            while self.position_sim_ms<end:
                if not self.can_track() or time.monotonic()>=deadline:
                    raise RuntimeError("lost tracking or progress during declared steady hover")
                self.pump(target,yaw=self.yaw_setpoint)
                time.sleep(.02)
            test["clean_hold_end_ns"]=self.position_sim_ms*1_000_000
            test["clean_hold_end_host_ns"]=host_ns()
            if self.case=="diagnostic_silence":
                test["injection_ns"]=self.position_sim_ms*1_000_000
                self.observer.suppress_diagnostics()
                while time.monotonic()<deadline:
                    self.pump(target,yaw=self.yaw_setpoint)
                    time.sleep(.02)
                raise RuntimeError("declared diagnostic silence did not stop the mission")
            test["outcome"]="clean_hold_completed"
            events["outcome"]="clean_hover_completed"
        finally:
            test["end_ns"]=self.position_sim_ms*1_000_000
            test["end_host_ns"]=host_ns()
            if self.supervision.stop_request:
                test["outcome"]="supervisor_aborted"
                events["outcome"]="supervisor_aborted"
            self.observer.event("settled_hover_ended",**test)
