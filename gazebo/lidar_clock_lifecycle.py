"""Measured LiDAR clock integration, restricted to an owned unarmed simulator."""
import json
import os
from pathlib import Path
import subprocess
import threading
import time

from gazebo.check_imu_ground import stop
from gazebo.live_supervisor_observer import LiveSupervisorObserver,host_ns
from gazebo.native_clock_transport import NativeClockObserver,ClockCommandTransport,WireRaw
from gazebo.supervised_lifecycle import LifecycleHover
from gazebo.supervised_offboard import SupervisionAbort
from gazebo.simulator_clock_sync import EPOCH_NS


def odometry_with_epoch(args,epoch_us=EPOCH_NS//1000):
    if not args or type(args[0]) is not int or args[0]<=0: raise ValueError("invalid measured acquisition timestamp")
    return (args[0]+epoch_us,*args[1:])


class LidarClockTransport(ClockCommandTransport):
    def __init__(self,raw,output,observer):
        self.pose_attempts=[]
        super().__init__(WireRaw(raw,observer),output,observer,
            partition=f"inspection_supervised_lifecycle_{os.getpid()}",guard_clock_transform=observer.transform_clock)

    def enqueue(self,name,args,kwargs):
        if name!="odometry_send": return super().enqueue(name,args,kwargs)
        original=args
        converted=odometry_with_epoch(args)
        record=dict(acquisition_us=original[0],remote_sample_us=converted[0],position_ned_m=list(original[3:6]),
            attempted_host_ns=host_ns(),result="withheld")
        self.pose_attempts.append(record)
        try: result=super().enqueue(name,converted,kwargs)
        except SupervisionAbort: raise
        else: record["result"]="queued"; return result

    def close(self):
        super().close()
        (self.output/"measured-pose-attempts.json").write_text(json.dumps(self.pose_attempts,indent=2)+"\n")


class LidarClockObserver(NativeClockObserver):
    def __init__(self,output,case):
        super().__init__(output,case,duration=40,synthetic_pose_feed=False)
        self.first_sim_ms=None
        self.latest_sim_ms=None
        self.last_stream_request=0
        self.rewind_pending=False
        self.restart_info=None
        self.restart_reader=None
        self.replacement_heartbeats=0
        self.first_replacement_heartbeat_ns=None

    def on_message(self,message):
        super().on_message(message)
        kind=message.get_type()
        if kind=="HEARTBEAT":
            if message.base_mode & 128: raise RuntimeError("unarmed LiDAR study observed arming")
            if self.restart_info is not None and self.restart_info.get("new_pid"):
                self.replacement_heartbeats+=1
                if self.first_replacement_heartbeat_ns is None: self.first_replacement_heartbeat_ns=host_ns()
            if self.transport is not None and host_ns()-self.last_stream_request>=1_000_000_000:
                for message_id,interval in ((31,20000),(32,40000),(331,50000)):
                    self.transport.mav.command_long_send(1,1,511,0,message_id,interval,0,0,0,0,0)
                self.last_stream_request=host_ns()
        if kind=="ATTITUDE_QUATERNION":
            current=int(message.time_boot_ms)
            if self.latest_sim_ms is not None and current<self.latest_sim_ms:
                self.native_gate.fault("native_attitude_clock_rewind",host_ns())
            self.latest_sim_ms=current
            if self.first_sim_ms is None: self.first_sim_ms=current
            if not self.closed: self.on_sim_time(self.first_sim_ms,current)

    def on_sim_time(self,start_ms,current_ms):
        # Actual LiDAR pumping belongs to the controller thread, never this I/O callback.
        LiveSupervisorObserver.on_sim_time(self,start_ms,current_ms)
        if self.transport is not None and self.transport.qualification=="OPEN" and self.first_open_ms is None:
            self.first_open_ms=current_ms
            self.event("measured_clock_gate_open",simulation_ms=current_ms,native=self.native_gate.view)

    def transform_clock(self,stamp,now):
        if self.rewind_pending:
            self.rewind_pending=False
            self.injection["guard_rewind_host_ns"]=now
            self.injection["actual_simulation_ns"]=stamp
            self.injection["guard_simulation_ns"]=stamp-1_000_000_000
            return stamp-1_000_000_000
        return stamp

    def bind_owned_capture(self,processes,commands,environment,scratch,work):
        self.owned_processes=processes
        self.native_command=commands[1][1]
        self.native_cwd=commands[1][2]
        self.native_environment=dict(environment)
        self.scratch=scratch

    def restart_native(self):
        old=self.owned_processes[1]
        self.restart_info=dict(old_pid=old.pid,requested_host_ns=host_ns())
        self.event("owned_native_restart_requested",pid=old.pid)
        stop(old)
        self.restart_info.update(old_exit_code=old.poll(),old_closed_host_ns=host_ns())
        environment=dict(self.native_environment,PX4_GZ_MODEL_NAME="x500_lidar_2d_0")
        new=subprocess.Popen(self.native_command,cwd=self.native_cwd,env=environment,stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,start_new_session=True,text=True,bufsize=1)
        self.owned_processes[1]=new
        self.restart_info.update(new_pid=new.pid,started_host_ns=host_ns())
        def read():
            try:
                with (self.scratch/"px4-restart.log").open("w") as stream:
                    for line in new.stdout:
                        stream.write(line); stream.flush()
                        if "CLOCKSYNC," in line: self.clock_line(line)
            except BaseException as error: self.restart_errors.append(repr(error))
            finally: new.stdout.close()
        self.restart_reader=threading.Thread(target=read,name="restarted-native-log-reader")
        self.restart_reader.start()

    def close_study(self,reason):
        with self.lock:
            if not self.closed:
                self.closed=True
                self.event("study_window_closed",simulation_ms=self.latest_sim_ms,state=self.core.state,reason=reason)

    def finish(self):
        if self.restart_reader is not None:
            self.restart_reader.join(timeout=5)
            if self.restart_reader.is_alive(): raise RuntimeError("restarted native reader did not close")
        super().finish()
        (self.output/"measured-lidar-study.json").write_text(json.dumps(dict(case=self.case,
            first_sim_ms=self.first_sim_ms,last_sim_ms=self.latest_sim_ms,first_open_sim_ms=self.first_open_ms,
            injection=self.injection,native_restart=self.restart_info,replacement_heartbeats=self.replacement_heartbeats,
            first_replacement_heartbeat_ns=self.first_replacement_heartbeat_ns,synthetic_pose_feed=self.synthetic_pose_feed,
            controller=self.controller.study,read_only_truth_for_offline_scoring=True),indent=2)+"\n")


class UnarmedLidarController(LifecycleHover):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        if self.lidar is None or not self.feed: raise RuntimeError("measured LiDAR source is required")
        self.study=dict(pump_calls=0,admission_rejections=0,route_rejections=0,arming_requests=0,
            sensor_source="unchanged live LiDAR odometry",ground_truth_read_online=False)

    def command(self,command,*params):
        if command not in (21,511) and not (command==400 and params and params[0]==0):
            raise RuntimeError("unarmed measured-LiDAR controller cannot arm, take off or change mode")
        return super().command(command,*params)

    def run_hover(self,*args,**kwargs):
        deadline=time.monotonic()+170
        while not self.observer.closed and time.monotonic()<deadline:
            self.study["pump_calls"]+=1
            target=(0.,0.,0.) if self.supervision.qualification=="OPEN" else None
            try: self.pump(target,yaw=0. if target is not None else None)
            except SupervisionAbort: self.study["admission_rejections"]+=1
            if self.armed(): raise RuntimeError("measured LiDAR protocol must remain unarmed")
            observed=self.observer
            if (self.case!="clean" and observed.first_open_ms is not None and observed.injection is None
                    and observed.latest_sim_ms-observed.first_open_ms>=3000):
                observed.injection=dict(start_host_ns=host_ns(),case=self.case,simulation_ms=observed.latest_sim_ms)
                observed.event("measured_clock_fault_injection",**observed.injection)
                if self.case=="clock_rewind": observed.rewind_pending=True
                else: observed.restart_native()
            if self.supervision.stop_request is not None:
                try: self.supervision.require_open()
                except SupervisionAbort: self.study["route_rejections"]+=1
                else: raise RuntimeError("clock fault admitted route work")
                since=observed.injection["start_host_ns"] if observed.injection is not None else self.supervision.stop_request["detected_host_ns"]
                if self.case=="native_restart" and observed.restart_info is not None:
                    since=observed.first_replacement_heartbeat_ns
                    if since is None and host_ns()-observed.restart_info["started_host_ns"]>30_000_000_000:
                        raise TimeoutError("restarted native process did not establish a new heartbeat")
                if since is not None and host_ns()-since>=6_000_000_000:
                    observed.close_study("declared post-fault unarmed observation completed")
            time.sleep(.02)
        if not self.observer.closed: raise TimeoutError("unarmed LiDAR study timed out")
        self.study.update(lidar_anchor_ns=self.lidar.anchor_ns,odometry_alignment=dict(self.odometry_alignment),
            last_scan_stamp_ns=self.scan_stamp,last_measured_pose_stamp_ns=self.pose_stamp)
        self.feed=False  # The declared study is closed; the tail only drains telemetry.
