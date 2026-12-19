"""Proper TIMESYNC peer and guarded synthetic odometry in owned unarmed SITL."""
import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo import capture_imu_delivery as harness
from gazebo.capture_odometry_timestamp_contract import GroundMav
from gazebo.simulator_clock_sync import ClockGuard,ClockUnavailable,GazeboClockPeer,host_ns,EPOCH_NS


PROTOCOL=dict(simulation_only=True,unarmed_only=True,arming_allowed=False,offboard_allowed=False,
    hardware_endpoint_allowed=False,synthetic_probes_not_navigation_validation=True,
    peer_clock_source="owned Gazebo /clock, no pose or kinematic truth",remote_epoch_ns=EPOCH_NS,
    timesync_request_interval_us=10000,native_convergence_samples_unchanged=500,
    native_max_rtt_us_unchanged=10000,minimum_responses_before_probes=600,warmup_sim_s=20,
    acquisition_conversion_error_limit_us=8000,status_conversion_residual_limit_us=4000,
    clock_freshness_wall_ms=100,clock_silence_wall_ms=250,measurement_max_age_sim_ms=180,
    maximum_clock_ahead_of_request_sim_ms=8,input_sample_ages_us=[0,40000,80000],
    capture_duration_sim_s=36,capture_tail_sim_s=1,probe_duration_sim_s=6,
    fault_after_probe_start_sim_s=3,clock_feed_suppression_wall_ms=450,
    coverage_flight=False,coverage_denominator=1788,flight_qualification=False,
    native_convergence_proven_live=False,
    qualification="600 responses only permits unarmed probes; native convergence and preservation require ULog audit")


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


class SyncGroundLink:
    def __init__(self,raw,output,mavutil,case):
        self.raw=raw
        self.output=output
        self.mavutil=mavutil
        self.case=case
        self.mav=GroundMav(raw.mav)
        self.guard=ClockGuard()
        self.suppress_until=0
        self.clock=GazeboClockPeer(self.guard,f"inspection_imu_delivery_{os.getpid()}_0",
            suppress_until=lambda:self.suppress_until)
        self.heartbeat_host=None
        self.heartbeats=0
        self.last_request=0
        self.first_attitude_ms=None
        self.last_attitude_ms=None
        self.probe_start_ms=None
        self.injection=None
        self.requests=0
        self.replies=[]
        self.sends=[]
        self.skipped=Counter()
        self.acks=[]

    def recv_match(self,**kwargs):
        message=self.raw.recv_match(**kwargs)
        now=host_ns()
        self.guard.check(now)
        if message is None or (message.get_srcSystem(),message.get_srcComponent())!=(1,1): return message
        kind=message.get_type()
        if kind=="HEARTBEAT":
            if message.base_mode & 128: raise RuntimeError("unarmed clock peer observed unexpected arming")
            self.heartbeats+=1
            self.heartbeat_host=now
            if now-self.last_request>=2_000_000_000:
                # The default stream was disabled. Ask PX4 to originate real requests.
                self.raw.mav.command_long_send(1,1,511,0,111,10000,0,0,0,0,0)
                self.last_request=now
        elif kind=="COMMAND_ACK":
            self.acks.append(dict(command=int(message.command),result=int(message.result),host_ns=now))
        elif kind=="TIMESYNC" and message.tc1==0:
            self.requests+=1
            with self.guard.lock:
                self.guard.peer(int(message.ts1),now)
                try: remote=self.guard.reply_stamp(int(message.ts1),now)
                except ClockUnavailable as error: self.skipped[str(error)]+=1
                else:
                    self.raw.mav.timesync_send(remote,int(message.ts1))
                    self.replies.append(dict(native_origin_ns=int(message.ts1),remote_response_ns=remote,
                        host_ns=now,clock_sim_ns=self.guard.sim_ns,clock_observed_host_ns=self.guard.advance_host_ns))
                    self.guard.replied(now)
        elif kind=="ATTITUDE_QUATERNION":
            current=int(message.time_boot_ms)
            if self.last_attitude_ms is not None and current<self.last_attitude_ms:
                self.guard.fault("native_attitude_clock_rewind",now)
            self.last_attitude_ms=current
            if self.first_attitude_ms is None: self.first_attitude_ms=current
            with self.guard.lock:
                try: self.guard.require_probe(now)
                except ClockUnavailable: return message
                if self.heartbeat_host is None or now-self.heartbeat_host>1_500_000_000: return message
                if self.probe_start_ms is None: self.probe_start_ms=current
                elapsed=current-self.probe_start_ms
                if self.case=="clock_silence" and self.injection is None and elapsed>=3000:
                    self.suppress_until=now+450_000_000
                    self.injection=dict(start_host_ns=now,end_host_ns=self.suppress_until,
                        last_clock_observation_host_ns=self.guard.advance_host_ns,
                        scope="withhold clock observations from guard only; raw clock, PX4 and simulator remain healthy")
                if elapsed>=6000: return message
                index=len(self.sends)
                age=PROTOCOL["input_sample_ages_us"][index%3]
                native_acquisition=current*1000-age
                remote_acquisition=native_acquisition+EPOCH_NS//1000
                self.guard.require_sample(remote_acquisition,now)
                covariance=[math.nan]*21
                for axis in (0,6,11): covariance[axis]=.03**2
                x=(index+1)/10000
                self.raw.mav.odometry_send(remote_acquisition,self.mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                    self.mavutil.mavlink.MAV_FRAME_BODY_FRD,x,0.,0.,[math.nan]*4,*([math.nan]*6),covariance,
                    [math.nan]*21,estimator_type=self.mavutil.mavlink.MAV_ESTIMATOR_TYPE_VISION,quality=100)
                self.sends.append(dict(index=index,position_x=x,input_sample_us=remote_acquisition,
                    expected_native_acquisition_us=native_acquisition,declared_age_us=age,
                    last_native_attitude_us=current*1000,send_host_ns=now,
                    clock_sim_ns=self.guard.sim_ns,clock_observed_host_ns=self.guard.advance_host_ns,
                    replies_sent_before_probe=self.guard.reply_count))
        return message

    def close(self):
        self.clock.close(self.output)
        self.raw.close()
        report=dict(case=self.case,synthetic_timestamp_probes=self.sends,
            timesync_replies=self.replies,timesync_requests_received=self.requests,
            timesync_responses_sent=len(self.replies),skipped=dict(self.skipped),command_acks=self.acks,
            unarmed_heartbeats=self.heartbeats,arming_commands_sent=0,offboard_commands_sent=0,
            probe_start_sim_ms=self.probe_start_ms,guard_state=self.guard.state,first_fault=self.guard.first_fault,
            injection=self.injection,clock_reader_errors=self.clock.errors,
            clock_reader_exit_code=self.clock.process.returncode,native_convergence_proven_live=False)
        (self.output/"wire-sends.json").write_text(json.dumps(report,indent=2)+"\n")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build",type=Path,required=True)
    parser.add_argument("--models",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--case",choices=("clean","clock_silence"),required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    os.environ["MAVLINK20"]="1"
    os.environ.pop("INSPECTION_RELAY_DELAY",None)
    from pymavlink import mavutil
    assert mavutil.mavlink20()
    if subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==0: raise RuntimeError("PX4 already running")
    if subprocess.check_output(["ss","-H","-lun","sport = :14550"],text=True).strip(): raise RuntimeError("UDP 14550 in use")
    args.output.mkdir(parents=True,exist_ok=False)
    (args.output/"declared-protocol.json").write_text(json.dumps(dict(PROTOCOL,case=args.case),indent=2)+"\n")
    production=json.loads(Path("output/gazebo/lidar-east-wall-combined-verification-2026-11-28/source-hashes.json").read_text())
    assert len(production)==32 and all(sha(Path(p))==h for p,h in production.items())
    sources=[Path(__file__),Path("gazebo/simulator_clock_sync.py"),Path("gazebo/capture_odometry_timestamp_contract.py"),
        Path("gazebo/capture_imu_delivery.py"),Path("gazebo/check_imu_ground.py")]
    hashes={str(p):sha(p) for p in sources}
    (args.output/"source-hashes.json").write_text(json.dumps(hashes,indent=2)+"\n")
    for p in sources:
        target=args.output/"source-at-capture"/p.name
        target.parent.mkdir(exist_ok=True)
        shutil.copyfile(p,target)
    binary=(args.build/"bin/px4").resolve()
    metadata=json.loads((args.build/"build-metadata.json").read_text())
    assert sha(binary)==metadata["candidate_binary_sha256"]
    def connect(endpoint,**kwargs):
        if endpoint!="udpin:127.0.0.1:14550": raise ValueError("owned local SITL only")
        return SyncGroundLink(mavutil.mavlink_connection(endpoint,**kwargs),args.output/"capture",mavutil,args.case)
    original=harness.TOPICS
    try:
        harness.TOPICS=original+("vehicle_visual_odometry","timesync_status")
        harness.trial((args.output/"capture").resolve(),args.px4.resolve(),args.models.resolve(),36,0,
            binary=binary,pause_schedule=[],runtime_etc=(args.build/"runtime/etc").resolve(),capture_tail_s=1,
            link_factory=connect)
    finally: harness.TOPICS=original
    assert all(sha(Path(p))==h for p,h in hashes.items())


if __name__=="__main__": main()
