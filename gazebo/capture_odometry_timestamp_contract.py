"""Unarmed local-SITL wire timestamp test; synthetic probes are not LiDAR poses."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo import capture_imu_delivery as harness


PROTOCOL=dict(simulation_only=True,arming_allowed=False,offboard_allowed=False,
    hardware_endpoint_allowed=False,synthetic_positions_not_navigation_validation=True,
    duration_sim_s=16,probe_begin_after_sim_s=4,stop_sending_after_sim_s=16,flush_tail_sim_s=1,
    input_sample_ages_us=[0,40000,80000],
    maximum_unarmed_heartbeat_age_wall_s=1.5,timesync_responses_enabled=False,
    expected_native_behavior="receive-time fallback while time synchronization is unconverged",
    coverage_flight=False,coverage_denominator=1788)


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def probe_sample_us(attitude_ms,index):
    stamp=int(attitude_ms)*1000-PROTOCOL["input_sample_ages_us"][index%3]
    if stamp<=0: raise ValueError("probe has no valid positive acquisition timestamp")
    return stamp


class GroundMav:
    def __init__(self,raw): self.raw=raw

    def heartbeat_send(self,*args,**kwargs): return self.raw.heartbeat_send(*args,**kwargs)

    def command_long_send(self,*args,**kwargs):
        if args[2]!=511: raise RuntimeError("ground timestamp probe permits only message-interval requests")
        return self.raw.command_long_send(*args,**kwargs)


class GroundLink:
    def __init__(self,raw,output,mavutil):
        self.raw=raw
        self.mav=GroundMav(raw.mav)
        self.output=output
        self.mavutil=mavutil
        self.first_ms=None
        self.heartbeat_host=None
        self.heartbeats=0
        self.timesync_requests=0
        self.sends=[]

    def recv_match(self,**kwargs):
        message=self.raw.recv_match(**kwargs)
        if message is None or (message.get_srcSystem(),message.get_srcComponent())!=(1,1): return message
        kind=message.get_type()
        if kind=="HEARTBEAT":
            if message.base_mode & 128: raise RuntimeError("timestamp probe observed unexpected arming")
            self.heartbeat_host=time.monotonic()
            self.heartbeats+=1
        elif kind=="TIMESYNC" and message.tc1==0:
            self.timesync_requests+=1
            # Reproduce the existing adapter: do not claim a synchronized clock.
        elif kind=="ATTITUDE_QUATERNION":
            now_ms=int(message.time_boot_ms)
            if self.first_ms is None: self.first_ms=now_ms
            if (4000<=now_ms-self.first_ms<16000 and self.heartbeat_host is not None
                    and time.monotonic()-self.heartbeat_host<=1.5):
                index=len(self.sends)
                stamp=probe_sample_us(now_ms,index)
                # A small unique scalar tags the packet for exact ULog matching.
                x=(index+1)/10000
                covariance=[math.nan]*21
                for axis in (0,6,11): covariance[axis]=.03**2
                self.raw.mav.odometry_send(stamp,self.mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                    self.mavutil.mavlink.MAV_FRAME_BODY_FRD,x,0.,0.,[math.nan]*4,*([math.nan]*6),
                    covariance,[math.nan]*21,estimator_type=self.mavutil.mavlink.MAV_ESTIMATOR_TYPE_VISION,quality=100)
                self.sends.append(dict(index=index,position_x=x,input_sample_us=stamp,
                    last_native_attitude_us=now_ms*1000,declared_age_us=PROTOCOL["input_sample_ages_us"][index%3],
                    send_host_monotonic_ns=time.monotonic_ns()))
        return message

    def close(self):
        self.raw.close()
        (self.output/"wire-sends.json").write_text(json.dumps(dict(synthetic_timestamp_probes=self.sends,
            unarmed_heartbeats=self.heartbeats,timesync_requests_received=self.timesync_requests,
            timesync_responses_sent=0,arming_commands_sent=0,offboard_commands_sent=0),indent=2)+"\n")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build",type=Path,required=True)
    parser.add_argument("--models",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    os.environ["MAVLINK20"]="1"
    os.environ.pop("INSPECTION_RELAY_DELAY",None)
    from pymavlink import mavutil
    assert mavutil.mavlink20()
    if subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==0: raise RuntimeError("PX4 already running")
    if subprocess.check_output(["ss","-H","-lun","sport = :14550"],text=True).strip(): raise RuntimeError("UDP 14550 in use")
    args.output.mkdir(parents=True,exist_ok=False)
    (args.output/"declared-protocol.json").write_text(json.dumps(PROTOCOL,indent=2)+"\n")
    production=json.loads(Path("output/gazebo/lidar-east-wall-combined-verification-2026-11-28/source-hashes.json").read_text())
    assert len(production)==32 and all(sha(Path(p))==h for p,h in production.items())
    sources=[Path(__file__),Path("gazebo/capture_imu_delivery.py"),Path("gazebo/check_imu_ground.py")]
    hashes={str(p):sha(p) for p in sources}
    (args.output/"source-hashes.json").write_text(json.dumps(hashes,indent=2)+"\n")
    for p in sources:
        target=args.output/"source-at-capture"/p.name
        target.parent.mkdir(exist_ok=True)
        shutil.copyfile(p,target)
    metadata=json.loads((args.build/"build-metadata.json").read_text())
    binary=(args.build/"bin/px4").resolve()
    assert sha(binary)==metadata["candidate_binary_sha256"]
    def connect(endpoint,**kwargs):
        if endpoint!="udpin:127.0.0.1:14550": raise ValueError("only the owned local simulator endpoint is permitted")
        return GroundLink(mavutil.mavlink_connection(endpoint,**kwargs),args.output/"capture",mavutil)
    old_topics=harness.TOPICS
    try:
        harness.TOPICS=old_topics+("vehicle_visual_odometry","timesync_status")
        harness.trial((args.output/"capture").resolve(),args.px4.resolve(),args.models.resolve(),16,0,
            binary=binary,pause_schedule=[],runtime_etc=(args.build/"runtime/etc").resolve(),
            capture_tail_s=1,link_factory=connect)
    finally: harness.TOPICS=old_topics
    assert all(sha(Path(p))==h for p,h in hashes.items())


if __name__=="__main__": main()
