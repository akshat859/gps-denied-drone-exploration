"""Unarmed qualification of native confirmation and experimental command gates."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import subprocess

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo import capture_imu_delivery as harness
from gazebo.native_clock_transport import NativeClockObserver,ClockCommandTransport,WireRaw
from gazebo.supervised_offboard import SupervisedHover


PROTOCOL=dict(simulation_only=True,arming_allowed=False,offboard_mode_requested=False,
    case_duration_sim_s=40,warmup_sim_s=20,native_confirmation_required=True,
    native_confirmed_minimum_sequence=500,native_clock_offset_us=-5000000,
    offset_error_limit_us=8000,native_delivery_age_wall_ms=100,native_silence_wall_ms=250,
    native_diagnostic_suppression_wall_ms=450,fault_after_open_sim_s=3,
    fault_detection_to_land_api_limit_wall_ms=50,land_api_to_ack_limit_wall_ms=500,
    maximum_clock_silence_observation_wall_ms=270,
    synthetic_acquisition_lag_us=4000,synthetic_extra_ages_us=[0,40000,80000],
    measurement_max_age_sim_ms=180,mission_messages_after_inhibition_allowed=0,
    coverage_flight=False,coverage_denominator=1788,flight_response_qualified=False)


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build",type=Path,required=True)
    parser.add_argument("--models",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--case",choices=("clean","native_confirmation_silence","clock_reader_restart"),required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    os.environ["MAVLINK20"]="1"
    os.environ.pop("INSPECTION_RELAY_DELAY",None)
    from pymavlink import mavutil
    assert mavutil.mavlink20()
    if subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==0: raise RuntimeError("PX4 already running")
    if subprocess.check_output(["ss","-H","-lun","sport = :14550"],text=True).strip(): raise RuntimeError("UDP 14550 in use")
    args.output.mkdir(parents=True,exist_ok=False)
    production=json.loads(Path("output/gazebo/lidar-east-wall-combined-verification-2026-11-28/source-hashes.json").read_text())
    assert len(production)==32 and all(sha(Path(p))==h for p,h in production.items())
    (args.output/"declared-protocol.json").write_text(json.dumps(dict(PROTOCOL,case=args.case),indent=2)+"\n")
    sources=list(map(Path,production))+[Path("gazebo")/name for name in (
        "capture_native_clock_gate.py","native_clock_transport.py","native_clock_gate.py","simulator_clock_sync.py",
        "capture_imu_delivery.py","check_imu_ground.py","supervised_offboard.py","live_supervisor_observer.py",
        "live_imu_supervisor.py","imu_integrity_monitor.py","async_audit_writer.py")]
    sources=list(dict.fromkeys(sources))
    hashes={str(p):sha(p) for p in sources}
    (args.output/"source-hashes.json").write_text(json.dumps(hashes,indent=2)+"\n")
    for p in sources:
        target=args.output/"source-at-capture"/p
        target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes(p.read_bytes())
    binary=(args.build/"bin/px4").resolve()
    metadata=json.loads((args.build/"build-metadata.json").read_text())
    assert metadata["live_clock_confirmation"] and sha(binary)==metadata["candidate_binary_sha256"]
    observer=NativeClockObserver(args.output/"capture",args.case)
    def connect(endpoint,**kwargs):
        if endpoint!="udpin:127.0.0.1:14550": raise ValueError("owned local SITL only")
        raw=mavutil.mavlink_connection(endpoint,**kwargs)
        transport=ClockCommandTransport(WireRaw(raw,observer),args.output/"capture",observer)
        observer.transport=transport
        observer.controller=SupervisedHover(mavutil,transport,args.output/"capture")
        observer.controller.feed=False
        return transport
    original_topics=harness.TOPICS
    try:
        harness.TOPICS=original_topics+("vehicle_visual_odometry","timesync_status")
        harness.trial((args.output/"capture").resolve(),args.px4.resolve(),args.models.resolve(),40,0,binary=binary,
            pause_schedule=[],runtime_etc=(args.build/"runtime/etc").resolve(),capture_tail_s=1,
            live_observer=observer,link_factory=connect)
    finally: harness.TOPICS=original_topics
    assert all(sha(Path(p))==h for p,h in hashes.items())


if __name__=="__main__": main()
