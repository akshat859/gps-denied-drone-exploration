"""Three owned unarmed SITL cases for the live diagnostic fault supervisor."""
import argparse
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.capture_imu_delivery import trial
from gazebo.live_supervisor_observer import LiveSupervisorObserver


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build",type=Path,required=True)
    parser.add_argument("--models",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    parser.add_argument("--cases",nargs="+",choices=("clean","native_fault","diagnostic_silence"),
                        default=("clean","native_fault","diagnostic_silence"))
    args=parser.parse_args()
    os.environ["MAVLINK20"]="1"
    from pymavlink import mavutil
    assert mavutil.mavlink20() and hasattr(mavutil.mavlink,"MAVLINK_MSG_ID_ODOMETRY")
    if subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==0:
        raise RuntimeError("an existing PX4 process is running")
    if subprocess.check_output(["ss","-H","-lun","sport = :14550"],text=True).strip():
        raise RuntimeError("UDP 14550 already in use")
    args.output.mkdir(parents=True,exist_ok=False)
    paths=[Path(__file__),*map(lambda name:Path(__file__).with_name(name),
        ("capture_imu_delivery.py","live_supervisor_observer.py","live_imu_supervisor.py","imu_integrity_monitor.py"))]
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    (args.output/"harness-source-hashes.json").write_text(json.dumps(hashes,indent=2)+"\n")
    snapshot=args.output/"source-at-capture"
    snapshot.mkdir()
    for path in paths: (snapshot/path.name).write_bytes(path.read_bytes())
    binary=(args.build/"bin/px4").resolve()
    metadata=json.loads((args.build/"build-metadata.json").read_text())
    assert hashlib.sha256(binary.read_bytes()).hexdigest()==metadata["candidate_binary_sha256"]
    for case in args.cases:
        duration=75 if case=="native_fault" else 55
        output=args.output/case
        observer=LiveSupervisorObserver(output,duration,suppress_at_s=30 if case=="diagnostic_silence" else None)
        trial(output.resolve(),args.px4.resolve(),args.models.resolve(),duration,0,binary=binary,
            status_snapshots=True,pause_schedule=[],runtime_etc=(args.build/"runtime/etc").resolve(),capture_tail_s=1,
            diagnostic_env={"INSPECTION_RELAY_DELAY":"1"} if case=="native_fault" else None,
            live_observer=observer)
        assert all(hashlib.sha256(p.read_bytes()).hexdigest()==hashes[str(p)] for p in paths)


if __name__=="__main__": main()
