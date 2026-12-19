"""Compare repeated owned-process pauses in two separate unarmed simulator runs."""
import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.capture_imu_delivery import trial


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate-px4",type=Path,required=True)
    parser.add_argument("--candidate-binary",type=Path)
    parser.add_argument("--candidate-runtime-etc",type=Path)
    parser.add_argument("--baseline-binary",type=Path,required=True)
    parser.add_argument("--models",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--installed-px4",type=Path,default=Path.home()/"PX4-Autopilot")
    parser.add_argument("--labels",nargs="+",choices=("baseline8","ordered64"),default=("baseline8","ordered64"))
    parser.add_argument("--capture-tail-s",type=float,default=0)
    parser.add_argument("--relay-delay",action="store_true")
    args=parser.parse_args()
    if not 0<=args.capture_tail_s<=5:
        parser.error("capture tail must be between zero and five simulation seconds")
    if subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==0:
        raise RuntimeError("an existing PX4 process is running")
    if subprocess.check_output(["ss","-H","-lun","sport = :14550"],text=True).strip():
        raise RuntimeError("UDP 14550 already in use")
    args.output.mkdir(parents=True,exist_ok=False)
    schedule=[(40,40),(45,80),(50,120),(55,160),(60,200)]
    sources=[Path(__file__),Path(__file__).with_name("capture_imu_delivery.py")]
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    (args.output/"harness-source-hashes.json").write_text(json.dumps(hashes,indent=2)+"\n")
    for label,px4,binary in (("baseline8",args.installed_px4,args.baseline_binary),
        ("ordered64",args.candidate_px4,args.candidate_binary or args.candidate_px4/"build/px4_sitl_default/bin/px4")):
        if label not in args.labels:
            continue
        trial((args.output/label).resolve(),px4.resolve(),args.models.resolve(),80,0,
              binary=binary.resolve(),status_snapshots=True,pause_schedule=schedule,
              runtime_etc=args.candidate_runtime_etc if label=="ordered64" else None,
              capture_tail_s=args.capture_tail_s,
              diagnostic_env={"INSPECTION_RELAY_DELAY":"1"} if args.relay_delay and label=="ordered64" else None)
        assert all(hashlib.sha256(p.read_bytes()).hexdigest()==hashes[str(p)] for p in sources)


if __name__=="__main__":
    main()
