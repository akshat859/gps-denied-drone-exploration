"""Run isolated instrumented PX4 queue variants unarmed, with identical pauses."""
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
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--variants",type=Path,required=True)
    parser.add_argument("--models",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    parser.add_argument("--labels",nargs="+",choices=("trace8","queue64","ordered64"),default=("trace8","queue64","ordered64"))
    parser.add_argument("--duration-s",type=float,default=60)
    args=parser.parse_args()
    if args.duration_s<60 or len(set(args.labels))!=len(args.labels):
        parser.error("use at least 60 simulation seconds and unique variant labels")
    if subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==0:
        raise RuntimeError("an existing PX4 process is running")
    if subprocess.check_output(["ss","-H","-lun","sport = :14550"],text=True).strip():
        raise RuntimeError("UDP 14550 is already in use")
    args.output.mkdir(parents=True,exist_ok=False)
    source_files=(Path(__file__),Path(__file__).with_name("capture_imu_delivery.py"))
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files}
    (args.output/"harness-source-hashes.json").write_text(json.dumps(hashes,indent=2)+"\n")
    for label in args.labels:
        root=args.output/label
        root.mkdir()
        variant=args.variants/label
        metadata=json.loads((variant/"build-metadata.json").read_text())
        binary=(variant/"bin/px4").resolve()
        assert hashlib.sha256(binary.read_bytes()).hexdigest()==metadata["executable_sha256"]
        trial((root/"stall-120ms").resolve(),args.px4.resolve(),args.models.resolve(),args.duration_s,120,
              binary=binary,status_snapshots=True)
        assert all(hashlib.sha256(p.read_bytes()).hexdigest()==hashes[str(p)] for p in source_files)


if __name__=="__main__":
    main()
