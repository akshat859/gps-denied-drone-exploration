"""Build an isolated probe against already built PX4 EKF libraries, without edits."""
import argparse
import hashlib
import json
import shlex
import subprocess
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--source",type=Path,default=Path("gazebo/native_imu_timing_probe.cpp"))
    parser.add_argument("--extra-library",type=Path,action="append",default=[])
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    source=args.source.resolve()
    build=args.px4/"build/px4_sitl_default"
    entries=json.loads((build/"compile_commands.json").read_text())
    entry=next(e for e in entries if e["file"].endswith("/EKF/estimator_interface.cpp"))
    original=shlex.split(entry["command"])
    flags=[]
    skip=False
    for token in original[1:]:
        if skip:
            skip=False
            continue
        if token=="-o":
            skip=True
        elif token not in ("-c",entry["file"]):
            flags.append(token)
    libraries=[build/"src/modules/ekf2/EKF/libecl_EKF.a",
               build/"src/modules/ekf2/EKF/bias_estimator/libbias_estimator.a",
               build/"src/modules/ekf2/EKF/output_predictor/liboutput_predictor.a",
               build/"src/modules/ekf2/EKF/yaw_estimator/libyaw_estimator.a",
               build/"src/lib/geo/libgeo.a",build/"src/lib/lat_lon_alt/liblat_lon_alt.a",
               build/"src/lib/world_magnetic_model/libworld_magnetic_model.a"]
    libraries.extend(args.extra_library)
    executable=(args.output/"native-imu-probe").resolve()
    command=[original[0],*flags,str(source),"-o",str(executable),"-Wl,--gc-sections", "-Wl,--start-group",
             *map(str,libraries),"-Wl,--end-group","-lm","-lpthread"]
    result=subprocess.run(command,cwd=entry["directory"],capture_output=True,text=True)
    (args.output/"build.log").write_text(result.stdout+result.stderr)
    (args.output/"build-command.json").write_text(json.dumps(command,indent=2)+"\n")
    if result.returncode:
        print(result.stderr[-8000:])
        raise SystemExit(result.returncode)
    metadata=dict(offline_only=True,no_vehicle_io=True,installed_px4_modified=False,
                  px4_commit=subprocess.check_output(["git","-C",str(args.px4),"rev-parse","HEAD"],text=True).strip(),
                  probe_source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                  executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest(),
                  libraries={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in libraries})
    (args.output/"build-metadata.json").write_text(json.dumps(metadata,indent=2)+"\n")
    print(json.dumps(dict(built=str(executable),installed_px4_modified=False)))


if __name__=="__main__":
    main()
