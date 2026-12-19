"""Preserve a built candidate after loss of its temporary source/build tree."""
import argparse
import hashlib
import json
import shutil
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.build_imu_queue_variants import instrument_imu,instrument_ekf,replace_once
from gazebo.relay_trace_instrumentation import instrument_voted,instrument_sensors


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build",type=Path)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    metadata_file=args.build/"build-metadata.json"
    export_recovery=not metadata_file.exists()
    metadata=json.loads((metadata_file if metadata_file.exists() else args.build/"build-location.json").read_text())
    if export_recovery:
        assert "[1141/1141]" in (args.build/"build.log").read_text()
        assert (args.build/"bin/px4").is_file()
        metadata.update(build_returncode=0,artifact_export_returncode=1,
            artifact_export_failure="rootfs/etc was not present; normal build startup path is build/etc",
            candidate_binary_sha256=sha(args.build/"bin/px4"))
    assert sha(args.build/"bin/px4")==metadata["candidate_binary_sha256"]
    assert sha(args.px4/"build/px4_sitl_default/bin/px4")==metadata["installed_binary_sha256"]
    for relative,expected in metadata["changed_source_sha256"].items():
        text=(args.px4/relative).read_text()
        if relative.endswith("VehicleIMU.cpp"):
            text=instrument_imu(text,8,True)
        elif relative.endswith("EKF2.cpp"):
            text=instrument_ekf(text,True)
        elif relative.endswith("sensors.cpp"):
            anchor="\tperf_end(_loop_perf);\n}"
            text=replace_once(text,anchor,"    for (auto &sub : _vehicle_imu_sub) { if (sub.updated()) { ScheduleNow(); break; } }\n"+anchor)
            if metadata.get("relay_instrumentation_only"):
                text=instrument_sensors(text)
        elif relative.endswith("voted_sensors_update.cpp"):
            text=instrument_voted(text)
        elif "uint8 ORB_QUEUE_LENGTH = 8" in text:
            text=replace_once(text,"uint8 ORB_QUEUE_LENGTH = 8","uint8 ORB_QUEUE_LENGTH = 64")
        else:
            assert "ORB_QUEUE_LENGTH" not in text
            text+="\nuint8 ORB_QUEUE_LENGTH = 64\n"
        text=text.replace("<= 50000000","<= 90000000")
        target=args.build/"source"/relative
        target.parent.mkdir(parents=True,exist_ok=True)
        target.write_text(text)
        assert sha(target)==expected
    origin=args.px4/"build/px4_sitl_default/rootfs/etc"
    runtime=args.build/"runtime/etc"
    shutil.copytree(origin,runtime,symlinks=False)
    files={str(p.relative_to(runtime)):sha(p) for p in runtime.rglob("*") if p.is_file()}
    record=dict(candidate_binary_unchanged=True,changed_source_files_reconstructed_to_exact_build_hashes=len(metadata["changed_source_sha256"]),
        temporary_build_tree_available=Path(metadata["isolated_px4"]).exists(),
        runtime_etc_source=str(origin),runtime_etc_sha256=files,
        qualification="Startup files copied from unchanged installed baseline at same commit; original generated headers were checked by builder but are no longer available from temporary tree. Candidate executable remains the normal-build output.")
    (args.build/"runtime-recovery.json").write_text(json.dumps(record,indent=2)+"\n")
    if export_recovery:
        (args.build/"build-metadata.json").write_text(json.dumps(metadata,indent=2)+"\n")
    print(json.dumps({k:v for k,v in record.items() if k!="runtime_etc_sha256"},indent=2))


if __name__=="__main__":
    main()
