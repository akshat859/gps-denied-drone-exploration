"""Configure and build a separate PX4 tree with consistent IMU queue declarations."""
import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.build_imu_queue_variants import instrument_imu,instrument_ekf,replace_once
from gazebo.relay_trace_instrumentation import instrument_voted,instrument_sensors,add_unarmed_delay
from gazebo.supervisor_instrumentation import instrument_ekf_supervisor,instrument_voter_supervisor
from gazebo.clock_confirmation_instrumentation import instrument_clock_confirmation
from gazebo.pose_receiver_instrumentation import instrument_pose_receiver
from gazebo.logger_boundary_instrumentation import instrument_logger_boundaries
from gazebo.logger_final_topic_drain import add_final_topic_drain
from gazebo.pose_topic_preannounce import preannounce_pose_topic
from gazebo.native_imu_evidence_instrumentation import HEADER, HEADER_PATH, instrument_estimator, instrument_integrator, instrument_raw
from gazebo.heading_startup_candidate import MAG_CONTROL, add_heading_startup
from gazebo.landing_axis_sync_candidate import (
    AUTO_TASK, HEADER as SMOOTHING_HEADER, SMOOTHER, add_landing_axis_sync, add_landing_brake_target,
)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--relay-trace",action="store_true")
    parser.add_argument("--unarmed-relay-delay",action="store_true")
    parser.add_argument("--live-supervisor",action="store_true")
    parser.add_argument("--live-clock-confirmation",action="store_true")
    parser.add_argument("--pose-receiver-trace",action="store_true")
    parser.add_argument("--logger-boundary-trace",action="store_true")
    parser.add_argument("--pose-topic-preannounce",action="store_true")
    parser.add_argument("--logger-final-topic-drain",action="store_true")
    parser.add_argument("--crash-imu-evidence", action="store_true")
    parser.add_argument("--landing-xy-sync", action="store_true")
    parser.add_argument("--landing-brake-target", action="store_true")
    parser.add_argument("--heading-startup", action="store_true")
    args=parser.parse_args()
    if args.landing_brake_target and not args.landing_xy_sync:
        parser.error("--landing-brake-target requires --landing-xy-sync")
    if args.heading_startup and not args.landing_brake_target:
        parser.error("--heading-startup requires --landing-brake-target")
    if args.pose_topic_preannounce and not (args.pose_receiver_trace and args.logger_boundary_trace):
        parser.error("--pose-topic-preannounce requires the receiver and logger boundary traces")
    if args.logger_final_topic_drain and not args.logger_boundary_trace:
        parser.error("--logger-final-topic-drain requires --logger-boundary-trace")
    args.output=args.output.resolve()
    args.output.mkdir(parents=True,exist_ok=False)
    installed=args.px4.resolve()
    baseline_hash=sha(installed/"build/px4_sitl_default/bin/px4")
    scratch=Path(tempfile.mkdtemp(prefix="inspection-native-px4-"))
    source=scratch/"PX4-Autopilot"
    source.mkdir()
    metadata=dict(installed_px4=str(installed),isolated_px4=str(source),simulation_only=True,
        installed_px4_modified=False,installed_binary_sha256=baseline_hash,
        px4_commit=subprocess.check_output(["git","-C",str(installed),"rev-parse","HEAD"],text=True).strip())
    (args.output/"build-location.json").write_text(json.dumps(metadata,indent=2)+"\n")
    with (args.output/"copy.log").open("w") as log:
        subprocess.run(["rsync","-a","--exclude=/build/",
            "--exclude=/Tools/setup/xtensa-esp-elf-13.2.0_20240530-x86_64-linux-gnu.tar.xz",
            str(installed)+"/",str(source)+"/"],stdout=log,stderr=subprocess.STDOUT,check=True)
    changed=[]
    for relative,kind in (("src/modules/sensors/vehicle_imu/VehicleIMU.cpp","imu"),
                          ("src/modules/ekf2/EKF2.cpp","ekf"),("src/modules/sensors/sensors.cpp","sensors")):
        path=source/relative
        text=path.read_text()
        if kind=="imu":
            # Preserve symbolic queue bounds: the normal generator now supplies 64.
            text=instrument_imu(text,8,True)
            if args.crash_imu_evidence:
                text=instrument_integrator(text)
        elif kind=="ekf":
            text=instrument_ekf(text,True)
            if args.live_supervisor:
                text=instrument_ekf_supervisor(text)
            if args.crash_imu_evidence:
                text=instrument_estimator(text)
        else:
            anchor="\tperf_end(_loop_perf);\n}"
            text=replace_once(text,anchor,"    for (auto &sub : _vehicle_imu_sub) { if (sub.updated()) { ScheduleNow(); break; } }\n"+anchor)
        text=text.replace("<= 50000000","<= 90000000")
        if args.relay_trace and kind=="sensors":
            text=instrument_sensors(text)
        if args.unarmed_relay_delay and kind=="sensors":
            text=add_unarmed_delay(text)
        path.write_text(text)
        changed.append(relative)
    if args.crash_imu_evidence:
        relative="src/modules/simulation/gz_bridge/GZBridge.cpp"
        path=source/relative
        path.write_text(instrument_raw(path.read_text()))
        changed.append(relative)
        (source/HEADER_PATH).write_text(HEADER)
        metadata["crash_imu_evidence"]=True
    if args.relay_trace:
        relative="src/modules/sensors/voted_sensors_update.cpp"
        path=source/relative
        voted=instrument_voted(path.read_text())
        if args.live_supervisor:
            voted=instrument_voter_supervisor(voted)
        path.write_text(voted)
        changed.append(relative)
    metadata["relay_instrumentation_only"]=args.relay_trace
    metadata["unarmed_relay_delay_available"]=args.unarmed_relay_delay
    metadata["live_supervisor_transport"]=args.live_supervisor
    metadata["live_clock_confirmation"]=args.live_clock_confirmation
    metadata["pose_receiver_trace"]=args.pose_receiver_trace
    if args.live_clock_confirmation:
        relative="src/lib/timesync/Timesync.cpp"
        path=source/relative
        path.write_text(instrument_clock_confirmation(path.read_text()))
        changed.append(relative)
    if args.pose_receiver_trace:
        relative="src/modules/mavlink/mavlink_receiver.cpp"
        path=source/relative
        receiver=instrument_pose_receiver(path.read_text())
        if args.pose_topic_preannounce:
            receiver=preannounce_pose_topic(receiver)
            metadata["pose_topic_preannounce"]=True
        path.write_text(receiver)
        changed.append(relative)
    if args.logger_boundary_trace:
        relative="src/modules/logger/logger.cpp"
        path=source/relative
        logger=instrument_logger_boundaries(path.read_text())
        if args.logger_final_topic_drain:
            logger=add_final_topic_drain(logger)
            metadata["logger_final_topic_drain"]=True
        path.write_text(logger)
        changed.append(relative)
        metadata["logger_boundary_trace"]=True
    if args.landing_xy_sync:
        for relative in (SMOOTHING_HEADER, SMOOTHER, AUTO_TASK):
            path=source/relative
            candidate = add_landing_axis_sync(relative, path.read_text())
            if args.landing_brake_target and relative == AUTO_TASK:
                candidate = add_landing_brake_target(candidate)
            path.write_text(candidate)
            changed.append(relative)
        metadata["landing_xy_sync"]=True
        if args.landing_brake_target:
            metadata["landing_brake_target"]=True
    if args.heading_startup:
        path = source / MAG_CONTROL
        path.write_text(add_heading_startup(path.read_text()))
        changed.append(MAG_CONTROL)
        metadata["heading_startup"] = True
    for name in ("SensorAccel","SensorGyro","VehicleImu","SensorCombined"):
        relative=f"msg/{name}.msg"
        path=source/relative
        text=path.read_text()
        if "uint8 ORB_QUEUE_LENGTH = 8" in text:
            text=replace_once(text,"uint8 ORB_QUEUE_LENGTH = 8","uint8 ORB_QUEUE_LENGTH = 64")
        else:
            assert "ORB_QUEUE_LENGTH" not in text
            text+="\nuint8 ORB_QUEUE_LENGTH = 64\n"
        path.write_text(text)
        changed.append(relative)
    diff=subprocess.check_output(["git","-C",str(source),"diff","--",*changed],text=True)
    if args.crash_imu_evidence:
        extra=subprocess.run(["git","-C",str(source),"diff","--no-index","--","/dev/null",HEADER_PATH],
            capture_output=True,text=True)
        if extra.returncode != 1:
            raise RuntimeError("failed to archive the new IMU evidence header")
        diff+=extra.stdout
        changed.append(HEADER_PATH)
    (args.output/"candidate.patch").write_text(diff)
    metadata["changed_source_sha256"]={p:sha(source/p) for p in changed}
    build=source/"build/px4_sitl_default"
    configure=["cmake","-S",str(source),"-B",str(build),"-G","Ninja",
               "-DCONFIG=px4_sitl_default","-DCMAKE_BUILD_TYPE=RelWithDebInfo","-DEP_UPDATE_DISCONNECTED=ON"]
    print(json.dumps(dict(stage="configure",isolated_px4=str(source))),flush=True)
    with (args.output/"configure.log").open("w") as log:
        result=subprocess.run(configure,stdout=log,stderr=subprocess.STDOUT)
    metadata["configure_command"]=configure
    metadata["configure_returncode"]=result.returncode
    (args.output/"build-location.json").write_text(json.dumps(metadata,indent=2)+"\n")
    if result.returncode:
        raise RuntimeError("isolated CMake configure failed; see preserved configure.log")
    command=["cmake","--build",str(build),"--parallel","4"]
    print(json.dumps(dict(stage="compile",command=command)),flush=True)
    with (args.output/"build.log").open("w") as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT)
    metadata["build_command"]=command
    metadata["build_returncode"]=result.returncode
    if result.returncode==0:
        assert sha(installed/"build/px4_sitl_default/bin/px4")==baseline_hash
        assert all(sha(source/p)==h for p,h in metadata["changed_source_sha256"].items())
        metadata["candidate_binary_sha256"]=sha(build/"bin/px4")
        for topic in ("sensor_accel","sensor_gyro","vehicle_imu","sensor_combined"):
            assert "ORB_QUEUE_LENGTH = 64" in (build/f"uORB/topics/{topic}.h").read_text()
        shutil.copytree(build/"bin",args.output/"bin",symlinks=True)
        for relative in changed:
            target=args.output/"source"/relative
            target.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(source/relative,target)
        for topic in ("sensor_accel","sensor_gyro","vehicle_imu","sensor_combined"):
            target=args.output/"generated-topics"/f"{topic}.h"
            target.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(build/f"uORB/topics/{topic}.h",target)
        runtime_source=installed/"build/px4_sitl_default/etc"
        shutil.copytree(runtime_source,args.output/"runtime/etc",symlinks=False)
        metadata["runtime_startup_source"]=str(runtime_source)
    (args.output/"build-metadata.json").write_text(json.dumps(metadata,indent=2)+"\n")
    if result.returncode:
        raise RuntimeError("isolated PX4 build failed; see preserved build.log")
    print(json.dumps(dict(built=True,isolated_px4=str(source),binary_sha256=metadata["candidate_binary_sha256"])),flush=True)


if __name__=="__main__":
    main()
