"""Compare IMU delivery at two simulator speeds without arming the aircraft."""
import argparse
import hashlib
import json
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path


def stop(process):
    if process is None or process.poll() is not None:
        return
    for sig, timeout in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        if process.poll() is not None:
            break
        os.killpg(process.pid, sig)
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            pass


def trial(root, factor, duration, px4, models):
    from pymavlink import mavutil
    output = root / f"factor-{factor:g}"
    output.mkdir()
    workdir = output / "px4-sitl"
    workdir.mkdir()
    world = Path("gazebo/worlds/partitioned_inspection.sdf").resolve()
    env = dict(os.environ, GZ_PARTITION=f"inspection_imu_ground_{os.getpid()}_{factor:g}",
               PX4_GZ_STANDALONE="1", PX4_GZ_WORLD="partitioned_inspection",
               PX4_GZ_MODELS=str(models), PX4_SIM_MODEL="gz_x500_lidar_2d", PX4_SYS_AUTOSTART="4013",
               PX4_GZ_MODEL_POSE="8.65,6.10,0.2,0,0,0.78539816", PX4_SIM_SPEED_FACTOR=str(factor),
               PX4_PARAM_EKF2_GPS_CTRL="0", PX4_PARAM_EKF2_EV_CTRL="3", PX4_PARAM_EKF2_HGT_REF="3",
               PX4_PARAM_EKF2_EVP_NOISE="0.03", PX4_PARAM_SDLOG_MODE="2", MAVLINK20="1",
               GZ_SIM_RESOURCE_PATH=f"{models}:{px4 / 'Tools/simulation/gz/models'}")
    metadata = dict(ground_only=True, arming_commands_sent=0, requested_speed_factor=factor,
                    requested_sim_duration_s=duration, world_sha256=hashlib.sha256(world.read_bytes()).hexdigest(),
                    models=str(models), px4_workdir=str(workdir),
                    background_processes=subprocess.check_output(["ps", "-eo", "pid,comm,args"], text=True))
    processes, streams, link = [], [], None
    try:
        for name, command, cwd in (
            ("gazebo", ["gz", "sim", "-s", "-r", "--headless-rendering", str(world)], None),
            ("px4", [str(px4 / "build/px4_sitl_default/bin/px4"), "-d", "-w", str(workdir),
                     str(px4 / "build/px4_sitl_default/rootfs/etc")], str(px4 / "build/px4_sitl_default/rootfs")),
            ("stats", ["gz", "topic", "-e", "-t", "/world/partitioned_inspection/stats", "--json-output"], None)):
            stream = (output / f"{name}.log").open("w")
            streams.append(stream)
            process = subprocess.Popen(command, cwd=cwd, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            processes.append(process)
            metadata[f"{name}_pid"] = process.pid
        link = mavutil.mavlink_connection("udpin:127.0.0.1:14550", source_system=255, source_component=190)
        deadline = time.monotonic() + 60 + 3 * duration / factor
        start_ms = last_ms = None
        last_heartbeat = last_request = 0
        heartbeats = 0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if processes[0].poll() is not None or processes[1].poll() is not None:
                raise RuntimeError("simulator or PX4 exited before ground timing capture finished")
            if now - last_heartbeat >= .75:
                link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_heartbeat = now
            if now - last_request >= 2:
                link.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                           mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE_QUATERNION, 100_000, 0, 0, 0, 0, 0)
                last_request = now
            message = link.recv_match(blocking=True, timeout=.1)
            if message is None or (message.get_srcSystem(), message.get_srcComponent()) != (1, 1):
                continue
            if message.get_type() == "HEARTBEAT":
                heartbeats += 1
                if message.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                    raise RuntimeError("ground timing experiment unexpectedly observed an armed vehicle")
            if message.get_type() == "ATTITUDE_QUATERNION":
                last_ms = message.time_boot_ms
                if start_ms is None:
                    start_ms = last_ms
                if last_ms - start_ms >= duration * 1000:
                    break
        else:
            raise RuntimeError("ground timing experiment did not capture the requested simulation duration")
        metadata.update(first_sim_ms=start_ms, last_sim_ms=last_ms, unarmed_heartbeats=heartbeats,
                        completed=True)
    except BaseException as error:
        metadata.update(completed=False, error=str(error))
        raise
    finally:
        if link is not None:
            link.close()
        # Close PX4's ULog before stopping the owned simulator and statistics reader.
        if len(processes) > 1:
            stop(processes[1])
        for process in reversed(processes):
            stop(process)
        for stream in streams:
            stream.close()
        logs = sorted(workdir.glob("log/**/*.ulg"))
        metadata["ulog_files"] = [str(p.relative_to(output)) for p in logs]
        if len(logs) == 1:
            shutil.copyfile(logs[0], output / "flight.ulg")
        metadata["exit_codes"] = [process.poll() for process in processes]
        (output / "ground-events.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(json.dumps(dict(factor=factor, completed=True, first_sim_ms=start_ms, last_sim_ms=last_ms)), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--px4", type=Path, default=Path.home() / "PX4-Autopilot")
    parser.add_argument("--duration-s", type=float, default=120)
    parser.add_argument("--factors", type=float, nargs="+", choices=(.5, 1.0), default=(1.0, .5))
    args = parser.parse_args()
    if args.duration_s <= 0:
        parser.error("duration must be positive")
    if len(set(args.factors)) != len(args.factors):
        parser.error("each speed factor must have its own capture")
    if subprocess.run(["pgrep", "-x", "px4"], stdout=subprocess.DEVNULL).returncode == 0:
        raise RuntimeError("an existing PX4 process is running")
    if subprocess.check_output(["ss", "-H", "-lun", "sport = :14550"], text=True).strip():
        raise RuntimeError("UDP 14550 is already in use")
    args.output.mkdir(parents=True, exist_ok=False)
    for factor in args.factors:
        trial(args.output.resolve(), factor, args.duration_s, args.px4.resolve(), args.models.resolve())


if __name__ == "__main__":
    main()
