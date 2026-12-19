"""Capture simulator and PX4 IMU timestamps while unarmed, with an owned-process stall."""
import argparse
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.check_imu_ground import stop

TOPICS=("sensor_accel","sensor_gyro","sensor_combined","vehicle_imu","vehicle_imu_status",
        "estimator_states","estimator_status","estimator_status_flags","vehicle_local_position",
        "vehicle_status","vehicle_land_detected")


def trial(output,px4,models,duration,stall_ms,*,binary=None,status_snapshots=False,pause_schedule=None,runtime_etc=None,capture_tail_s=0,diagnostic_env=None,live_observer=None,link_factory=None):
    from pymavlink import mavutil
    output.mkdir()
    world=Path("gazebo/worlds/partitioned_inspection.sdf").resolve()
    binary=binary or px4/"build/px4_sitl_default/bin/px4"
    metadata=dict(ground_only=True,arming_commands_sent=0,requested_sim_duration_s=duration,
                  requested_speed_factor=.5,requested_stall_wall_ms=stall_ms,
                  stall_after_sim_s=40,world_sha256=hashlib.sha256(world.read_bytes()).hexdigest(),
                  px4_binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),models=str(models),
                  process_inventory=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True))
    schedule=list(pause_schedule) if pause_schedule is not None else ([(40,stall_ms)] if stall_ms else [])
    metadata["pause_schedule_sim_s_wall_ms"]=schedule
    with TemporaryDirectory(prefix="inspection-imu-delivery-") as scratch_name:
        scratch=Path(scratch_name)
        work=scratch/"px4-sitl"
        work.mkdir()
        # A real private etc tree avoids writing through PX4's usual etc symlink.
        runtime_source=runtime_etc or px4/"build/px4_sitl_default/rootfs/etc"
        shutil.copytree(runtime_source,work/"etc",symlinks=False)
        metadata["runtime_etc_source"]=str(runtime_source)
        logging=work/"etc/logging"
        logging.mkdir(exist_ok=True)
        topic_file=logging/"logger_topics.txt"
        topic_file.write_text("".join(f"{name} 0 0\n" for name in TOPICS))
        shutil.copyfile(topic_file,output/"logger_topics.txt")
        env=dict(os.environ,GZ_PARTITION=f"inspection_imu_delivery_{os.getpid()}_{stall_ms:g}",
            PX4_GZ_STANDALONE="1",PX4_GZ_WORLD="partitioned_inspection",PX4_GZ_MODELS=str(models),
            PX4_SIM_MODEL="gz_x500_lidar_2d",PX4_SYS_AUTOSTART="4013",
            PX4_GZ_MODEL_POSE="8.65,6.10,0.2,0,0,0.78539816",PX4_SIM_SPEED_FACTOR="0.5",
            PX4_PARAM_EKF2_GPS_CTRL="0",PX4_PARAM_EKF2_EV_CTRL="3",PX4_PARAM_EKF2_HGT_REF="3",
            PX4_PARAM_EKF2_EVP_NOISE="0.03",PX4_PARAM_SDLOG_MODE="2",MAVLINK20="1",
            GZ_SIM_RESOURCE_PATH=f"{models}:{px4/'Tools/simulation/gz/models'}")
        if diagnostic_env:
            assert all(key.startswith("INSPECTION_") for key in diagnostic_env)
            env.update(diagnostic_env)
            metadata["diagnostic_environment"]=diagnostic_env
        imu_topic="/world/partitioned_inspection/model/x500_lidar_2d_0/link/base_link/sensor/imu_sensor/imu"
        processes=[]
        streams=[]
        link=None
        paused=False
        metadata.update(imu_topic=imu_topic,private_workdir=str(work),custom_logger_topics=TOPICS)
        def snapshot(label,sim_ms):
            if not status_snapshots:
                return
            records=metadata.setdefault("status_snapshots",[])
            for module in ("sensors","ekf2"):
                client=binary.parent/f"px4-{module}"
                result=subprocess.run([str(client),"status"],capture_output=True,text=True,timeout=5)
                records.append(dict(label=label,module=module,last_attitude_sim_ms=sim_ms,
                    host_monotonic=time.monotonic(),returncode=result.returncode,
                    stdout=result.stdout,stderr=result.stderr))
                if result.returncode:
                    raise RuntimeError(f"status query failed: {module}")
        try:
            commands=(
                ("gazebo",["gz","sim","-s","-r","--headless-rendering",str(world)],None),
                ("px4",[str(binary),"-d","-w",str(work),str(work/"etc")],str(px4/"build/px4_sitl_default/rootfs")),
                ("gazebo-imu",["gz","topic","-e","-t",imu_topic,"--json-output"],None),
                ("gazebo-clock",["gz","topic","-e","-t","/clock","--json-output"],None))
            for name,command,cwd in commands:
                stream=(scratch/f"{name}.log").open("w")
                streams.append(stream)
                piped=name=="px4" and live_observer is not None
                process=subprocess.Popen(command,cwd=cwd,env=env,stdout=subprocess.PIPE if piped else stream,
                    stderr=subprocess.STDOUT,start_new_session=True,text=piped,bufsize=1 if piped else -1)
                processes.append(process)
                metadata[f"{name}_pid"]=process.pid
                if piped:
                    live_observer.start(process.stdout,stream)
                    metadata["live_supervisor_session"]=live_observer.session_id
            connect=link_factory or mavutil.mavlink_connection
            link=connect("udpin:127.0.0.1:14550",source_system=255,source_component=190)
            if live_observer is not None and hasattr(live_observer,"bind_processes"):
                live_observer.bind_processes(processes)
            start_ms=None
            last_ms=None
            last_heartbeat=last_request=0
            heartbeats=0
            next_pause=0
            pending_snapshots=[]
            scoring_end_ms=None
            deadline=time.monotonic()+60+6*duration
            while time.monotonic()<deadline:
                now=time.monotonic()
                if any(p.poll() is not None for p in processes[:2]):
                    if live_observer is not None and hasattr(live_observer,"accept_expected_exit") and live_observer.accept_expected_exit(processes):
                        scoring_end_ms=last_ms
                        metadata["expected_owned_px4_exit"]=True
                        break
                    raise RuntimeError("owned simulator or PX4 exited early")
                if now-last_heartbeat>=.75:
                    link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,0)
                    last_heartbeat=now
                if now-last_request>=2:
                    link.mav.command_long_send(1,1,mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,0,
                        mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE_QUATERNION,100000,0,0,0,0,0)
                    if live_observer is not None:
                        live_observer.request_odometry(link,mavutil.mavlink)
                    last_request=now
                message=link.recv_match(blocking=True,timeout=.1)
                if message is None or (message.get_srcSystem(),message.get_srcComponent())!=(1,1):
                    if live_observer is not None:
                        live_observer.process_stop_requests(link,mavutil.mavlink,unarmed_heartbeat_verified=heartbeats>0)
                    continue
                if live_observer is not None and not getattr(live_observer,"background_message_delivery",False):
                    live_observer.on_message(message)
                if message.get_type()=="HEARTBEAT":
                    heartbeats+=1
                    if message.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                        raise RuntimeError("unexpected armed state during ground capture")
                if message.get_type()=="ATTITUDE_QUATERNION":
                    last_ms=message.time_boot_ms
                    if start_ms is None:
                        start_ms=last_ms
                    elapsed=(last_ms-start_ms)/1000
                    if live_observer is not None:
                        live_observer.on_sim_time(start_ms,last_ms)
                        live_observer.process_stop_requests(link,mavutil.mavlink,unarmed_heartbeat_verified=heartbeats>0)
                    if next_pause<len(schedule) and elapsed>=schedule[next_pause][0]:
                        pause_at,pause_wall_ms=schedule[next_pause]
                        suffix=f"_{next_pause+1}" if pause_schedule is not None else ""
                        snapshot("before_pause"+suffix,last_ms)
                        # Only the PX4 process started above is paused; Gazebo
                        # and both external timestamp recorders continue.
                        marker=dict(last_attitude_sim_ms=last_ms,host_monotonic_before=time.monotonic(),
                                    requested_pause_at_sim_s=pause_at,requested_stall_wall_ms=pause_wall_ms)
                        os.kill(processes[1].pid,signal.SIGSTOP)
                        paused=True
                        time.sleep(pause_wall_ms/1000)
                        os.kill(processes[1].pid,signal.SIGCONT)
                        paused=False
                        marker["host_monotonic_after"]=time.monotonic()
                        metadata.setdefault("stall_markers",[]).append(marker)
                        metadata.setdefault("stall_marker",marker)
                        pending_snapshots.append((pause_at+2,suffix))
                        next_pause+=1
                        print(json.dumps(dict(stall_ms=pause_wall_ms,injected_at_sim_elapsed_s=elapsed)),flush=True)
                    for due,suffix in list(pending_snapshots):
                        if elapsed>=due:
                            snapshot("after_pause"+suffix,last_ms)
                            pending_snapshots.remove((due,suffix))
                    if elapsed>=duration:
                        if scoring_end_ms is None:
                            scoring_end_ms=last_ms
                            snapshot("end",last_ms)
                        if last_ms-scoring_end_ms>=capture_tail_s*1000:
                            break
            else:
                raise RuntimeError("unarmed capture duration timeout")
            metadata.update(completed=True,first_sim_ms=start_ms,last_sim_ms=scoring_end_ms,
                capture_final_sim_ms=last_ms,capture_tail_sim_s=0 if metadata.get("expected_owned_px4_exit") else capture_tail_s,
                unarmed_heartbeats=heartbeats)
        except BaseException as error:
            metadata.update(completed=False,error=str(error))
            raise
        finally:
            if paused and len(processes)>1 and processes[1].poll() is None:
                os.kill(processes[1].pid,signal.SIGCONT)
            if link is not None:
                link.close()
            if len(processes)>1:
                stop(processes[1])
            for process in reversed(processes):
                stop(process)
            if live_observer is not None:
                try: live_observer.finish()
                except BaseException as error:
                    metadata.update(completed=False,observer_finish_error=repr(error))
            for stream in streams:
                stream.close()
            for path in scratch.glob("*.log"):
                shutil.copyfile(path,output/path.name)
            logs=list(work.glob("log/**/*.ulg"))
            metadata["ulog_files"]=[str(p.relative_to(work)) for p in logs]
            if len(logs)==1:
                shutil.copyfile(logs[0],output/"flight.ulg")
            metadata["exit_codes"]=[p.poll() for p in processes]
            (output/"capture-events.json").write_text(json.dumps(metadata,indent=2)+"\n")
            if "observer_finish_error" in metadata:
                raise RuntimeError("observer shutdown failed; raw captures and metadata were preserved")
        print(json.dumps(dict(stall_wall_ms=stall_ms,completed=True,output=str(output))),flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--models",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    parser.add_argument("--duration-s",type=float,default=80)
    parser.add_argument("--stall-ms",type=float,nargs="+",default=(0,120))
    args=parser.parse_args()
    if args.duration_s<60 or any(not 0<=s<=500 for s in args.stall_ms) or len(set(args.stall_ms))!=len(args.stall_ms):
        parser.error("use at least 60 simulation seconds and unique stalls of zero to 500 wall milliseconds")
    if subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==0:
        raise RuntimeError("an existing PX4 process is running")
    if subprocess.check_output(["ss","-H","-lun","sport = :14550"],text=True).strip():
        raise RuntimeError("UDP 14550 is already in use")
    args.output.mkdir(parents=True,exist_ok=False)
    for stall in args.stall_ms:
        trial(args.output.resolve()/f"stall-{stall:g}ms",args.px4.resolve(),args.models.resolve(),args.duration_s,stall)
