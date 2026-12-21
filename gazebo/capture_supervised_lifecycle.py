"""Owned local PX4/Gazebo lifecycle experiment; never connects to hardware."""
import argparse
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.check_imu_ground import stop
from gazebo.capture_imu_delivery import TOPICS
from gazebo.supervised_lifecycle import LifecycleObserver,LifecycleTransport,LifecycleHover,host_ns
from gazebo.supervised_offboard import SupervisionAbort


PROTOCOL=dict(simulation_only=True,hardware_endpoint_allowed=False,allow_sitl_arming=True,
    warmup_sim_s=20,hover_height_m=1.25,clean_hold_sim_s=8,fault_prefault_hold_sim_s=4,
    diagnostic_silence_wall_ms=450,input_silence_wall_ms=250,max_diagnostic_delivery_wall_ms=100,
    fault_detection_to_land_api_limit_wall_ms=50,land_api_to_accepted_ack_limit_wall_ms=500,
    land_command_to_auto_land_limit_sim_s=1,landing_to_disarm_limit_wall_s=35,
    mission_timeout_wall_s=300,extra_clearance_minimum_m=.150,path_and_pose_error_limit_m=.150,
    airframe_radius_m=.50,tracking_reserve_m=.15,mapped_envelope_m=.65,
    estimator_resets_after_activation_allowed=0,mission_writes_after_inhibition_allowed=0,
    independent_reset_stream_required_before_arming=True,independent_reset_stream_freshness_wall_ms=250,
    independent_reset_stream_silence_wall_ms=250,
    expected_diagnostic_silence_first_faults=["input_silence","voter_silence"],
    gps_aiding_allowed=False,minimum_required_hover_samples=50,
    scored_clearance_scope="settled hover before normal landing or injected fault; floor-contact approach is reported separately",
    moving_segment_clearance_qualified=False,coverage_flight=False,coverage_denominator=1788)


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def validated_response_parameters(overrides):
    overrides=dict(overrides or {})
    if overrides and overrides!={"MPC_XY_VEL_P_ACC":3.6}:
        raise ValueError("only the declared local-simulator horizontal-response candidate is supported")
    return overrides


def validated_logger_topics(topics):
    topics=tuple(topics)
    if topics not in ((),("vehicle_local_position_setpoint","vehicle_attitude_setpoint"),("timesync_status",)):
        raise ValueError("unsupported diagnostic logger topic selection")
    return topics


def raw_logger_startup(original):
    token = b'set LOGGER_ARGS "-p ekf2_timestamps"'
    if original.count(token) != 1:
        raise ValueError("Unexpected simulator logger startup")
    return original.replace(token, b'set LOGGER_ARGS "-p sensor_accel"')


def wait_for_simulated_imu(original):
    """Start the SITL MAVLink peer only after PX4 has nonzero sensor time."""
    marker = b'\n. px4-rc.mavlink\n'
    if original.count(marker) != 1:
        raise ValueError("Unexpected MAVLink startup")
    wait = b"""
imu_checks=0
until grep -Eq 'SUPERVISOR,P,[0-9]+,[1-9][0-9]*,4000,4000,' "$INSPECTION_STARTUP_LOG"; do
    imu_checks=$((imu_checks + 1))
    if [ "$imu_checks" -ge 150 ]; then
        echo "No timed sensor_combined packet before MAVLink"
        exit 1
    fi
    sleep 0.1
done
echo "Simulated IMU ready before MAVLink"
"""
    return original.replace(marker, wait + marker)


def verify_clean_reference(directory,hashes,configuration,protocol=None):
    qualification=json.loads((directory/"qualification.json").read_text())
    if not qualification["qualification_passed"] or qualification["case"]!="clean":
        raise RuntimeError("fault case requires a passing clean lifecycle score")
    if not qualification["checks"].get("independent_reset_stream_received",False):
        raise RuntimeError("fault case requires independently observed estimator reset counters")
    if json.loads((directory/"source-hashes.json").read_text())!=hashes:
        raise RuntimeError("clean and fault source configurations differ")
    previous=json.loads((directory/"capture-events.json").read_text())
    if any(previous.get(k)!=v for k,v in configuration.items()):
        raise RuntimeError("clean and fault binary, world or sensor configurations differ")
    if json.loads((directory/"declared-protocol.json").read_text())!=(protocol or PROTOCOL):
        raise RuntimeError("clean and fault protocols differ")


def main(*,protocol=None,controller_type=LifecycleHover,additional_sources=(),movement=False,parameter_overrides=None,additional_logger_topics=(),observer_factory=None,transport_factory=None,cases=("clean","diagnostic_silence"),coverage_leg=None,coverage_preflight=None):
    trial_protocol=protocol or PROTOCOL
    overrides=validated_response_parameters(parameter_overrides)
    extra_topics=validated_logger_topics(additional_logger_topics)
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build",type=Path,required=True)
    parser.add_argument("--models",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--case",choices=cases,required=True)
    parser.add_argument("--qualified-clean",type=Path)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    if getattr(observer_factory, 'async_console', False):
        parser.add_argument("--defer-full-collection", action="store_true")
        parser.add_argument("--native-clock-reader", type=Path)
        parser.add_argument("--raw-logger-poll", action="store_true")
        parser.add_argument("--wait-for-simulated-imu", action="store_true")
        if movement or coverage_leg:
            parser.add_argument("--dual-supervisor", action="store_true")
    if movement and getattr(observer_factory, 'async_console', False) and not coverage_leg:
        parser.add_argument("--partition-simulator-cpus", action="store_true")
    if coverage_leg:
        parser.add_argument("--brake-capture", type=Path, required=True)
        parser.add_argument("--brake-audit", type=Path, required=True)
        parser.add_argument("--map-replay", type=Path, required=True)
        parser.add_argument("--heading-audit", type=Path, required=True)
        placement = parser.add_mutually_exclusive_group()
        placement.add_argument("--partition-simulator-cpus", action="store_true")
        placement.add_argument("--isolate-bulk-capture", action="store_true")
        parser.add_argument("--measure-interpreter-timing", action="store_true")
        parser.add_argument("--native-mapping-geometry", type=Path)
        parser.add_argument("--rear-seam", action="store_true")
        parser.add_argument("--shared-verification", action="store_true")
        parser.add_argument("--measure-udp-arrival", action="store_true")
    args=parser.parse_args()
    os.environ["MAVLINK20"]="1"
    from pymavlink import mavutil
    assert mavutil.mavlink20()
    if subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==0: raise RuntimeError("PX4 already running")
    if subprocess.check_output(["ss","-H","-lun","sport = :14550"],text=True).strip(): raise RuntimeError("UDP 14550 in use")
    production=json.loads(Path("output/gazebo/lidar-east-wall-combined-verification-2026-11-28/source-hashes.json").read_text())
    assert len(production)==32 and all(sha(Path(p))==h for p,h in production.items())
    sources=[Path(p) for p in production]
    sources += [Path("gazebo")/p for p in ("capture_supervised_lifecycle.py","supervised_lifecycle.py","supervised_offboard.py",
        "live_supervisor_observer.py","live_imu_supervisor.py","async_audit_writer.py","imu_integrity_monitor.py")]
    sources += list(map(Path,additional_sources))
    if coverage_leg and args.shared_verification:
        if not args.rear_seam:
            parser.error('Shared verification requires the rear seam worker and its replay')
        sources.append(Path('gazebo/shared_verification.py'))
    if getattr(args, 'dual_supervisor', False):
        sources.append(Path('gazebo/sample_supervisor_schedule.py'))
        sources.append(Path('gazebo/udp_arrival_probe.py'))
    sources=list(dict.fromkeys(sources))
    hashes={str(p):sha(p) for p in sources}
    build=args.build.resolve()
    metadata=json.loads((build/"build-metadata.json").read_text())
    binary=build/"bin/px4"
    assert sha(binary)==metadata["candidate_binary_sha256"]
    world=Path("gazebo/worlds/partitioned_inspection.sdf").resolve()
    configuration=dict(px4_binary_sha256=sha(binary),world_sha256=sha(world),
        model_files_sha256={p.relative_to(args.models).as_posix():sha(p) for p in args.models.rglob("*") if p.is_file()},
        parameter_overrides=overrides)
    if extra_topics: configuration["additional_logger_topics"]=list(extra_topics)
    if getattr(observer_factory, 'async_console', False):
        configuration['async_px4_console'] = True
    reader_path = getattr(args, 'native_clock_reader', None)
    if reader_path is not None:
        reader_path = reader_path.resolve(strict=True)
        if not reader_path.is_file() or not os.access(reader_path, os.X_OK):
            parser.error('The native clock reader must be an executable file')
        configuration['native_clock_reader_sha256'] = sha(reader_path)
    collection_thresholds = None
    if getattr(args, 'defer_full_collection', False):
        from gazebo.interpreter_timing import deferred_full_collection_thresholds
        collection_thresholds = deferred_full_collection_thresholds()
        configuration['interpreter_collection_thresholds'] = list(collection_thresholds)
        configuration['interpreter_timing_source_sha256'] = sha(Path('gazebo/interpreter_timing.py'))
    startup = None
    if getattr(args, 'raw_logger_poll', False):
        startup = raw_logger_startup((build/'runtime/etc/init.d-posix/rcS').read_bytes())
        configuration.update(logger_poll_topic='sensor_accel',
                             private_startup_sha256=hashlib.sha256(startup).hexdigest())
    if getattr(args, 'wait_for_simulated_imu', False):
        if startup is None:
            parser.error('IMU startup wait requires private raw logger startup')
        startup = wait_for_simulated_imu(startup)
        configuration.update(wait_for_simulated_imu=True,
                             private_startup_sha256=hashlib.sha256(startup).hexdigest())
    cpu_partition = None
    dual = getattr(args, 'dual_supervisor', False)
    if dual:
        configuration['udp_arrival_probe_enabled'] = True
    if dual and (startup is None or reader_path is None or getattr(args,'isolate_bulk_capture',False)):
        parser.error('Dual supervision requires raw logger polling, native clock and both PX4 CPUs')
    if dual or getattr(args, 'partition_simulator_cpus', False) or getattr(args, 'isolate_bulk_capture', False):
        from gazebo.coverage_cpu_partition import coverage_cpu_partition, place_capture_commands
        cpu_partition = coverage_cpu_partition(os.sched_getaffinity(0), isolate_bulk=getattr(args,'isolate_bulk_capture',False),
                                               dual_supervisor=dual)
        if startup is not None:
            configuration['simulator_cpu_partition'] = cpu_partition
    coverage_evidence = coverage_preflight(args, configuration) if coverage_leg else None
    if args.case!="clean" and trial_protocol.get("allow_sitl_arming",True):
        if args.qualified_clean is None: raise RuntimeError("fault case requires a separately scored clean lifecycle")
        verify_clean_reference(args.qualified_clean,hashes,configuration,trial_protocol)
        if movement:
            score=json.loads((args.qualified_clean/"qualification.json").read_text())
            if not score["checks"].get("clean_movement_completed",False):
                raise RuntimeError("moving fault trial requires independently passed clean movement")
    args.output.mkdir(parents=True,exist_ok=False)
    output=args.output.resolve()
    (output/"declared-protocol.json").write_text(json.dumps(trial_protocol,indent=2)+"\n")
    (output/"source-hashes.json").write_text(json.dumps(hashes,indent=2)+"\n")
    for p in sources:
        target=output/"source-at-capture"/p
        target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes(p.read_bytes())
    topics=list(TOPICS)+["vehicle_visual_odometry","vehicle_attitude","vehicle_odometry","vehicle_command","vehicle_command_ack","trajectory_setpoint"]+list(extra_topics)
    capture=dict(case=args.case,simulation_only=True,px4_binary_sha256=sha(binary),world_sha256=sha(world),
        models=str(args.models.resolve()),requested_speed_factor=.5,custom_logger_topics=topics,
        qualified_clean=str(args.qualified_clean) if args.qualified_clean else None,completed=False,
        installed_px4_modified=False,coverage_flight=bool(coverage_leg),motion_probe=movement)
    capture.update(configuration)
    if coverage_evidence is not None:
        capture["coverage_preflight"] = coverage_evidence
    mapping_library = None
    if coverage_leg and args.native_mapping_geometry is not None:
        mapping_library = args.native_mapping_geometry.resolve(strict=True)
        capture["native_mapping_geometry_sha256"] = sha(mapping_library)
        capture["rear_seam"] = args.rear_seam
        capture["shared_verification"] = args.shared_verification
    if cpu_partition is not None:
        capture['simulator_cpu_partition'] = cpu_partition
        os.sched_setaffinity(0, cpu_partition['supervisor'])
    processes=[]
    streams=[]
    transport=None
    observer=observer_factory(output,args.case) if observer_factory is not None else LifecycleObserver(output)
    if reader_path is not None:
        observer.native_clock_reader = reader_path
    controller=None
    error=None
    with ExitStack() as runtime, TemporaryDirectory(prefix="inspection-supervised-lifecycle-") as scratch_name:
        scratch=Path(scratch_name)
        work=scratch/"px4-sitl"
        work.mkdir()
        shutil.copytree(build/"runtime/etc",work/"etc",symlinks=False)
        if startup is not None:
            (work/'etc/init.d-posix/rcS').write_bytes(startup)
            (output/'private-rcS').write_bytes(startup)
        logging=work/"etc/logging"
        logging.mkdir(exist_ok=True)
        (logging/"logger_topics.txt").write_text("".join(f"{name} 0 0\n" for name in topics))
        env=dict(os.environ,GZ_PARTITION=f"inspection_supervised_lifecycle_{os.getpid()}",
            PX4_GZ_STANDALONE="1",PX4_GZ_WORLD="partitioned_inspection",PX4_GZ_MODELS=str(args.models.resolve()),
            PX4_SIM_MODEL="gz_x500_lidar_2d",PX4_SYS_AUTOSTART="4013",PX4_SIM_SPEED_FACTOR="0.5",
            PX4_GZ_MODEL_POSE="8.65,6.10,0.2,0,0,0.78539816",PX4_PARAM_EKF2_GPS_CTRL="0",
            PX4_PARAM_EKF2_EV_CTRL="3",PX4_PARAM_EKF2_HGT_REF="3",PX4_PARAM_EKF2_EVP_NOISE="0.03",
            PX4_PARAM_SDLOG_MODE="2",PX4_PARAM_SIM_BAT_DRAIN="900",
            GZ_SIM_RESOURCE_PATH=f"{args.models.resolve()}:{args.px4/'Tools/simulation/gz/models'}")
        # Fault injection is diagnostic-only in this study. Do not inherit an
        # opt-in native relay-delay flag from the launching shell.
        env.pop("INSPECTION_RELAY_DELAY",None)
        if getattr(args, 'wait_for_simulated_imu', False):
            env['INSPECTION_STARTUP_LOG'] = str(scratch/'px4.log')
        env.update({"PX4_PARAM_"+name:str(value) for name,value in overrides.items()})
        capture.update(private_workdir=str(work),gz_partition=env["GZ_PARTITION"],native_relay_delay_enabled=False)
        imu_topic="/world/partitioned_inspection/model/x500_lidar_2d_0/link/base_link/sensor/imu_sensor/imu"
        commands=[("gazebo",["gz","sim","-s","-r","--headless-rendering",str(world)],None),
            ("px4",[str(binary),"-d","-w",str(work),str(work/"etc")],str(args.px4/"build/px4_sitl_default/rootfs")),
            ("scans",["stdbuf","-oL","gz","topic","-e","-t","/inspection/lidar_3d","--json-output"],None),
            ("poses",["stdbuf","-oL","gz","topic","-e","-t","/world/partitioned_inspection/pose/info","--json-output"],None),
            ("gazebo-imu",["gz","topic","-e","-t",imu_topic,"--json-output"],None),
            ("gazebo-clock",["gz","topic","-e","-t","/clock","--json-output"],None)]
        try:
            if collection_thresholds is not None or getattr(args, 'measure_interpreter_timing', False):
                from gazebo.interpreter_timing import InterpreterTiming, defer_full_collection
                if collection_thresholds is not None:
                    runtime.enter_context(defer_full_collection(collection_thresholds))
                timing = InterpreterTiming(output)
                timing.start()
                runtime.callback(timing.finish)
                capture['interpreter_timing_enabled'] = True
            launch_commands = place_capture_commands(commands, cpu_partition) if cpu_partition is not None else commands
            for name,command,cwd in launch_commands:
                stream=(scratch/f"{name}.jsonl" if name in ("scans","poses") else scratch/f"{name}.log").open("w")
                streams.append(stream)
                process=subprocess.Popen(command,cwd=cwd,env=env,stdout=subprocess.PIPE if name=="px4" else stream,
                    stderr=subprocess.STDOUT,start_new_session=True,text=name=="px4",bufsize=1 if name=="px4" else -1)
                processes.append(process)
                capture[f"{name}_pid"]=process.pid
                if name=="px4": observer.start(process.stdout,stream)
            if hasattr(observer,"bind_owned_capture"):
                observer.bind_owned_capture(processes,commands,env,scratch,work)
            raw=mavutil.mavlink_connection("udpin:127.0.0.1:14550",source_system=255,source_component=190)
            if dual or (coverage_leg and args.measure_udp_arrival):
                from gazebo.udp_arrival_probe import UdpArrivalProbe
                raw.port = observer.udp_arrival_probe = UdpArrivalProbe(raw.port)
                capture['udp_arrival_probe_enabled'] = True
            transport=transport_factory(raw,output,observer) if transport_factory is not None else LifecycleTransport(raw,output,observer)
            if not trial_protocol.get("allow_sitl_arming",True) and transport.allow_arming:
                raise RuntimeError("unarmed protocol cannot use an arming-enabled transport")
            observer.transport=transport
            if dual:
                tasks = dict(pid=os.getpid(), px4=capture['px4_pid'], owner=transport.thread.native_id,
                             reader=transport.clock_peer.reader.native_id,
                             native=transport.clock_peer.process.pid)
                tmp = output/'supervisor-tasks.tmp'
                tmp.write_text(json.dumps(tasks))
                tmp.rename(output/'supervisor-tasks.json')
            controller=controller_type(mavutil,transport,output,observer,args.case,scan_file=scratch/"scans.jsonl")
            if mapping_library is not None:
                controller.mapping_library = mapping_library
                controller.rear_seam = args.rear_seam
                controller.shared_verification = args.shared_verification
            if cpu_partition is not None:
                controller.mapper_cpus = cpu_partition['mapper']
            if hasattr(observer,"controller"): observer.controller=controller
            # The observer requests/retries missing streams only after a PX4
            # heartbeat has established the UDP peer address.
            def timeout(signum,frame): raise TimeoutError("declared simulator mission deadline exceeded")
            old_handler=signal.signal(signal.SIGALRM,timeout)
            signal.setitimer(signal.ITIMER_REAL,trial_protocol["mission_timeout_wall_s"])
            try:
                controller.run_hover(0,leg=coverage_leg or ("supervised-motion" if movement else "supervised-lifecycle"))
            except BaseException as failure:
                error=repr(failure)
                observer.event("controller_returned_exception",error=error)
            finally:
                signal.setitimer(signal.ITIMER_REAL,0)
                signal.signal(signal.SIGALRM,old_handler)
            capture["controller_error"]=error
            capture["controller_armed_at_return"]=controller.armed()
            # Continue sensor feeding and receive handling after any exception.
            # Never force-disarm an airborne simulation to manufacture acceptance.
            if controller.armed():
                controller.command(mavutil.mavlink.MAV_CMD_NAV_LAND,0,0,0,float("nan"),float("nan"),float("nan"),float("nan"))
                capture["cleanup_disarm_confirmed"]=controller.wait(35,condition=lambda:not controller.armed())
            else: capture["cleanup_disarm_confirmed"]=controller.heartbeat is not None
            observer.close_study("controller lifecycle returned; disarm status preserved")
            tail_start=observer.latest_sim_ms
            if tail_start is not None:
                controller.wait(6,condition=lambda:observer.latest_sim_ms>=tail_start+1000)
            capture.update(completed=True,first_sim_ms=observer.first_sim_ms,last_sim_ms=observer.latest_sim_ms,
                supervisor_state=observer.core.state,controller_error_expected=bool(args.case=="diagnostic_silence" and isinstance(error,str) and observer.core.first_fault and observer.core.first_fault["reason"] in trial_protocol["expected_diagnostic_silence_first_faults"]))
        except BaseException as failure:
            capture.update(error=repr(failure),completed=False)
            raise
        finally:
            if transport is not None:
                try: transport.close()
                except BaseException as failure: capture["transport_close_error"]=repr(failure)
            if len(processes)>1: stop(processes[1])
            for process in reversed(processes): stop(process)
            try: observer.finish()
            except BaseException as failure: capture["observer_finish_error"]=repr(failure)
            for stream in streams: stream.close()
            for p in scratch.iterdir():
                if p.is_file(): shutil.copyfile(p,output/p.name)
            logs=list(work.glob("log/**/*.ulg"))
            capture["ulog_files"]=[str(p.relative_to(work)) for p in logs]
            if len(logs)==1: shutil.copyfile(logs[0],output/"flight.ulg")
            for p in logs:
                target=output/"ulog"/p.relative_to(work)
                target.parent.mkdir(parents=True,exist_ok=True)
                shutil.copyfile(p,target)
            capture["exit_codes"]=[p.poll() for p in processes]
            capture["source_hashes_unchanged"]=all(sha(Path(p))==h for p,h in hashes.items())
            (output/"capture-events.json").write_text(json.dumps(capture,indent=2)+"\n")
    print(json.dumps(capture,indent=2),flush=True)


if __name__=="__main__": main()
