"""Offline native ablation: landing target return versus cross-axis smoothing.

Neither executable connects to PX4/Gazebo. It models ideal tracking of the native
generator, not actual dynamics, complete FlightTaskAuto state or flight safety.
"""
import argparse
import csv
import hashlib
import io
import json
import math
import shlex
import shutil
import subprocess
from pathlib import Path


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def metrics(rows):
    start = None
    confirmed = None
    for row in rows:
        if math.hypot(row["vx"], row["vy"]) > .03:
            start = None
        elif start is None:
            start = row["time_s"]
        if start is not None and row["time_s"]-start >= .5-1e-9:
            confirmed = row["time_s"]
            break
    return dict(commanded_stop_confirmation_s=confirmed,
        maximum_commanded_horizontal_displacement_m=max(math.hypot(r["x"], r["y"]) for r in rows),
        maximum_commanded_horizontal_speed_m_s=max(math.hypot(r["vx"], r["vy"]) for r in rows),
        maximum_axis_acceleration_m_s2=max(abs(r[k]) for r in rows for k in ("ax","ay","az")),
        maximum_axis_jerk_m_s3=max(abs(r[k]) for r in rows for k in ("jx","jy","jz")),
        final_horizontal_speed_m_s=math.hypot(rows[-1]["vx"],rows[-1]["vy"]),
        final_descent_speed_m_s=rows[-1]["vz"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True,exist_ok=False)
    px4 = args.px4.resolve()
    build = px4/"build/px4_sitl_default"
    installed_binary = sha(build/"bin/px4")
    source = Path("gazebo/native_landing_smoothing_probe.cpp").resolve()
    shutil.copyfile(source,output/source.name)
    shutil.copyfile(Path(__file__),output/Path(__file__).name)
    native = px4/"src/lib/motion_planning/PositionSmoothing.cpp"
    library = build/"src/lib/motion_planning/libmotion_planning.a"
    native_hash = sha(native)
    native_inputs = [*sorted((px4/"src/lib/motion_planning").glob("*.hpp")),
        px4/"src/lib/motion_planning/VelocitySmoothing.cpp",
        px4/"src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp"]
    native_snapshots = {}
    for path in native_inputs:
        target = output/"installed-source"/path.relative_to(px4)
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(path,target)
        native_snapshots[str(path.relative_to(px4))] = sha(target)
    entries = json.loads((build/"compile_commands.json").read_text())
    entry = next(e for e in entries if e["file"]==str(native))
    original = shlex.split(entry["command"])
    flags = []
    skip = False
    for token in original[1:]:
        if skip:
            skip = False
        elif token=="-o":
            skip = True
        elif token not in ("-c",entry["file"]):
            flags.append(token)
    text = native.read_text()
    anchor = "VelocitySmoothing::timeSynchronization(_trajectory, 3);"
    assert text.count(anchor)==1
    commands = {}
    versions = {}
    for label in ("native_xyz_sync","separate_z_sync"):
        folder = output/label
        folder.mkdir()
        copied = folder/native.name
        copied.write_text(text if label=="native_xyz_sync" else text.replace(anchor,
            "VelocitySmoothing::timeSynchronization(_trajectory, 2); // offline ablation only"))
        executable = folder/"smoothing-probe"
        command = [original[0],*flags,str(source),str(copied),str(library),
            "-Wl,--gc-sections","-o",str(executable),"-lm","-lpthread"]
        result = subprocess.run(command,cwd=entry["directory"],capture_output=True,text=True)
        (folder/"build.log").write_text(result.stdout+result.stderr)
        commands[label] = command
        if result.returncode:
            (output/"build-commands.json").write_text(json.dumps(commands,indent=2)+"\n")
            raise RuntimeError(f"native probe compile failed: {folder/'build.log'}")
        versions[label] = dict(source_sha256=sha(copied),executable_sha256=sha(executable))
    # Actual speed magnitudes come from the preserved failed recordings. These
    # are scalar illustrative initial states, not exact replay of their task state.
    recordings = {
        "original": "supervised-motion-silence-analysis-2026-12-01",
        "response": "supervised-motion-response-silence-analysis-2026-12-01",
        "slow": "supervised-motion-slow-silence-analysis-2026-12-01"}
    inputs = {}
    initial = {}
    for label,folder in recordings.items():
        path = Path("output/gazebo")/folder/"qualification.json"
        score = json.loads(path.read_text())
        assert score["failed_checks"]==["horizontal_stop_confirmed"]
        initial[label] = (score["stopping"]["precommand_horizontal_speed_m_s"],0.)
        inputs[str(path)] = sha(path)
    initial.update(positive=(.0625,0.),negative=(-.0625,0.),
        diagonal=(.0625/math.sqrt(2),.0625/math.sqrt(2)),stationary=(0.,0.))
    results = []
    traces = {}
    for version in versions:
        for name,(vx,vy) in initial.items():
            for descent in (0.,.3,.7):
                for target in ("return","brake"):
                    tag = f"{version}-{name}-z{descent:g}-{target}"
                    result = subprocess.run([str(output/version/"smoothing-probe"),str(vx),str(vy),str(descent),target],
                        capture_output=True,text=True,check=True)
                    trace = output/(tag+".csv")
                    trace.write_text(result.stdout)
                    rows = [{k:float(v) for k,v in row.items()} for row in csv.DictReader(io.StringIO(result.stdout))]
                    assert len(rows)==1001 and all(math.isfinite(v) for row in rows for v in row.values())
                    score = metrics(rows)
                    assert score["maximum_axis_acceleration_m_s2"]<=3.0001
                    assert score["maximum_axis_jerk_m_s3"]<=4.0001
                    assert abs(score["final_descent_speed_m_s"]-descent)<.001
                    results.append(dict(version=version,initial_state=name,vx=vx,vy=vy,descent=descent,target=target,**score))
                    traces[tag] = rows
    # Axis jerk bounds are not rotationally invariant. Check sign symmetry and
    # equal diagonal axes without requiring an axis and diagonal to stop alike.
    for version in versions:
        for descent in (0.,.3,.7):
            for target in ("return","brake"):
                def get(name): return traces[f"{version}-{name}-z{descent:g}-{target}"]
                assert max(math.hypot(r["x"],r["y"]) for r in get("stationary"))<1e-7
                for a,b in zip(get("negative"),get("positive"),strict=True):
                    assert abs(a["x"]+b["x"])<2e-6 and abs(a["vx"]+b["vx"])<2e-6
                assert all(abs(r["x"]-r["y"])<2e-6 for r in get("diagonal"))
    assert sha(native)==native_hash and sha(build/"bin/px4")==installed_binary
    assert all(sha(Path(p))==h for p,h in inputs.items())
    metadata = dict(offline_only=True,vehicle_io=False,ideal_tracking_only=True,flight_qualified=False,
        exact_flight_replay=False,cases=len(results),installed_px4_modified=False,
        installed_binary_sha256=installed_binary,native_source_sha256=native_hash,
        linked_native_library_sha256=sha(library),native_source_snapshots=native_snapshots,
        versions=versions,input_scores=inputs,
        component_acceleration_and_jerk_limits_passed=True,symmetry_and_stationary_checks_passed=True,
        constraints=dict(xy_accel=3,z_accel=3,jerk=4,xy_vel=12,z_vel=1.5,xy_trajectory_gain=.5,
            target_acceptance_radius=10,vertical_acceptance_radius=.8,max_horizontal_error=2,cruise_speed=5),
        assumptions="Zero initial acceleration/vertical velocity; fixed target at activation position; ideal tracking; no estimator/controller/airframe/floor/contact model. Native FlightTaskAuto internal state is not fully logged.")
    (output/"build-commands.json").write_text(json.dumps(commands,indent=2)+"\n")
    (output/"results.json").write_text(json.dumps(results,indent=2)+"\n")
    (output/"metadata.json").write_text(json.dumps(metadata,indent=2)+"\n")
    print(json.dumps(dict(metadata=metadata,slow=[r for r in results if r["initial_state"]=="slow" and r["descent"]==.7]),indent=2))


if __name__=="__main__": main()
