"""Read-only comparison of recorded landing requests, estimates and actual motion."""
import argparse
from bisect import bisect_right
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from drone_inspection.clearance import read_trajectory
from gazebo.motion_stop_metrics import stopping


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def dwell(samples,command_us,threshold=.03,duration_s=.5,max_gap_s=.1):
    first = None
    previous = None
    for stamp,speed in samples:
        if stamp<command_us: continue
        if previous is not None and stamp-previous>max_gap_s*1e6: first = None
        previous = stamp
        if not math.isfinite(speed) or speed>threshold:
            first = None
        elif first is None:
            first = stamp
        if first is not None and stamp-first>=duration_s*1e6:
            return (stamp-command_us)/1e6
    return None


def main():
    from pyulog import ULog
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--recording", nargs=2, type=Path, action="append", default=[],
        metavar=("CAPTURE_DIRECTORY", "ANALYSIS_DIRECTORY"), help="include another independently scored fault recording")
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(Path(__file__),args.output/Path(__file__).name)
    results = {}
    hashes = {}
    historical = {"original":("supervised-motion-silence-2026-12-01","supervised-motion-silence-analysis-2026-12-01"),
        "response":("supervised-motion-response-silence-2026-12-01","supervised-motion-response-silence-analysis-2026-12-01"),
        "slow":("supervised-motion-slow-silence-2026-12-01","supervised-motion-slow-silence-analysis-2026-12-01")}
    root = Path("output/gazebo")
    recordings = {label: (root / record, root / analysis) for label, (record, analysis) in historical.items()}
    for run, analysis in args.recording:
        if run.name in recordings:
            parser.error(f"duplicate recording name: {run.name}")
        recordings[run.name] = (run, analysis)
    for label, (run, analysis) in recordings.items():
        scorepath = analysis / "qualification.json"
        score = json.loads(scorepath.read_text())
        if label in historical:
            assert score["failed_checks"] == ["horizontal_stop_confirmed"]
        if score["case"] != "diagnostic_silence" or score["stopping"] is None:
            raise ValueError(f"{run} has no independently scored moving fault response")
        for path in (scorepath,run/"flight.ulg",run/"poses.jsonl"):
            hashes[str(path)] = sha(path)
        with TemporaryDirectory(prefix="inspection-landing-response-") as temp:
            local = Path(temp)/"flight.ulg"
            shutil.copyfile(run/"flight.ulg",local)
            log = ULog(str(local),["trajectory_setpoint","vehicle_local_position","vehicle_land_detected"])
        trajectory = log.get_dataset("trajectory_setpoint").data
        position = log.get_dataset("vehicle_local_position").data
        landing = log.get_dataset("vehicle_land_detected").data
        command = score["lifecycle"]["mode_timing"]["native_land_command_us"]
        auto = score["lifecycle"]["mode_timing"]["native_auto_land_us"]
        end = command+3_000_000
        gain = log.initial_parameters["MPC_XY_P"]
        rows = []
        ff = []
        derived = []
        estimate = []
        for i,stamp in enumerate(trajectory["timestamp"]):
            stamp = int(stamp)
            if not command<=stamp<=end: continue
            j = bisect_right(position["timestamp"],stamp)-1
            assert j>=0
            skew = stamp-int(position["timestamp"][j])
            values = {}
            for axis,name in enumerate("xyz"):
                p = float(trajectory[f"position[{axis}]"][i])
                v = float(trajectory[f"velocity[{axis}]"][i])
                axis_gain=gain if axis<2 else log.initial_parameters["MPC_Z_P"]
                error_term = axis_gain*(p-float(position[name][j])) if math.isfinite(p) else 0.
                requested = error_term+(v if math.isfinite(v) else 0.)
                values.update({f"trajectory_{name}":p,f"feedforward_v{name}":v,
                    f"feedforward_a{name}":float(trajectory[f"acceleration[{axis}]"][i]),
                    f"estimated_{name}":float(position[name][j]),
                    f"estimated_v{name}":float(position["v"+name][j]),
                    f"derived_requested_v{name}":requested})
            rows.append(dict(relative_sim_s=(stamp-command)/1e6,local_position_publication_skew_us=skew,**values))
            if stamp>=auto:
                ff.append((stamp,math.hypot(values["feedforward_vx"],values["feedforward_vy"])))
                derived.append((stamp,math.hypot(values["derived_requested_vx"],values["derived_requested_vy"])))
                estimate.append((stamp,math.hypot(values["estimated_vx"],values["estimated_vy"])))
        assert rows and max(r["local_position_publication_skew_us"] for r in rows)<=20000
        with (args.output/(label+"-response.csv")).open("w",newline="") as stream:
            writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        actual = stopping(read_trajectory(run/"poses.jsonl",complete_lines_only=True),command*1000)
        assert json.loads(json.dumps(actual))==score["stopping"]
        ground = [int(t) for t,v in zip(landing["timestamp"],landing["ground_contact"],strict=True) if t>=command and v]
        results[label] = dict(original_failed_checks=score["failed_checks"],
            actual_stop_confirmation_sim_s=actual["command_to_stop_confirmation_sim_s"],
            native_feedforward_stop_confirmation_sim_s=dwell(ff,command),
            derived_position_loop_stop_confirmation_sim_s=dwell(derived,command),
            estimated_velocity_stop_confirmation_sim_s=dwell(estimate,command),
            first_ground_contact_sim_s=(ground[0]-command)/1e6 if ground else None,
            max_local_position_publication_skew_us=max(r["local_position_publication_skew_us"] for r in rows),
            max_post_command_native_axis_acceleration_m_s2=max(abs(r[k]) for r in rows for k in ("feedforward_ax","feedforward_ay","feedforward_az") if math.isfinite(r[k])))
    assert all(sha(Path(path))==h for path,h in hashes.items())
    report = dict(offline_only=True,original_scores_preserved=True,source_hashes=hashes,results=results,
        qualification_changed=False,controller_change_justified_by_this_audit_alone=False,
        limitations="Derived horizontal request adds logged trajectory velocity to MPC_XY_P times position error using the latest logged local-position publication. It is not logged internal controller output; alignment <=20ms, limits and unlogged controller state may differ. Signal dwell is sample-based and distinct from original ground-truth qualification.")
    (args.output/"response-audit.json").write_text(json.dumps(report,indent=2)+"\n")
    shutil.copyfile(Path(__file__),args.output/Path(__file__).name)
    print(json.dumps(report,indent=2))


if __name__=="__main__": main()
