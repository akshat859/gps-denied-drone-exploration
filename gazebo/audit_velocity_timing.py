"""Offline timing audit. Simulator truth is never sent to navigation or control."""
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
from drone_inspection.replay import MODEL,timestamp_ns
from drone_inspection.px4_pose_trial import px4_orientation
from drone_inspection.sitl_route import ned_delta
from gazebo.velocity_response_timing import interpolate,quaternion_at,quaternion_error_deg,tilt_error_deg,fit_models


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def summary(values):
    values=sorted(values)
    if not values: return None
    return dict(count=len(values),minimum=values[0],median=values[len(values)//2],
        p95=values[min(len(values)-1,math.ceil(.95*len(values))-1)],maximum=values[-1],
        rms=math.sqrt(sum(v*v for v in values)/len(values)))


def truth_poses(path):
    poses={}
    for line in path.open():
        if not line.endswith("\n"): break
        message=json.loads(line)
        for model in message["pose"]:
            if model.get("name")==MODEL:
                poses[timestamp_ns(message)]=(tuple(float(model.get("position",{}).get(a,0)) for a in "xyz"),
                    tuple(float(model.get("orientation",{}).get(a,0)) for a in "wxyz"))
    times=sorted(poses)
    return (times,[poses[t][0] for t in times]),(times,[poses[t][1] for t in times])


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    for path in (Path(__file__),Path("gazebo/velocity_response_timing.py")):
        shutil.copyfile(path,args.output/path.name)
    folders={"clean":("landing-diagnostics-clean-2026-12-01","landing-diagnostics-clean-analysis-2026-12-01"),
        "fault":("landing-diagnostics-silence-2026-12-01","landing-diagnostics-silence-analysis-2026-12-01"),
        "prior_slow_fault":("supervised-motion-slow-silence-2026-12-01","supervised-motion-slow-silence-analysis-2026-12-01"),
        "faster_response_fault":("supervised-motion-response-silence-2026-12-01","supervised-motion-response-silence-analysis-2026-12-01"),
        "faster_original_fault":("supervised-motion-silence-2026-12-01","supervised-motion-silence-analysis-2026-12-01")}
    hashes={}
    reports={}
    for label,(capture,analysis) in folders.items():
        run=Path("output/gazebo")/capture
        scorepath=Path("output/gazebo")/analysis/"qualification.json"
        score=json.loads(scorepath.read_text())
        for path in (run/"flight.ulg",run/"poses.jsonl",run/"hover_events.json",scorepath): hashes[str(path)]=sha(path)
        command=score["lifecycle"]["mode_timing"]["native_land_command_us"]
        with TemporaryDirectory(prefix="inspection-velocity-timing-") as temp:
            copied=Path(temp)/"flight.ulg"
            shutil.copyfile(run/"flight.ulg",copied)
            log=ULog(str(copied),["vehicle_local_position","vehicle_visual_odometry","vehicle_attitude",
                "vehicle_attitude_setpoint","estimator_states","estimator_status"])
        local=log.get_dataset("vehicle_local_position").data
        attitude=log.get_dataset("vehicle_attitude").data
        states=log.get_dataset("estimator_states").data
        visual=log.get_dataset("vehicle_visual_odometry").data
        status=log.get_dataset("estimator_status").data
        truth,orientations=truth_poses(run/"poses.jsonl")
        def velocity(relative_s):
            t=round((command+relative_s*1e6)*1000)
            before=interpolate(truth,t-20_000_000,100_000_000)
            after=interpolate(truth,t+20_000_000,100_000_000)
            if before is None or after is None: return None
            return ned_delta(tuple((b-a)/.04 for a,b in zip(before,after,strict=True)))[:2]
        qt=[int(t)*1000 for t in attitude["timestamp_sample"]]
        qv=[tuple(float(attitude[f"q[{a}]"][i]) for a in range(4)) for i in range(len(qt))]
        qseries=(qt,qv)
        try:
            desired=log.get_dataset("vehicle_attitude_setpoint").data
        except (KeyError,IndexError):
            desired=None
        rows=[]
        samples=[]
        for i,stamp in enumerate(local["timestamp_sample"]):
            t=(int(stamp)-command)/1e6
            if not -.5<=t<=2.5: continue
            actual=velocity(t)
            estimate=tuple(float(local["v"+a][i]) for a in "xy")
            true_q=quaternion_at(orientations,int(stamp)*1000,100_000_000)
            estimate_q=quaternion_at(qseries,int(stamp)*1000,40_000_000)
            assert actual is not None and true_q is not None and estimate_q is not None
            converted=px4_orientation(estimate_q)
            row=dict(relative_sim_s=t,local_publication_age_ms=(int(local["timestamp"][i])-int(stamp))/1000,
                estimated_vx=estimate[0],estimated_vy=estimate[1],actual_vx=actual[0],actual_vy=actual[1],
                estimated_attitude_vs_truth_deg=quaternion_error_deg(converted,true_q),
                estimated_tilt_vs_truth_deg=tilt_error_deg(converted,true_q),
                xy_velocity_error_m_s=math.dist(estimate,actual))
            if desired is not None:
                j=bisect_right(desired["timestamp"],int(stamp))-1
                assert j>=0 and int(stamp)-int(desired["timestamp"][j])<=40000
                request=px4_orientation(tuple(float(desired[f"q_d[{a}]"][j]) for a in range(4)))
                row.update(requested_vs_estimated_attitude_deg=quaternion_error_deg(request,converted),
                    requested_vs_true_attitude_deg=quaternion_error_deg(request,true_q),
                    requested_vs_true_tilt_deg=tilt_error_deg(request,true_q))
            assert all(math.isfinite(v) for v in row.values())
            rows.append(row)
            samples.append((t,estimate))
        fitted=fit_models(samples,velocity)
        delayed=[]
        for i,stamp in enumerate(states["timestamp_sample"]):
            t=(int(stamp)-command)/1e6
            if not 0<=t<=2.25: continue
            assert states["n_states"][i]==25
            actual=velocity(t)
            q=px4_orientation(tuple(float(states[f"states[{a}]"][i]) for a in range(4)))
            true_q=quaternion_at(orientations,int(stamp)*1000,100_000_000)
            assert actual is not None and true_q is not None
            v=tuple(float(states[f"states[{a}]"][i]) for a in (4,5))
            delayed.append(dict(relative_sim_s=t,publish_age_ms=(int(states["timestamp"][i])-int(stamp))/1000,
                xy_velocity_error_m_s=math.dist(v,actual),attitude_error_deg=quaternion_error_deg(q,true_q)))
        event=json.loads((run/"hover_events.json").read_text())
        origin=interpolate(truth,event["lidar_origin_ns"],100_000_000)
        observations=[]
        for i,stamp in enumerate(visual["timestamp_sample"]):
            t=(int(stamp)-command)/1e6
            if not -.5<=t<=2.5: continue
            point=interpolate(truth,int(stamp)*1000,100_000_000)
            expected=ned_delta(tuple(v-o for v,o in zip(point,origin,strict=True)))
            observed=tuple(float(visual[f"position[{a}]"][i]) for a in range(3))
            observations.append(dict(relative_sim_s=t,receipt_age_ms=(int(visual["timestamp"][i])-int(stamp))/1000,
                xy_position_error_m=math.dist(expected[:2],observed[:2])))
        for name,data in (("current",rows),("delayed",delayed),("lidar",observations)):
            assert data
            with (args.output/f"{label}-{name}.csv").open("w",newline="") as stream:
                writer=csv.DictWriter(stream,fieldnames=list(data[0]))
                writer.writeheader(); writer.writerows(data)
        windows={}
        for a,b in ((0.,.5),(.5,1.),(1.,1.5),(1.5,2.),(2.,2.25)):
            current=[r for r in rows if a<=r["relative_sim_s"]<b]
            internal=[r for r in delayed if a<=r["relative_sim_s"]<b]
            window=dict(output_velocity_error_m_s=summary([r["xy_velocity_error_m_s"] for r in current]),
                output_attitude_error_deg=summary([r["estimated_attitude_vs_truth_deg"] for r in current]),
                output_tilt_error_deg=summary([r["estimated_tilt_vs_truth_deg"] for r in current]),
                delayed_velocity_error_at_own_time_m_s=summary([r["xy_velocity_error_m_s"] for r in internal]),
                delayed_attitude_error_at_own_time_deg=summary([r["attitude_error_deg"] for r in internal]))
            if desired is not None:
                window["requested_vs_true_tilt_deg"]=summary([r["requested_vs_true_tilt_deg"] for r in current])
                window["requested_vs_estimated_attitude_deg"]=summary([r["requested_vs_estimated_attitude_deg"] for r in current])
            windows[f"{a:g}-{b:g}s"]=window
        gain=log.initial_parameters["MPC_XY_VEL_P_ACC"]
        counterfactual=[]
        for a,b in ((0.,.5),(.5,1.),(1.,1.5),(1.5,2.)):
            selected=[r for r in rows if a<=r["relative_sim_s"]<b]
            counterfactual.append(dict(interval_s=[a,b],
                mean_north_acceleration_correction_m_s2=sum(gain*(r["estimated_vx"]-r["actual_vx"]) for r in selected)/len(selected)))
        # These ages are measured in simulation time, not host wall time.
        reports[label]=dict(original_qualification_passed=score["qualification_passed"],
            original_failed_checks=score["failed_checks"],waveform_models=fitted,windows=windows,
            local_publication_age_ms=summary([r["local_publication_age_ms"] for r in rows]),
            internal_state_horizon_age_ms=summary([r["publish_age_ms"] for r in delayed]),
            lidar_receipt_age_ms=summary([r["receipt_age_ms"] for r in observations]),
            lidar_xy_position_error_at_native_sample_time_m=summary([r["xy_position_error_m"] for r in observations]),
            proportional_velocity_term_only_counterfactual=counterfactual,
            estimator_parameters={k:v for k,v in log.initial_parameters.items() if k in ("EKF2_TAU_VEL","EKF2_TAU_POS","EKF2_EV_DELAY","EKF2_EVP_NOISE")})
    assert all(sha(Path(p))==h for p,h in hashes.items())
    report=dict(offline_only=True,truth_used_online=False,flight_scores_changed=False,
        lag_sign="positive means estimate(t) resembles truth(t-lag)",
        derivative_window_s=.04,max_truth_interpolation_gap_s=.1,
        assumptions="Constant delay, gain-only and bias-only waveform fits are descriptive alternatives. Fit uses 0.30-1.20s; validation uses 1.20-1.80s to exclude the later physical ground interaction. Native visual-odometry timestamp_sample is not assumed to equal scan acquisition time: receive-time fallback can erase acquisition age. No retiming, feeding truth, parameter change or predicted stopping qualification follows. Counterfactual changes only the velocity proportional term with all other states held fixed.",
        results=reports,input_hashes=hashes)
    (args.output/"timing-audit.json").write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps({label:dict(fit=value["waveform_models"],lidar_age=value["lidar_receipt_age_ms"],
        horizon_age=value["internal_state_horizon_age_ms"],return_window=value["windows"]["1-1.5s"]) for label,value in reports.items()},indent=2))


if __name__=="__main__": main()
