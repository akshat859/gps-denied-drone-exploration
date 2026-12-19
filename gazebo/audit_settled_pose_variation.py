"""Measure estimated pose variation after recorded settling, without truth inputs."""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.px4_pose_trial import heading


def euler(q):
    w, x, y, z = q
    return (math.atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y)),
            math.asin(max(-1, min(1, 2 * (w*y - z*x)))), heading(q))


def summary(values):
    values = sorted(values)
    return dict(samples=len(values), p50=values[round((len(values)-1)*.5)],
                p95=values[round((len(values)-1)*.95)], p99=values[round((len(values)-1)*.99)],
                maximum=values[-1])


def analyze(run):
    events = json.loads((run / "hover_events.json").read_text())
    handoffs = events["registered_sortie"]["handoffs"]
    samples, windows = [], []
    for cp, handoff in enumerate(handoffs, 1):
        if not handoff.get("segments"):
            continue
        last = handoff["segments"][-1]
        if "leg_settled_ns" not in last:
            continue
        request_path = run / f"handoff_request-{cp+1:02d}.json"
        if not request_path.exists():
            continue
        request = json.loads(request_path.read_text())
        goal = last["target_enu_m"]
        poses = [p for p in request["poses"] if p[0] >= last["leg_settled_ns"]]
        if not poses:
            continue
        base_yaw = heading(poses[-1][2])
        local = []
        for t, position, q in poses:
            roll, pitch, yaw = euler(q)
            delta = [a-b for a, b in zip(position, goal)]
            row = dict(time_ns=t, delta_m=delta, position_error_m=math.hypot(*delta),
                       roll_deg=math.degrees(roll), pitch_deg=math.degrees(pitch),
                       yaw_from_last_deg=math.degrees(math.remainder(yaw-base_yaw, 2*math.pi)))
            local.append(row)
        samples.extend(local)
        windows.append(dict(arrival_checkpoint=cp+1, goal_m=goal, samples=len(local),
                            duration_s=(poses[-1][0]-poses[0][0])/1e9,
                            max_position_error_m=max(r["position_error_m"] for r in local),
                            max_absolute_roll_pitch_deg=max(abs(r[k]) for r in local for k in ("roll_deg", "pitch_deg"))))
    assert samples
    return dict(scoring_only=True, run=str(run), source="PX4 estimated poses in handoff requests after recorded settling events",
                reference_geometry_or_truth_used=False,
                note="Request pose windows end before that request's processing hold. These samples describe settled estimates, not a certified uncertainty bound or full truth-error envelope.",
                windows=windows, total_samples=len(samples),
                position_error_m=summary([r["position_error_m"] for r in samples]),
                absolute_component_error_m=summary([abs(v) for r in samples for v in r["delta_m"]]),
                absolute_roll_deg=summary([abs(r["roll_deg"]) for r in samples]),
                absolute_pitch_deg=summary([abs(r["pitch_deg"]) for r in samples]),
                absolute_yaw_from_last_deg=summary([abs(r["yaw_from_last_deg"]) for r in samples]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    result = analyze(args.run)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k:v for k,v in result.items() if k != "windows"}, indent=2))
