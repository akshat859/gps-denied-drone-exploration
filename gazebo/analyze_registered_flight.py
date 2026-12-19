"""Independent scoring for this recorded trial; never supplies planner inputs."""
import argparse
import json
import math
import sys
from statistics import median
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from drone_inspection.multilevel import read_room, free_voxels
from drone_inspection.registered_handoff import leg_envelope_confirmed
from drone_inspection.vertical_trial import clearance_bound
from gazebo.check_verification_detours import audit_snapshot

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("run", type=Path)
parser.add_argument("--baseline", type=Path)
args = parser.parse_args()
run = args.run
room, obstacles = read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
reference = free_voxels(room, obstacles)
assert len(reference) == 1788
maps = []
for file in sorted(run.glob("handoff_map-*.json")):
    try:
        snapshot = json.loads(file.read_text())
    except json.JSONDecodeError:
        continue
    if "free" in snapshot:
        maps.append((file.name, snapshot))
if not maps:
    raise SystemExit("No completed maps yet")
false = set()
checks = []
for name, snapshot in maps:
    free = set(map(tuple, snapshot["free"]))
    false.update(set(map(tuple, snapshot["ever_free"])) - reference)
    path = tuple(map(tuple, snapshot["path_m"]))
    bound = clearance_bound(path, room, obstacles) if path else None
    budget = snapshot.get("survey_goal_budget_m")
    full_distance = snapshot.get("survey_full_route_distance_m")
    try:
        detour_audit = audit_snapshot(snapshot, room, obstacles)
        resume_safe = True
    except AssertionError:
        detour_audit = {}
        resume_safe = False
    checks.append(dict(checkpoint=name, confirmed=len(free & reference),
                       map_clear=leg_envelope_confirmed(path, free) if path else None,
                       clearance_m=bound, goal=snapshot.get("survey_goal_m"),
                       kind=snapshot.get("survey_kind"), goal_budget_m=budget,
                       detour_goal=bool(snapshot.get("survey_resume")),
                       verification_followup=bool(snapshot.get("survey_followup")),
                       resume_route_safe=resume_safe,
                       resume_clearance_m=detour_audit.get("resume_clearance_m"),
                       full_distance_m=full_distance,
                       goal_within_budget=full_distance <= budget + 1e-9
                       if budget is not None and full_distance is not None else None))
last = maps[-1][1]
free, blocked = (set(map(tuple, last[name])) for name in ("free", "blocked"))
counts = {name: {tuple(cell): count for cell, count in last["scan_history"][name]}
          for name in ("free", "returns", "confirmations")}
recovery = last["reconfirmation"]
recent = {tuple(cell): count for cell, count in recovery["clear_scans"]}
firm_recent = {tuple(cell): count for cell, count in recovery["firm_clear_scans"]}
diverse = set(map(tuple, recovery["diverse"]))
firm_diverse = set(map(tuple, recovery["firm_diverse"]))
pending = Counter()
for field in ("pending_grazing_returns", "pending_wall_returns"):
    for cell, options, count in last.get(field, ()):
        pending[tuple(cell)] += count
gaps = [dict(voxel=cell, blocked=cell in blocked, free_scans=counts["free"].get(cell, 0),
             hit_scans=counts["returns"].get(cell, 0), recent_free_scans=recent.get(cell, 0),
             later_confirmations=counts["confirmations"].get(cell, 0), diverse=cell in diverse,
             firm_recent_free_scans=firm_recent.get(cell, 0), firm_diverse=cell in firm_diverse,
             pending_surface_hits=pending[cell]) for cell in sorted(reference - free)]
unsafe = [row for row in checks if row["clearance_m"] is not None and
          (not row["map_clear"] or row["clearance_m"] < .15 or row["goal_within_budget"] is False
           or not row["resume_route_safe"])]
summary = dict(scoring_only=True, checkpoint=maps[-1][0], reference=len(reference),
               final=len(free & reference), coverage_pct=round(100 * len(free & reference) / len(reference), 2),
               remaining=len(gaps), remaining_blocked=len(blocked & reference),
               remaining_unknown=len(reference - free - blocked), false_free=sorted(false),
               scans=last["scans"], unsafe_proposals=unsafe)
summary["best_checkpoint_confirmed"] = max(row["confirmed"] for row in checks)
summary["ever_confirmed_reference"] = len(set(map(tuple, last["ever_free"])) & reference)
summary["observed_reference"] = sum(counts["free"].get(cell, 0) > 0 for cell in reference)
planned = [(i, snapshot) for i, (_, snapshot) in enumerate(maps) if snapshot.get("survey_goal_m")]
new_goals = [(i, snapshot) for i, snapshot in planned if not snapshot.get("survey_goal_retained")]
summary.update(selected_goals=len(new_goals),
               local_verification_followups=sum(bool(snapshot.get("survey_followup"))
                                               for _, snapshot in new_goals),
               local_verification_detours=sum(bool(snapshot.get("survey_resume"))
                                             for _, snapshot in new_goals),
               goals_reached=sum(any(math.dist(later["position_m"], snapshot["survey_goal_m"]) <= .15
                                     for _, later in maps[i + 1:]) for i, snapshot in new_goals),
               exploration_goals=sum(snapshot["survey_kind"] == "unknown" for _, snapshot in new_goals),
               conflict_goals=sum(snapshot["survey_kind"] == "conflicts" for _, snapshot in new_goals))
report_file = run / "leg_report.json"
if report_file.exists():
    report = json.loads(report_file.read_text())
    flight = report["registered_sortie"]
    handoffs = flight["handoffs"]
    segments = [s["score"] for h in handoffs for s in h.get("segments", ()) if "score" in s]
    scored = segments + [h["survey_score"] for h in handoffs if "survey_score" in h]
    summary.update(passed=report["passed"], landed_and_disarmed=report["landed_and_disarmed"],
                   accepted_trial=report["passed"] and not false and not unsafe,
                   gps_fused=report["gps_fused"], completed_routes=flight["completed_legs"],
                   requested_routes=flight["requested_legs"], flight_outcome=flight["outcome"],
                   segments=len(segments),
                   lidar_continuous=bool(scored) and all(s.get("external_position_fused_throughout", False) for s in scored),
                   min_clearance_m=min((s["minimum_sampled_airframe_clearance_m"] for s in scored
                                        if s.get("minimum_sampled_airframe_clearance_m") is not None), default=None),
                   max_path_error_m=max((s["maximum_distance_to_leg_m"] for s in segments
                                         if s.get("maximum_distance_to_leg_m") is not None), default=None))
    holds = []
    for index, handoff in enumerate(handoffs, 1):
        survey = handoff.get("survey")
        if survey and "leg_settled_ns" in survey:
            requested = survey.get("requested_hold_s", 4)
            actual = (survey["leg_settled_ns"] - survey["leg_start_ns"]) / 1e9
            holds.append(dict(handoff=index, requested_s=requested, measured_s=actual,
                              completed=actual + .03 >= requested))
    summary.update(long_verification_holds=sum(h["requested_s"] > 4 for h in holds),
                   maximum_requested_hold_s=max((h["requested_s"] for h in holds), default=None),
                   all_requested_holds_completed=len(holds) == sum("survey" in h for h in handoffs)
                       and all(h["completed"] for h in holds))
    latencies = [h["mapping_and_planning_wall_s"] for h in handoffs if "mapping_and_planning_wall_s" in h]
    summary.update(mapping_planning_wall_s_min=min(latencies, default=None),
                   mapping_planning_wall_s_median=median(latencies) if latencies else None,
                   mapping_planning_wall_s_max=max(latencies, default=None),
                   registered_commanded_distance_m=sum(s.get("commanded_leg_length_m", 0.) for s in segments),
                   max_scored_lidar_pose_error_m=max((s["lidar_3d_position_error"]["maximum_error_m"]
                       for s in scored if "lidar_3d_position_error" in s), default=None),
                   max_scored_px4_pose_error_m=max((s["px4_3d_position_error"]["maximum_error_m"]
                       for s in scored if "px4_3d_position_error" in s), default=None))
    (run / "survey-holds.json").write_text(json.dumps(holds, indent=2) + "\n")
    (run / "flight-summary.json").write_text(json.dumps(summary, indent=2) + "\n")
(run / "map-route-audit.json").write_text(json.dumps(checks, indent=2) + "\n")
(run / "remaining-conflicts.json").write_text(json.dumps(dict(scoring_only=True, cells=gaps), indent=2) + "\n")
def evidence(snapshot, cell):
    values = {key: dict((tuple(c), n) for c, n in snapshot["scan_history"][key]).get(cell, 0)
              for key in ("free", "returns", "confirmations")}
    recovery = snapshot["reconfirmation"]
    values.update(recent_free=dict((tuple(c), n) for c, n in recovery["clear_scans"]).get(cell, 0),
                  diverse=cell in set(map(tuple, recovery["diverse"])),
                  classification="free" if cell in set(map(tuple, snapshot["free"])) else
                  "blocked" if cell in set(map(tuple, snapshot["blocked"])) else "unknown")
    return values

if len(maps) >= 2:
    before_name, before = maps[-2]
    old_free = set(map(tuple, before["free"]))
    comparison = dict(scoring_only=True, before=before_name, after=maps[-1][0],
        lost_free=[dict(voxel=c, before=evidence(before, c), after=evidence(last, c))
                   for c in sorted(old_free - free)],
        gained_free=[dict(voxel=c, before=evidence(before, c), after=evidence(last, c))
                     for c in sorted(free - old_free)])
    (run / "final-update-comparison.json").write_text(json.dumps(comparison, indent=2) + "\n")
if args.baseline:
    baseline_gaps = json.loads((args.baseline / "remaining-conflicts.json").read_text())["cells"]
    baseline_summary = json.loads((args.baseline / "flight-summary.json").read_text())
    comparison = dict(scoring_only=True, baseline=args.baseline.as_posix(),
                      current_confirmed_gain=summary["final"] - baseline_summary["final"],
                      previous_gaps=[dict(voxel=row["voxel"], previous=row,
                                          current=evidence(last, tuple(row["voxel"]))) for row in baseline_gaps])
    (run / "baseline-gap-comparison.json").write_text(json.dumps(comparison, indent=2) + "\n")
histories = [dict(voxel=row["voxel"], events=[dict(checkpoint=name, position_m=snap["position_m"],
                **evidence(snap, tuple(row["voxel"]))) for name, snap in maps]) for row in gaps]
(run / "remaining-history.json").write_text(json.dumps(dict(scoring_only=True, cells=histories), indent=2) + "\n")
(run / "map-progress.json").write_text(json.dumps(summary, indent=2) + "\n")
print(json.dumps(summary, indent=2))

