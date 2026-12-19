"""Compare predicted verification goals with recorded evidence; scoring only."""
import argparse
import json
import math
from pathlib import Path


def evidence(snapshot, cell):
    counts = {name: dict((tuple(c), count) for c, count in snapshot["scan_history"][name])
              for name in ("free", "returns", "confirmations")}
    recovery = snapshot["reconfirmation"]
    recent = dict((tuple(c), count) for c, count in recovery["clear_scans"])
    return dict(free_scans=counts["free"].get(cell, 0), hit_scans=counts["returns"].get(cell, 0),
                recent_free_scans=recent.get(cell, 0),
                separated=cell in set(map(tuple, recovery["diverse"])),
                classification="free" if cell in set(map(tuple, snapshot["free"])) else
                "blocked" if cell in set(map(tuple, snapshot["blocked"])) else "unknown")


def analyze(run):
    maps = [(p.name, json.loads(p.read_text())) for p in sorted(run.glob("handoff_map-*.json"))]
    results = []
    for index, (name, before) in enumerate(maps):
        if before.get("survey_kind") != "conflicts" or before.get("survey_goal_retained"):
            continue
        goal = before["survey_goal_m"]
        arrival = next(((j, n, s) for j, (n, s) in enumerate(maps[index + 1:], index + 1)
                        if math.dist(s["position_m"], goal) <= .15), None)
        row = dict(selected_at=name, goal_m=goal, followup=bool(before.get("survey_followup")),
                   expected_confirmations=before["survey_expected_confirmations"],
                   required_free_scans=before["survey_required_free_scans"], hold_s=before["survey_hold_s"],
                   reached=arrival is not None)
        targets = list(map(tuple, before["survey_target_voxels"]))
        if arrival:
            j, arrival_name, after = arrival
            row.update(arrival_map=arrival_name, accepted_scans_in_interval=after["scans"] - before["scans"],
                       actual_target_confirmations=sum(c in set(map(tuple, after["free"])) for c in targets))
            comparisons = []
            for cell in targets:
                old, new = evidence(before, cell), evidence(after, cell)
                comparison = dict(voxel=cell, before=old, at_arrival=new,
                                  added_free_scans=new["free_scans"] - old["free_scans"],
                                  net_hit_change=new["hit_scans"] - old["hit_scans"],
                                  final=evidence(maps[-1][1], cell))
                if j + 1 < len(maps):
                    comparison["next_map"] = evidence(maps[j + 1][1], cell)
                comparisons.append(comparison)
            row["targets"] = comparisons
        results.append(row)
    return dict(scoring_only=True,
                interval_definition="Selection map to first later map at the goal; includes transit and holds, not hover-only evidence.",
                visits=results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    result = analyze(args.run)
    (args.run / "verification-outcomes.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
