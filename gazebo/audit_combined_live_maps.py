"""Append independent checks of complete maps from the combined-policy flight."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.check_verification_detours import audit_snapshot
from gazebo.inspect_verification_options import state_from
from drone_inspection.multilevel import read_room, free_voxels
from drone_inspection.px4_pose_trial import heading
from drone_inspection.verification_views import CombinedVerificationView


def audit(run, output):
    hashes=json.loads((run/"source-hashes.json").read_text())
    assert len(hashes)==32
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in hashes.items())
    prior=[json.loads(line) for line in output.read_text().splitlines()] if output.exists() else []
    seen={row["checkpoint"] for row in prior}
    serviced=set(map(tuple,prior[-1]["serviced_exploration_goals"])) if prior else set()
    room,obstacles=read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    reference=free_voxels(room,obstacles)
    assert len(reference)==1788
    new=[]
    for path in sorted(run.glob("handoff_map-*.json")):
        cp=int(path.stem.rsplit("-",1)[1])
        if cp in seen:
            continue
        try:
            snapshot=json.loads(path.read_text())
        except json.JSONDecodeError:
            continue
        request=json.loads((run/path.name.replace("handoff_map","handoff_request")).read_text())
        free,blocked=(set(map(tuple,snapshot[k])) for k in ("free","blocked"))
        assert not set(map(tuple,snapshot["ever_free"]))-reference, "false-free evidence"
        assert (3,10,4) not in set(map(tuple,snapshot["ever_free"]))
        assert snapshot["ever_free_surface_exclusion"] and snapshot["stable_verification"]
        assert not snapshot["surface_normal_consistency"]
        assert request["stable_verification"] and request["ever_free_surface_exclusion"]
        checks=audit_snapshot(snapshot,room,obstacles)
        dense_checked=False
        if snapshot.get("survey_kind")=="conflicts":
            yaw=heading(request["poses"][-1][2])+snapshot["mapping_heading"][1]
            model=CombinedVerificationView(yaw,.08,available_channels=snapshot["view_available_channels"])
            targets=set(map(tuple,snapshot["survey_target_voxels"]))
            eligible=state_from(snapshot).verification_targets(snapshot["survey_goal_m"],targets)
            assert targets <= model.verification_visible(snapshot["survey_goal_m"],eligible,free-blocked,5,.315)
            dense_checked=True
        current=set(map(tuple,snapshot.get("survey_exploration_detours",())))
        if snapshot["outcome"]=="route_proposed":
            assert serviced <= current
            added=current-serviced
            assert len(added)<=1
            if added:
                assert snapshot.get("survey_exploration_detour") and not snapshot["survey_transit"]
                assert tuple(snapshot["survey_resume"]["survey_goal_m"]) in added
                assert snapshot["survey_expected_confirmations"]>0
            serviced=current
        row=dict(checkpoint=cp,confirmed=len(free&reference),blocked=len(blocked&reference),
                 unknown=len(reference-free-blocked),ever_false_free=[],outcome=snapshot["outcome"],
                 kind=snapshot.get("survey_kind"),goal=snapshot.get("survey_goal_m"),
                 targets=snapshot.get("survey_target_voxels"),
                 early_detour=bool(snapshot.get("survey_exploration_detour")),
                 goal_retained=bool(snapshot.get("survey_goal_retained")),
                 serviced_exploration_goals=sorted(serviced),combined_target_views_checked=dense_checked,
                 **checks)
        with output.open("a") as stream:
            stream.write(json.dumps(row)+"\n")
        new.append(row)
    return dict(previously_checked=len(seen),new_checkpoints=new)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    print(json.dumps(audit(args.run,args.output)),flush=True)
