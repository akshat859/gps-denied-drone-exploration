"""Chronological fixed-observation replay of combined verification and early detours."""
import argparse
import ast
import hashlib
import json
import sys
import zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.check_combined_policy import propose
from gazebo.check_verification_detours import CASES, audit_snapshot
from gazebo.inspect_verification_options import state_from
from drone_inspection.multilevel import read_room, free_voxels
from drone_inspection.px4_pose_trial import heading
from drone_inspection.registered_handoff import build_snapshot
from drone_inspection.verification_views import CombinedVerificationView


def audit_rules(archive_path):
    class StripFlag(ast.NodeTransformer):
        def visit_FunctionDef(self,node):
            self.generic_visit(node)
            pairs=[(a,d) for a,d in zip(node.args.kwonlyargs,node.args.kw_defaults) if a.arg!="stable_verification"]
            node.args.kwonlyargs=[a for a,d in pairs]
            node.args.kw_defaults=[d for a,d in pairs]
            return node
        def visit_Assign(self,node):
            if any(isinstance(t,ast.Attribute) and t.attr=="stable_verification" for t in node.targets):
                return None
            return self.generic_visit(node)
        def visit_Dict(self,node):
            self.generic_visit(node)
            pairs=[(k,v) for k,v in zip(node.keys,node.values) if not isinstance(k,ast.Constant) or k.value!="stable_verification"]
            node.keys=[k for k,v in pairs]
            node.values=[v for k,v in pairs]
            return node
        def visit_Expr(self,node):
            call=node.value
            if isinstance(call,ast.Call) and isinstance(call.func,ast.Attribute) and call.func.attr=="add_argument" and call.args and isinstance(call.args[0],ast.Constant) and call.args[0].value=="--stable-verification":
                return None
            return self.generic_visit(node)
        def visit_If(self,node):
            if isinstance(node.test,ast.BoolOp) and any(isinstance(v,ast.Attribute) and v.attr=="stable_verification" for v in node.test.values):
                assert len(node.body)==1 and isinstance(node.body[0],ast.Expr) and isinstance(node.body[0].value,ast.Call)
                assert node.body[0].value.args[0].value=="stable verification requires full-route global planning and conflict reconfirmation"
                return None
            return self.generic_visit(node)
        def visit_Call(self,node):
            self.generic_visit(node)
            node.keywords=[k for k in node.keywords if k.arg!="stable_verification"]
            return node
        def visit_BoolOp(self,node):
            self.generic_visit(node)
            node.values=[v for v in node.values if not isinstance(v,ast.Attribute) or v.attr!="stable_verification"]
            return node.values[0] if len(node.values)==1 else node
    with zipfile.ZipFile(archive_path) as archive:
        changed=[]
        for p in archive.namelist():
            before,after=archive.read(p),Path(p).read_bytes()
            if before==after:
                continue
            changed.append(p)
            if p=="drone_inspection/gps_denied_hover.py":
                assert ast.dump(ast.parse(before),include_attributes=False)==ast.dump(StripFlag().visit(ast.parse(after)),include_attributes=False)
            elif p=="drone_inspection/gps_free_map.py":
                def outside(tree):
                    return [ast.dump(n,include_attributes=False) for n in tree.body if getattr(n,"name",None)!="replay_map"]
                assert outside(ast.parse(before))==outside(ast.parse(after)), "evidence/classifier/constants changed"
            else:
                assert p in ("drone_inspection/frontier_3d.py","drone_inspection/registered_handoff.py","gazebo/run_route.sh"),p
        assert set(changed)=={"drone_inspection/frontier_3d.py","drone_inspection/registered_handoff.py",
                              "drone_inspection/gps_free_map.py","drone_inspection/gps_denied_hover.py","gazebo/run_route.sh"}
    return changed


def replay(case):
    source,baseline,output=map(Path,case)
    output.mkdir()
    room,obstacles=read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    reference=free_voxels(room,obstacles)
    assert len(reference)==1788
    paths=sorted(baseline.glob("handoff_map-*.json"))
    hashes={p.as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    requests=[source/p.name.replace("handoff_map","handoff_request") for p in paths]
    hashes.update({p.as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in requests})
    rows=[]
    serviced=set()
    with TemporaryDirectory(prefix="inspection-combined-verification-") as scratch:
        for original in paths:
            cp=int(original.stem.rsplit("-",1)[1])
            independent=propose(source,baseline,cp)
            snap=build_snapshot(source,Path(scratch),cp,map_dir=output,stable_verification=True,
                                ever_free_surface_exclusion=True,surface_normal_consistency=False)
            old=json.loads(original.read_text())
            for key in ("free","blocked","ever_free","scan_history","reconfirmation"):
                assert json.loads(json.dumps(snap[key]))==old[key],(source.name,cp,key)
            assert not set(map(tuple,snap["ever_free"]))-reference
            assert (3,10,4) not in set(map(tuple,snap["ever_free"]))
            checks=audit_snapshot(snap,room,obstacles)
            if snap.get("survey_kind")=="conflicts":
                request=json.loads((source/original.name.replace("handoff_map","handoff_request")).read_text())
                yaw=heading(request["poses"][-1][2])+snap["mapping_heading"][1]
                model=CombinedVerificationView(yaw,.08,available_channels=snap["view_available_channels"])
                targets=set(map(tuple,snap["survey_target_voxels"]))
                eligible=state_from(snap).verification_targets(snap["survey_goal_m"],targets)
                assert targets <= model.verification_visible(snap["survey_goal_m"],eligible,set(map(tuple,snap["free"])),5,.315)
            new_serviced=set(map(tuple,snap.get("survey_exploration_detours",())))
            if snap["outcome"]=="route_proposed":
                assert serviced <= new_serviced
                added=new_serviced-serviced
                assert len(added)<=1
                if added:
                    assert snap.get("survey_exploration_detour") and not snap["survey_transit"]
                    assert tuple(snap["survey_resume"]["survey_goal_m"]) in added
                serviced=new_serviced
            (output/original.name).write_text(json.dumps(snap,indent=2)+"\n")
            row=dict(checkpoint=cp,confirmed=len(set(map(tuple,snap["free"]))&reference),
                     independent=independent,early_detour=bool(snap.get("survey_exploration_detour")),
                     retained=bool(snap.get("survey_goal_retained")),serviced_exploration_goals=sorted(serviced),**checks)
            rows.append(row)
            (output/"checks.json").write_text(json.dumps(rows,indent=2)+"\n")
            if cp%5==0:
                print(json.dumps(dict(run=source.name,checkpoint=cp,confirmed=row["confirmed"],early_detour=row["early_detour"])),flush=True)
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in hashes.items())
    (output/"input-hashes.json").write_text(json.dumps(hashes,indent=2)+"\n")
    independent=[r["independent"] for r in rows if r["independent"]]
    routes=[r for r in rows if r["map_clear"] is not None]
    result=dict(source=source.name,checkpoints=len(rows),final=rows[-1]["confirmed"],
                exact_evidence_fields=5,ever_false_free=[],independent_routes=sum(bool(r["path_m"]) for r in independent),
                chronological_routes=len(routes),independent_early_detours=sum(bool(r["state_transition_checks"]) for r in independent),
                serviced_exploration_goals=sorted(serviced),
                minimum_geometry_clearance_m=min(r["clearance_m"] for r in routes),unsafe_routes=[])
    (output/"summary.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result),flush=True)
    return result


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    prior=Path("output/gazebo/lidar-east-wall-history-half-speed-2026-11-28")
    changes=audit_rules(prior/"production-source.zip")
    files=[*Path("drone_inspection").glob("*.py"),*Path("gazebo").glob("*.py"),
           *Path("gazebo").glob("*.sh"),*Path("gazebo/worlds").glob("*.sdf"),
           *Path("tests").glob("*.py"),*Path("tests/fixtures").glob("*.json")]
    hashes={p.as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}
    (args.output/"source-hashes.json").write_text(json.dumps(hashes,indent=2)+"\n")
    with zipfile.ZipFile(args.output/"source.zip","w",zipfile.ZIP_DEFLATED) as archive:
        for p in sorted(files):
            archive.write(p,p.as_posix())
    cases=[(str(Path("output/gazebo")/name),str(Path("output/gazebo/surface-history-checks-2026-11-28")/name),str(args.output/name)) for name,_ in CASES]
    cases.append((str(prior),str(prior),str(args.output/prior.name)))
    with ProcessPoolExecutor(max_workers=3) as pool:
        results=list(pool.map(replay,cases))
    assert sum(r["checkpoints"] for r in results)==151
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in hashes.items())
    result=dict(passed=True,offline_only=True,fixed_denominator=1788,source_stable=True,
                changed_production_files=changes,new_production_module="drone_inspection/verification_views.py",
                unchanged_classifier_thresholds_and_flight_controls=True,
                checkpoints=151,chronological_routes=sum(r["chronological_routes"] for r in results),
                independent_routes=sum(r["independent_routes"] for r in results),ever_false_free=[],unsafe_routes=[],cases=results)
    (args.output/"summary.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result),flush=True)
