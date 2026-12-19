"""Chronologically audit surface-normal consistency on preserved observations."""
import argparse
import ast
import csv
import hashlib
import json
import sys
import zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_verification_detours import CASES, audit_snapshot
from drone_inspection.multilevel import read_room, free_voxels
from drone_inspection.registered_handoff import build_snapshot


def replay(case):
    source, original_baseline, baseline_root, output, policy = case
    run = Path("output/gazebo") / source
    target = Path(output) / source
    target.mkdir()
    baseline = Path(baseline_root) / source
    room, obstacles = read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    reference = free_voxels(room, obstacles)
    assert len(reference) == 1788
    rows = []
    with TemporaryDirectory(prefix="inspection-surface-normals-") as scratch:
        for old_path in sorted(baseline.glob("handoff_map-*.json")):
            checkpoint = int(old_path.stem.rsplit("-", 1)[1])
            old = json.loads(old_path.read_text())
            snap = build_snapshot(run, Path(scratch), checkpoint, map_dir=target,
                                  surface_normal_consistency=policy == "normal-veto",
                                  ever_free_surface_exclusion=policy == "ever-free")
            with (Path(scratch) / "handoff_registered_beams.csv").open() as stream:
                rejected = sum(bool(r.get("rejected_surface_patch")) for r in csv.DictReader(stream))
            (target / old_path.name).write_text(json.dumps(snap, indent=2) + "\n")
            new_free, old_free = (set(map(tuple, s["free"])) for s in (snap, old))
            false = set(map(tuple, snap["ever_free"])) - reference
            assert not false, (source, checkpoint, false)
            assert (3, 10, 4) not in set(map(tuple, snap["ever_free"]))
            row = dict(checkpoint=checkpoint, confirmed=len(new_free & reference), false_free=[],
                       rejected_surface_associations=rejected,
                       gained_free=sorted(new_free - old_free), lost_free=sorted(old_free - new_free),
                       **audit_snapshot(snap, room, obstacles))
            rows.append(row)
            (target / "checks.json").write_text(json.dumps(rows, indent=2) + "\n")
            print(json.dumps(dict(source=source, **row)), flush=True)
    expected = len(list((Path("output/gazebo") / original_baseline).glob("handoff_map-*.json")))
    assert len(rows) == expected
    result = dict(source=source, policy=policy, checkpoints=len(rows), final=rows[-1]["confirmed"],
                  baseline_final=len(set(map(tuple, old["free"])) & reference),
                  final_gained=rows[-1]["gained_free"], final_lost=rows[-1]["lost_free"],
                  ever_false_free=[], proposed_routes=sum(r["map_clear"] is not None for r in rows),
                  detour_proposals=sum("resume_goal" in r for r in rows),
                  followup_proposals=sum("followup_goal" in r for r in rows),
                  minimum_geometry_clearance_m=min(r["clearance_m"] for r in rows if r["clearance_m"] is not None))
    (target / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


def unchanged_evidence_rules(archive_path):
    class StripHistoryConfiguration(ast.NodeTransformer):
        def visit_FunctionDef(self, node):
            self.generic_visit(node)
            kept = [(arg, default) for arg, default in zip(node.args.kwonlyargs, node.args.kw_defaults)
                    if arg.arg != "ever_free_surface_exclusion"]
            node.args.kwonlyargs = [a for a,_ in kept]
            node.args.kw_defaults = [d for _,d in kept]
            return node

        def visit_Assign(self, node):
            if any(isinstance(t, ast.Attribute) and t.attr == "ever_free_surface_exclusion" for t in node.targets):
                return None
            return self.generic_visit(node)

        def visit_Dict(self, node):
            self.generic_visit(node)
            kept = [(k,v) for k,v in zip(node.keys,node.values)
                    if not isinstance(k,ast.Constant) or k.value != "ever_free_surface_exclusion"]
            node.keys = [k for k,_ in kept]
            node.values = [v for _,v in kept]
            return node

        def visit_Expr(self, node):
            call = node.value
            if (isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
                    and call.func.attr == "add_argument" and call.args
                    and isinstance(call.args[0], ast.Constant)
                    and call.args[0].value == "--ever-free-surface-exclusion"):
                return None
            return self.generic_visit(node)

        def visit_Call(self, node):
            self.generic_visit(node)
            node.keywords = [k for k in node.keywords if k.arg != "ever_free_surface_exclusion"]
            return node

        def visit_BoolOp(self, node):
            self.generic_visit(node)
            node.values = [v for v in node.values if not (isinstance(v, ast.Attribute)
                           and isinstance(v.value, ast.Name) and v.value.id == "args"
                           and v.attr == "ever_free_surface_exclusion")]
            return node.values[0] if len(node.values) == 1 else node

    with zipfile.ZipFile(archive_path) as archive:
        for name in archive.namelist():
            if name.endswith("/gps_free_map.py"):
                before = ast.parse(archive.read(name))
                after = ast.parse(Path(name).read_text())
                def unchanged(tree):
                    return [ast.dump(n, include_attributes=False) for n in tree.body
                            if getattr(n, "name", None) not in ("register_beams", "matched_surface_patch")]
                assert unchanged(before) == unchanged(after), "classifier/constants changed"
            elif name.endswith("/gps_denied_hover.py"):
                before = ast.parse(archive.read(name))
                after = StripHistoryConfiguration().visit(ast.parse(Path(name).read_text()))
                assert ast.dump(before,include_attributes=False) == ast.dump(after,include_attributes=False), \
                    "flight controls/checks changed beyond configuration"
            elif not name.endswith("/registered_handoff.py"):
                assert archive.read(name) == Path(name).read_bytes(), name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--policy", choices=("normal-veto", "ever-free"), default="normal-veto")
    args = parser.parse_args()
    unchanged_evidence_rules(args.baseline / "production-source.zip")
    args.output.mkdir(parents=True, exist_ok=False)
    files = [*Path("drone_inspection").glob("*.py"), *Path("gazebo").glob("*.py"),
             *Path("gazebo").glob("*.sh"), *Path("gazebo/worlds").glob("*.sdf")]
    hashes = {p.as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}
    (args.output / "source-hashes.json").write_text(json.dumps(hashes, indent=2) + "\n")
    with ProcessPoolExecutor(max_workers=3) as pool:
        summaries = list(pool.map(replay, ((a,b,str(args.baseline),str(args.output),args.policy) for a,b in CASES)))
    stable = all(hashlib.sha256(Path(p).read_bytes()).hexdigest() == digest
                 for p,digest in hashes.items() if p.startswith("drone_inspection/"))
    assert stable
    (args.output / "summary.json").write_text(json.dumps(summaries, indent=2) + "\n")
    (args.output / "completion-validation.json").write_text(json.dumps(dict(
        passed=True, policy=args.policy, offline_only=True, fixed_denominator=1788, stable_production_source=True,
        unchanged_classifier_and_thresholds=True, unchanged_depth_edge_protection=True,
        checkpoints=sum(r["checkpoints"] for r in summaries),
        proposed_routes=sum(r["proposed_routes"] for r in summaries), ever_false_free=[],
        minimum_geometry_clearance_m=min(r["minimum_geometry_clearance_m"] for r in summaries)), indent=2) + "\n")
    print(json.dumps(summaries), flush=True)


if __name__ == "__main__":
    main()
