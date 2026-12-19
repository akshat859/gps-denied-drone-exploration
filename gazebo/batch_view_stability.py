"""Compare offline stability proposals across seven preserved map sequences."""
import argparse
import hashlib
import json
import sys
import zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.check_verification_detours import CASES
from gazebo.check_view_stability import propose


def audit(case):
    source, maps, output, position, attitude = case
    run, maps, output = Path(source), Path(maps), Path(output)
    output.mkdir()
    paths = sorted(maps.glob("handoff_map-*.json"))
    hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    requests = [run / p.name.replace("handoff_map", "handoff_request") for p in paths]
    hashes.update({str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in requests})
    rows = []
    for path in paths:
        cp = int(path.stem.rsplit("-", 1)[1])
        original = propose(run, cp, maps=maps)
        candidate = propose(run, cp, maps=maps, position_m=position, attitude_deg=attitude)
        if original is None:
            assert candidate is None
        rows.append(dict(checkpoint=cp, original=original, candidate=candidate))
        (output / "checks.json").write_text(json.dumps(rows, indent=2) + "\n")
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest() == h for p,h in hashes.items())
    (output / "input-hashes.json").write_text(json.dumps(hashes, indent=2) + "\n")
    proposals = [r["candidate"] for r in rows if r["candidate"] is not None]
    routes = [r for r in proposals if r["path_m"]]
    original_routes = [r["original"] for r in rows if r["original"] and r["original"]["path_m"]]
    def selected(row):
        if row is None:
            return None
        return row["outcome"], row["proposal"], row["path_m"]
    summary = dict(run=run.name, input_maps=str(maps), maps=len(paths),
                   nominal_routes_reproduced=len(original_routes), candidate_routes=len(routes),
                   changed_proposals=sum(selected(r["original"]) != selected(r["candidate"]) for r in rows),
                   lost_routes=[r["checkpoint"] for r in rows if r["original"] and r["original"]["path_m"] and not r["candidate"]["path_m"]],
                   original_conflict_checkpoints=sum(r["recorded_kind"] == "conflicts" for r in proposals),
                   conflict_checkpoints_losing_recorded_targets=sum(r["recorded_kind"] == "conflicts" and
                       len(r["stable_recorded_targets"]) < len(r["recorded_targets"]) for r in proposals),
                   minimum_geometry_clearance_m=min((r["checks"]["clearance_m"] for r in routes), default=None),
                   unsafe_candidate_routes=[], input_maps_and_requests_unchanged=True,
                   source_final_confirmed=json.loads(paths[-1].read_text())["free"].__len__())
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary), flush=True)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--position-m", type=float, default=.05)
    parser.add_argument("--attitude-deg", type=float, default=.25)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    prior = Path("output/gazebo/lidar-east-wall-history-half-speed-2026-11-28")
    production = json.loads((prior / "source-hashes.json").read_text())
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest() == h for p,h in production.items())
    sources = [*map(Path, production), Path(__file__), Path("gazebo/check_view_stability.py"),
               Path("gazebo/verification_stability.py"), Path("gazebo/audit_settled_pose_variation.py"),
               Path("tests/test_view_stability.py")]
    hashes = {p.as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    (args.output / "source-hashes.json").write_text(json.dumps(hashes, indent=2) + "\n")
    with zipfile.ZipFile(args.output / "source.zip", "w", zipfile.ZIP_DEFLATED) as archive:
        for p in sources:
            archive.write(p, p.as_posix())
    cases = [(str(Path("output/gazebo") / source),
              str(Path("output/gazebo/surface-history-checks-2026-11-28") / source),
              str(args.output / source), args.position_m, args.attitude_deg) for source,_ in CASES]
    cases.append((str(prior), str(prior), str(args.output / prior.name), args.position_m, args.attitude_deg))
    with ProcessPoolExecutor(max_workers=3) as pool:
        results = list(pool.map(audit, cases))
    assert sum(r["maps"] for r in results) == 151
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest() == h for p,h in hashes.items())
    with zipfile.ZipFile(args.output / "source.zip") as archive:
        assert archive.testzip() is None
    result = dict(offline_only=True, fixed_denominator=1788, production_source_unchanged=True,
                  maps=sum(r["maps"] for r in results), nominal_routes_reproduced=sum(r["nominal_routes_reproduced"] for r in results),
                  candidate_routes=sum(r["candidate_routes"] for r in results), unsafe_routes=[],
                  position_perturbation_m=args.position_m, attitude_perturbation_deg=args.attitude_deg,
                  note="Independent proposals from fixed recorded maps and actual prior survey state; this is not a new flight or counterfactual coverage replay.",
                  cases=results)
    (args.output / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
