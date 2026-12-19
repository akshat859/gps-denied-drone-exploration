"""Validate and freeze the offline view-stability experiment and its limits."""
import hashlib
import json
import zipfile
from pathlib import Path


def digest(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def main():
    root = Path("output/gazebo/view-stability-2026-11-28")
    output = root / "completion-validation.json"
    archive_path = root / "analysis-source.zip"
    assert not output.exists() and not archive_path.exists()
    flight = Path("output/gazebo/lidar-east-wall-history-half-speed-2026-11-28")
    production = json.loads((flight / "source-hashes.json").read_text())
    assert len(production) == 31 and all(digest(p) == h for p,h in production.items())
    assert digest(flight / "production-source.zip") == "e8d9ac38de83f49310b20507db0b8958f6d1024be67481541e0113e870c0918f"
    preserved = {
        "docs/handoff-prompt.md": "b89acb6afd0c14a567a03c3880b76a5593bc31eeff947d8541ae509b52e13a4b",
        "output/handoff/2026-11-20/source-and-chat.zip": "08e2de419c8fb0decf072a4ae8b6767be50b36be28e1284430e957a815d746ab",
        "output/gazebo/lidar-east-wall-second-view-2026-11-24/production-source.zip": "8634166f7fe095b6118396cdc15a0b7e0e211e3bb15bfdfcbe3c3f0302c04541",
    }
    assert all(digest(p) == h for p,h in preserved.items())
    batch = root / "seven-capture-05cm-025deg"
    frozen = json.loads((batch / "source-hashes.json").read_text())
    assert all(digest(p) == h for p,h in frozen.items())
    with zipfile.ZipFile(batch / "source.zip") as archive:
        assert archive.testzip() is None
        # zipfile strips a leading slash from the batch script's absolute path.
        assert all(hashlib.sha256(archive.read(p.lstrip("/"))).hexdigest() == h for p,h in frozen.items())
    summary = json.loads((batch / "summary.json").read_text())
    assert summary["maps"] == 151 and summary["nominal_routes_reproduced"] == summary["candidate_routes"] == 145
    assert not summary["unsafe_routes"]
    for case in summary["cases"]:
        folder = batch / case["run"]
        inputs = json.loads((folder / "input-hashes.json").read_text())
        assert all(digest(p) == h for p,h in inputs.items())
        rows = json.loads((folder / "checks.json").read_text())
        assert len(rows) == case["maps"]
        assert not case["lost_routes"] and not case["unsafe_candidate_routes"]
        for row in rows:
            candidate = row["candidate"]
            if candidate and candidate["path_m"]:
                assert candidate["checks"]["map_clear"] and candidate["checks"]["clearance_m"] >= .15
                assert candidate["checks"]["goal_within_budget"] is not False
            if candidate:
                assert candidate["classification_changed"] is False
    for name in ("combined-earlier-10.json", "combined-earlier-11.json", "combined-late-replacement.json",
                 "combined-earlier-10-conservative.json"):
        result = json.loads((root / name).read_text())
        assert result["samples"] == 729 and result["all_targets_pass_all_samples"]
    failure = json.loads((root / "combined-generic-opportunity-10.json").read_text())
    assert failure["samples"] == 729 and not failure["all_targets_pass_all_samples"]
    assert {tuple(r["voxel"]):r["passing_samples"] for r in failure["target_pass_counts"]}[(8,2,1)] == 728
    onward = json.loads((root / "short-view-onward-check.json").read_text())
    assert onward["onward_distance_m"] <= onward["onward_budget_m"]
    assert onward["whole_section_reserved_m"] == 3 and onward["onward_geometry_clearance_m"] >= .15
    opportunities = json.loads((root / "early-exploration-opportunities.json").read_text())
    assert opportunities["target_coordinates_not_hardcoded"]
    candidates = [r for r in opportunities["rows"] if r["candidate_found"]]
    assert len(candidates) == 8
    assert all(r["local_distance_m"] <= 3 and r["onward_distance_m"] <= r["onward_budget_after_reservation_m"]
               and r["local_geometry_clearance_m"] >= .15 and r["onward_geometry_clearance_m"] >= .15 for r in candidates)
    sources = [Path("gazebo") / name for name in (
        "audit_settled_pose_variation.py", "verification_stability.py", "check_view_stability.py",
        "batch_view_stability.py", "audit_combined_view_samples.py", "check_early_verification_opportunity.py",
        "validate_view_stability.py")]
    sources.append(Path("tests/test_view_stability.py"))
    hashes = {p.as_posix():digest(p) for p in sources}
    with zipfile.ZipFile(archive_path, "w", zipfile.ZIP_DEFLATED) as archive:
        for p in sources:
            archive.write(p, p.as_posix())
    with zipfile.ZipFile(archive_path) as archive:
        assert archive.testzip() is None
    (root / "analysis-source-hashes.json").write_text(json.dumps(hashes, indent=2) + "\n")
    result = dict(passed=True, offline_only=True, live_policy_promoted=False,
                  fixed_denominator=1788, maps_checked=151, nominal_routes_reproduced=145,
                  candidate_routes_audited=145, unsafe_routes=[], input_hashes_unchanged=True,
                  production_files_unchanged=31, preserved_hashes=preserved,
                  observed_regression_result=dict(command="python3 -m unittest discover -q", tests=139, result="OK"),
                  short_earlier_view_combined_samples_passed=729,
                  generic_view_combined_failure_preserved=True,
                  generic_independent_early_opportunities=8,
                  analysis_source_sha256=digest(archive_path),
                  report_sha256=digest("docs/view-stability-2026-11-28.md"),
                  latest_flown_confirmed=1776, best_flown_confirmed=1785,
                  no_new_flight_or_coverage_gain=True,
                  promotion_limitations=["axial screen misses one combined-pose case", "early opportunities are independent proposals, not a stateful capped detour policy"])
    output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
