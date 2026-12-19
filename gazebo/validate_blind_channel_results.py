"""Check completeness and source provenance of the six-capture offline audit."""
import argparse
import hashlib
import json
import zipfile
from pathlib import Path

from check_verification_detours import CASES


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audit", type=Path)
    args = parser.parse_args()
    output = args.audit / "completion-validation.json"
    if output.exists():
        raise FileExistsError(output)
    summaries = json.loads((args.audit / "summary.json").read_text())
    assert {r["source"] for r in summaries} == {source for source, _ in CASES}
    for source, baseline in CASES:
        expected = len(list((Path("output/gazebo") / baseline).glob("handoff_map-*.json")))
        rows = json.loads((args.audit / source / "checks.json").read_text())
        assert len(rows) == expected
        assert [r["checkpoint"] for r in rows] == list(range(1, expected + 1))
        for row in rows:
            assert not row["false_free"]
            if row["map_clear"] is not None:
                assert row["map_clear"] and row["clearance_m"] >= .15
                assert row["goal_within_budget"] is not False
    recorded = json.loads((args.audit / "source-hashes.json").read_text())
    production = {p: digest for p, digest in recorded.items() if p.startswith("drone_inspection/")}
    assert production and all(sha(Path(p)) == digest for p, digest in production.items())
    latest = Path("output/gazebo/lidar-east-wall-second-view-2026-11-24")
    flown = json.loads((latest / "source-hashes.json").read_text())
    changed = sorted(p for p, digest in flown.items() if sha(Path(p)) != digest)
    assert changed == ["drone_inspection/lidar_views.py", "drone_inspection/registered_handoff.py"]
    archives = {
        Path("output/handoff/2026-11-20/source-and-chat.zip"):
            "08e2de419c8fb0decf072a4ae8b6767be50b36be28e1284430e957a815d746ab",
        latest / "production-source.zip":
            "8634166f7fe095b6118396cdc15a0b7e0e211e3bb15bfdfcbe3c3f0302c04541",
    }
    checked = {}
    for path, expected in archives.items():
        assert sha(path) == expected
        with zipfile.ZipFile(path) as archive:
            assert archive.testzip() is None
        checked[str(path)] = expected
    result = dict(passed=True, offline_only=True, new_flight_started=False,
                  fixed_denominator=1788, checkpoints=sum(r["checkpoints"] for r in summaries),
                  proposed_routes=sum(r["proposed_routes"] for r in summaries),
                  detour_proposals=sum(r["detour_proposals"] for r in summaries),
                  followup_proposals=sum(r["followup_proposals"] for r in summaries),
                  minimum_geometry_clearance_m=min(r["minimum_geometry_clearance_m"] for r in summaries),
                  ever_false_free=[], stable_production_source_hashes=production,
                  production_changes_since_latest_flight=changed, preserved_archive_hashes=checked,
                  handoff_prompt_sha256=sha(Path("docs/handoff-prompt.md")))
    output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "stable_production_source_hashes"}, indent=2))


if __name__ == "__main__":
    main()
