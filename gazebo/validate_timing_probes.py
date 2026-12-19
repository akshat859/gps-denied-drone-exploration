"""Preserve strict probe scores and verify their source/archive provenance."""
import argparse
import hashlib
import json
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    for run in args.runs:
        output = run / "probe-validation.json"
        if output.exists():
            raise FileExistsError(output)
        hashes = json.loads((run / "source-hashes.json").read_text())
        assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest() == h for p,h in hashes.items())
        with zipfile.ZipFile(run / "production-source.zip") as archive:
            assert archive.testzip() is None and set(archive.namelist()) == set(hashes)
            assert all(hashlib.sha256(archive.read(p)).hexdigest() == h for p,h in hashes.items())
        report = json.loads((run / "leg_report.json").read_text())
        assert report["landed_and_disarmed"] and not (report["gps_fused"] or report["gps_aiding_enabled"])
        assert report["external_position_fused_throughout"] and report["invalid_local_position_samples"] == 0
        assert report["maximum_distance_to_leg_m"] <= .15
        assert report["minimum_sampled_airframe_clearance_m"] >= .15
        assert "Setting simulation speed factor: 0.5" in (run / "px4.log").read_text()
        sensor = ET.parse(run / "models/x500_lidar_2d/lidar.sdf").find(".//sensor[@name='inspection_lidar_3d']")
        bearings = int(sensor.find("ray/scan/horizontal/samples").text)
        assert bearings == 91
        if report["test"] == "reference_wall_turn":
            turn = report["turn"]
            assert not report["passed"] and not turn["passed"]
            assert max(turn["maximum_wall_match_gap_s"].values()) < .4
            assert turn["both_wall_matches_recovered"] and turn["maximum_excursion_m"] <= .15
            qualification = "failed required >=0.400 s wall-match-loss exercise; preserved without override"
        else:
            assert report["test"] == "three_axis_leg" and report["passed"]
            qualification = "passed original 3D-leg score"
        result = dict(source_fixed=True, files_checked=len(hashes), archive_crc_and_hashes_match=True,
                      configured_simulation_speed_factor=.5, diagnostic_sensor_bearings=bearings,
                      test=report["test"], original_score_passed=report["passed"], qualification=qualification,
                      landed_and_disarmed=True, gps_fused=False,
                      maximum_path_deviation_m=report["maximum_distance_to_leg_m"],
                      minimum_airframe_clearance_m=report["minimum_sampled_airframe_clearance_m"],
                      source_archive_sha256=hashlib.sha256((run / "production-source.zip").read_bytes()).hexdigest())
        output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
