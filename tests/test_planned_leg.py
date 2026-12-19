import csv
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

from drone_inspection.conflict_trial import ScanHistory
from drone_inspection.planned_leg import (
    MappingState, captured_position, first_leg, landing_column_clear, point_segment_distance, read_capture,
    vertical_motion, write_coverage,
)
from drone_inspection.replay import MODEL
from drone_inspection.sitl_route import Flight, ned_delta


class PlannedLegTests(unittest.TestCase):
    def test_vertical_motion_rejects_a_brief_crossing_before_sustained_descent(self):
        segment = {"start_m": (1.24, 1.25, 1.25), "target_m": (1.25, 1.25, 0.75),
                   "vertical_grid_segment": True, "first_ramp_setpoint_ns": 100_000_000,
                   "position_at_first_setpoint_m": (1.24, 1.25, 1.25), "settled_ns": 600_000_000}
        poses = [(t * 1_000_000, (1.25, 1.25, z)) for t, z in
                 ((140, 1.22), (180, 1.24), (250, 1.22), (350, 1.18), (410, 1.12), (600, 0.76))]
        result, = vertical_motion([segment], poses)
        self.assertEqual(result["setpoint_to_motion_sim_s"], 0.15)
        self.assertAlmostEqual(result["sampled_altitude_change_m"], -0.49)

    def test_live_pose_uses_complete_sample_before_telemetry_timestamp(self):
        messages = [{"header": {"stamp": {"nsec": stamp}},
                     "pose": [{"name": MODEL, "position": {"x": x}}]}
                    for stamp, x in ((20_000_000, 1), (40_000_000, 2))]
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            lines = "\n".join(map(json.dumps, messages)) + "\n{"
            (run / "poses.jsonl").write_text(lines, encoding="utf-8")
            self.assertEqual(captured_position(run, 35_000_000), (1, 0, 0))
            self.assertEqual(captured_position(run, 45_000_000), (2, 0, 0))
            self.assertIsNone(captured_position(run, 75_000_000))

    def test_second_plan_holds_the_first_destination_and_records_a_held_leg(self):
        flight = Flight.__new__(Flight)
        start, destination = (0, 0, -1.25), (2, 0, -1.25)
        updated_map = MappingState(accepted_scans=12)
        flight.planned_leg = Mock(side_effect=((destination, updated_map), None))
        world = Path(__file__).resolve().parents[1] / "gazebo/worlds/partitioned_inspection.sdf"
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            flight.planned_sortie(start, run, world, 2)
            manifest = json.loads((run / "planner_sortie.json").read_text(encoding="utf-8"))
        self.assertEqual([call.args[0] for call in flight.planned_leg.call_args_list], [start, destination])
        self.assertIs(flight.planned_leg.call_args_list[1].args[-1], updated_map)
        self.assertEqual(manifest, {"requested_legs": 2, "legs": ["legs/01", "legs/02"]})

    def test_capture_cursor_leaves_future_and_partial_messages_for_next_batch(self):
        first, second, third = [{"header": {"stamp": {"nsec": t}}} for t in (10, 20, 30)]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "scans.jsonl"
            partial = json.dumps(third)
            path.write_text("\n".join(map(json.dumps, (first, second))) + "\n" + partial[:-1], encoding="utf-8")
            messages, offset = read_capture(path, 0, 15)
            self.assertEqual(messages, [first])
            messages, offset = read_capture(path, offset, 30)
            self.assertEqual(messages, [second])
            with path.open("a", encoding="utf-8") as file:
                file.write(partial[-1] + "\n")
            self.assertEqual(read_capture(path, offset, 30)[0], [third])

    def test_coverage_separates_traversal_from_observation(self):
        history = ScanHistory()
        for _ in range(3):
            history.update({(0, 1, 0)}, {(1, 1, 0)})
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            observed = ((0.25, 0.25, 0.25), (0.75, 0.25, 0.25))
            traversed = write_coverage(run, (1, 1, 0.5), observed, history, {(0, 1, 0)})
            with (run / "planner_leg_voxels.csv").open(newline="", encoding="utf-8") as file:
                rows = {(float(row["x_m"]), float(row["y_m"])): row for row in csv.DictReader(file)}
            self.assertEqual(traversed, {(0, 0, 0), (1, 0, 0)})
            self.assertEqual(rows[0.25, 0.25]["state_at_survey_end"], "unknown")
            self.assertEqual(rows[0.25, 0.25]["traversed_during_leg"], "1")
            self.assertEqual(rows[0.25, 0.75]["state_at_survey_end"], "free")
            self.assertEqual(rows[0.25, 0.75]["traversed_during_leg"], "0")
            self.assertEqual(rows[0.75, 0.75]["state_at_survey_end"], "return")

    def test_first_leg_keeps_the_connector_and_stops_at_the_turn(self):
        hover = (1.28, 1.29, 1.38)
        start, middle, turn = ((1.25, y, 1.25) for y in (1.25, 1.75, 2.25))
        goal = (1.25, 2.25, 1.75)
        self.assertEqual(first_leg((hover, start, middle, turn, goal)), (hover, start, turn))
        self.assertEqual(first_leg((start, middle, turn, goal)), (start, turn))

    def test_landing_guard_covers_the_whole_leg(self):
        leg = ((1.25, 1.25, 2.25), (1.25, 4.25, 2.25))
        beneath = ((1.0, 2.0, 0.0), (1.5, 2.5, 0.5))
        beside = ((2.0, 2.0, 0.0), (2.5, 2.5, 0.5))
        self.assertFalse(landing_column_clear(leg, (beneath,)))
        self.assertTrue(landing_column_clear(leg, (beside,)))

    def test_tracking_distance_includes_departure_and_arrival_overshoot(self):
        start, end = (1, 1, 1), (1, 3, 1)
        self.assertAlmostEqual(point_segment_distance((1.1, 2, 1), start, end), 0.1)
        self.assertAlmostEqual(point_segment_distance((1, 3.2, 1), start, end), 0.2)

    def test_world_offsets_use_north_east_and_down_in_px4(self):
        self.assertEqual(ned_delta((1, 2, 3)), (2, 1, -3))
