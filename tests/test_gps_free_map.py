import csv
import unittest
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from drone_inspection.gps_free_map import (
    ReplayState, grazing_top_tile, grid_shift, matched_surface_patch, nearby_supported_plane,
    observed_surface_patch, provisional_wall_faces, register_beams, return_evidence, supported_face_axes,
    wall_segment_axis,
)
from drone_inspection.lidar_heading import corrections
from drone_inspection.planned_leg import mapping_evidence


def plane_rows(height, elevation_start=0):
    return [
        {"elevation_deg": 15 * (elevation_start + row), "bearing_deg": 3 * column,
         "endpoint_x_m": 0.12 * column, "endpoint_y_m": 0.12 * row, "endpoint_z_m": height}
        for row in range(3) for column in range(9)
    ]


class GridRegistrationTests(unittest.TestCase):
    def test_current_normal_cannot_resolve_ambiguous_history_below_range_support_threshold(self):
        start = (2.806709425917473, 3.5589801511571055, 1.5532107102118415)
        end = (3.5136270654013577, 2.9349072499439766, .9998432524151422)
        stale = (0, 1, (7, 5, 2))
        top = (2, -1, (7, 5, 1))
        with TemporaryDirectory() as directory:
            source, output = (Path(directory) / p for p in ("source.csv", "registered.csv"))
            fields = ("scan_time_ns", "elevation_deg", "bearing_deg", "range_m", "hit",
                      "sensor_x_m", "sensor_y_m", "sensor_z_m", "endpoint_x_m", "endpoint_y_m", "endpoint_z_m")
            with source.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(fields)
                writer.writerow((1, -30, -84, 1.0933504104614258, 1, *start, *end))
            with patch("drone_inspection.gps_free_map.grid_shift", return_value=(0, 0, 0)), \
                 patch("drone_inspection.gps_free_map.surface_axes", return_value=[((-2, -28), 2)]):
                register_beams(source, output, {1}, resolve_face_ties=True, track_surface_patches=True,
                               range_aware=True, neighboring_tiles=True, guard_depth_edges=True,
                               surface_normal_consistency=True, patch_counts=Counter({stale: 3, top: 3}))
            with output.open() as stream:
                row = next(csv.DictReader(stream))
            self.assertEqual(row["surface_axis"], "2")
            self.assertFalse(row["surface_patch"])
            self.assertFalse(row["rejected_surface_patch"])

    def test_recorded_top_normal_cannot_be_assigned_to_the_free_tile_above_it(self):
        start = (2.806709425917473, 3.5589801511571055, 1.5532107102118415)
        end = (3.5136270654013577, 2.9349072499439766, .9998432524151422)
        with TemporaryDirectory() as directory:
            source, output = (Path(directory) / p for p in ("source.csv", "registered.csv"))
            fields = ("scan_time_ns", "elevation_deg", "bearing_deg", "range_m", "hit",
                      "sensor_x_m", "sensor_y_m", "sensor_z_m", "endpoint_x_m", "endpoint_y_m", "endpoint_z_m")
            with source.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(fields)
                writer.writerow((1, -30, -84, 1.0933504104614258, 1, *start, *end))
            with patch("drone_inspection.gps_free_map.grid_shift", return_value=(0, 0, 0)), \
                 patch("drone_inspection.gps_free_map.surface_axes", return_value=[((-2, -28), 2)]):
                register_beams(source, output, {1}, resolve_face_ties=True, track_surface_patches=True,
                               range_aware=True, neighboring_tiles=True, guard_depth_edges=True,
                               surface_normal_consistency=True, patch_counts=Counter({(0, 1, (7, 5, 2)): 8}))
            _, free, hits = next(mapping_evidence(output))
            with output.open() as stream:
                row = next(csv.DictReader(stream))
            self.assertEqual(row["rejected_surface_patch"], "0/7/5/2")
            self.assertEqual(hits, {(7, 5, 1)})
            self.assertNotIn((7, 5, 2), hits)
            self.assertTrue(all(cell[2] >= 2 for cell in free))

    def test_verification_plan_prioritizes_achievable_confirmations(self):
        state = ReplayState()
        easy, demanding = (0, 0, 0), (1, 0, 0)
        state.history.free.update({easy: 100, demanding: 196})
        state.history.returns.update({easy: 1, demanding: 100})
        state.history.confirmations[easy] = 1
        state.clear_scans[demanding] = 196
        mixed = state.verification_plan({easy, demanding}, .5)
        self.assertEqual(mixed["hold_s"], 4)
        self.assertEqual(mixed["expected_confirmations"], 1)
        self.assertEqual(mixed["target_cells"], (easy,))
        self.assertEqual(mixed["required_free_scans"], 2)
        hard_only = state.verification_plan({demanding}, 4)
        self.assertEqual(hard_only["expected_confirmations"], 0)
        self.assertEqual(hard_only["hold_s"], 60)
        self.assertGreater(mixed["score"], hard_only["score"])
        state.history.returns[demanding] = 29
        sufficient = state.verification_plan({demanding}, 0)
        self.assertAlmostEqual(sufficient["hold_s"], 19.2)
        self.assertEqual(sufficient["expected_confirmations"], 1)
        empty = state.verification_plan(set(), 0)
        self.assertEqual(empty["score"], (0, 0))
        self.assertFalse(empty["target_cells"])

    def test_verification_counts_deficits_and_requires_separated_views(self):
        state = ReplayState()
        cell = (7, 2, 0)
        state.history.free[cell] = 196
        state.history.returns[cell] = 29
        state.clear_scans[cell] = 196
        self.assertEqual(state.required_free_scans(cell), 94)
        origin = (1.25, 1.25, 1.25)
        state.free_origins[cell] = origin
        self.assertFalse(state.verification_targets((1.74, 1.25, 1.25), {cell}))
        self.assertEqual(state.verification_targets((1.75, 1.25, 1.25), {cell}), {cell})
        state.firm_diverse_free.add(cell)
        state.firm_clear_scans[cell] = 196
        self.assertEqual(state.verification_targets(origin, {cell}), {cell})
        face = (0, 1, (8, 2, 0))
        state.wall_returns[cell, ((face,),)] = 1
        self.assertFalse(state.verification_targets(origin, {cell}))
        state.history.free[cell], state.history.returns[cell] = 30, 2
        state.clear_scans[cell], state.firm_clear_scans[cell] = 10, 40
        self.assertEqual(state.required_free_scans(cell), 20)
        state.wall_returns.clear()
        self.assertEqual(state.required_free_scans(cell), 0)
        state.history.returns[cell], state.history.confirmations[cell] = 1, 1
        self.assertEqual(state.required_free_scans(cell), 2)
        self.assertEqual(state.verification_targets(origin, {cell}), {cell})

    def test_depth_edge_guard_keeps_long_return_from_clearing_occluded_beam_cell(self):
        start = (8.518935, 6.341329, 2.052090)
        endpoints = ((-.001583, 5.587888, 2.092841), (.000028, 5.162905, 2.094896),
                     (4.040925, 5.477735, 2.075776))
        distances = (8.553862, 8.600133, 4.560584)
        fields = ("scan_time_ns", "elevation_deg", "bearing_deg", "range_m", "hit",
                  "sensor_x_m", "sensor_y_m", "sensor_z_m", "endpoint_x_m", "endpoint_y_m", "endpoint_z_m")
        with TemporaryDirectory() as directory:
            source, plain, guarded = (Path(directory) / name for name in ("source.csv", "plain.csv", "guarded.csv"))
            with source.open("w", newline="", encoding="utf-8") as file:
                writer = csv.writer(file)
                writer.writerow(fields)
                for bearing, distance, endpoint in zip((141, 144, 147), distances, endpoints):
                    writer.writerow((1, 0, bearing, distance, 1, *start, *endpoint))
            register_beams(source, plain, {1})
            register_beams(source, guarded, {1}, guard_depth_edges=True)
            _, original_free, original_hits = next(mapping_evidence(plain))
            _, guarded_free, guarded_hits = next(mapping_evidence(guarded))
            self.assertIn((3, 10, 4), original_free)
            self.assertNotIn((3, 10, 4), guarded_free)
            self.assertLessEqual(guarded_free, original_free)
            self.assertEqual(original_hits, guarded_hits)
            with guarded.open(encoding="utf-8") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual(float(rows[1]["free_range_m"]), distances[2] - .03)
            self.assertFalse(rows[2]["free_range_m"])

    def test_shallow_wall_support_keeps_the_local_planarity_requirement(self):
        start = (6.4, 6.8, 2.05)
        points = {(-1, 0): (5.51, 2.7, .9), (-1, 1): (5.51, 2.85, .9), (-1, 2): (5.51, 3.0, .9)}
        self.assertIsNone(wall_segment_axis(points, (-1, 1), start))
        self.assertEqual(wall_segment_axis(points, (-1, 1), start, minimum_incidence=.18), 0)
        points[-1, 2] = (5.55, 3.0, .9)
        self.assertIsNone(wall_segment_axis(points, (-1, 1), start, minimum_incidence=.18))

    def test_return_reassignment_preserves_single_hit_confirmations(self):
        cell, surface = (6, 4, 2), (7, 4, 2)
        state = ReplayState()
        state.history.returns.update({cell: 3, surface: 3})
        face = (0, 1, surface)
        state.wall_returns[cell, ((face,),)] = 2
        for _ in range(3):
            state.history.update({cell}, set())
        self.assertIn(cell, state.classify()[1])
        self.assertEqual(state.reconcile_walls({face: 8}), 2)
        self.assertIn(cell, state.classify()[0])
        state.history.update(set(), {cell})
        self.assertIn(cell, state.classify()[1])

    def test_explained_provisional_hit_restores_firm_view_evidence(self):
        cell, surface = (6, 4, 2), (7, 4, 2)
        state = ReplayState()
        state.history.returns.update({cell: 2, surface: 3})
        state.history.free[cell] = 40
        first, second = (1.25, 1.25, 1.25), (2.25, 1.25, 1.25)
        for i in range(31):
            state.history.update({cell}, set())
            state.observe_reconfirmation({cell}, set(), first if i < 20 else second)
        self.assertIn(cell, state.classify(True)[0])
        face = (0, 1, surface)
        state.history.update(set(), {cell})
        state.wall_returns[cell, ((face,),)] = 1
        state.observe_reconfirmation(set(), {cell}, second, provisional_hits={cell})
        self.assertIn(cell, state.classify(True)[1])
        self.assertEqual(state.reconcile_walls({face: 7}, reconfirm_conflicts=True), 0)
        self.assertIn(cell, state.classify(True)[1])
        self.assertEqual(state.reconcile_walls({face: 8}, reconfirm_conflicts=True), 1)
        self.assertIn(cell, state.classify(True)[0])
        state.history.update(set(), {cell})
        state.observe_reconfirmation(set(), {cell}, second)
        self.assertIn(cell, state.classify(True)[1])
        self.assertEqual(state.firm_clear_scans[cell], 0)

    def test_conflict_reconfirmation_requires_fresh_evidence_and_separated_views(self):
        cell = (3, 4, 2)
        state = ReplayState()
        state.history.free[cell] = 100
        state.history.returns[cell] = 2
        origin = (1.25, 1.25, 1.25)
        for _ in range(30):
            state.history.update({cell}, set())
            state.observe_reconfirmation({cell}, set(), origin)
        self.assertIn(cell, state.classify(True)[1])
        state.observe_reconfirmation({cell}, set(), (1.75, 1.25, 1.25))
        self.assertEqual(state.classify(True), ({cell}, set()))
        self.assertEqual(state.classify(), (set(), {cell}))
        state.history.update(set(), {cell})
        state.observe_reconfirmation(set(), {cell}, origin)
        self.assertEqual(state.classify(True), (set(), {cell}))
        self.assertNotIn(cell, state.diverse_free)
        self.assertNotIn(cell, state.free_origins)

    def test_repeated_obstacle_hits_and_missing_poses_prevent_reconfirmation(self):
        cell = (3, 4, 2)
        state = ReplayState()
        state.history.returns[cell] = 10
        for _ in range(30):
            state.history.update({cell}, set())
            state.observe_reconfirmation({cell}, set(), (1.25, 1.25, 1.25))
        state.observe_reconfirmation({cell}, set(), (2.25, 1.25, 1.25))
        self.assertEqual(state.classify(True), (set(), {cell}))
        state.history.free[cell] = 100
        self.assertEqual(state.classify(True), ({cell}, set()))
        state.history.update(set(), {cell})
        state.observe_reconfirmation(set(), {cell}, None)
        for _ in range(40):
            state.history.update({cell}, set())
            state.observe_reconfirmation({cell}, set(), None)
        self.assertEqual(state.classify(True), (set(), {cell}))

    def test_prior_heading_still_requires_fresh_support_and_expires(self):
        stamps = (1_000_000_000, 1_200_000_000, 1_400_000_000, 2_600_000_000)
        with TemporaryDirectory() as directory:
            beams = Path(directory) / "beams.csv"
            beams.write_text("scan_time_ns,pose_time_ns,sensor_z_m\n"
                             + "".join(f"{stamp},{stamp},1.5\n" for stamp in stamps), encoding="utf-8")
            with patch("drone_inspection.lidar_heading.wall_heading",
                       side_effect=[0.02, None, 0.025, None, None, None]) as match:
                self.assertEqual(list(corrections(beams, stamps[-1], use_prior=True)),
                                 [(stamps[0], 0.02), (stamps[1], 0.025)])
        self.assertEqual([call.kwargs["prior"] for call in match.call_args_list if "prior" in call.kwargs],
                         [0.02, 0.025])

    def test_removes_small_offset_of_a_supported_floor_plane(self):
        x, y, z = grid_shift(plane_rows(0.028))
        self.assertEqual((x, y), (0, 0))
        self.assertAlmostEqual(z, -0.028)

    def test_withholds_correction_when_plane_offsets_disagree(self):
        rows = plane_rows(0.028) + plane_rows(1.056, elevation_start=4)
        self.assertEqual(grid_shift(rows), (0, 0, 0))

    def test_leaves_an_off_grid_surface_in_place(self):
        self.assertEqual(grid_shift(plane_rows(0.12)), (0, 0, 0))

    def test_floor_and_upper_plane_can_confirm_a_larger_height_correction(self):
        floor = plane_rows(0.067)
        self.assertEqual(grid_shift(floor, pair_floor_height=True), (0, 0, 0))
        paired = floor + plane_rows(3.064, elevation_start=4)
        self.assertEqual(grid_shift(paired), (0, 0, 0))
        self.assertAlmostEqual(grid_shift(paired, pair_floor_height=True)[2], -0.0655)
        disagree = floor + plane_rows(3.024, elevation_start=4)
        self.assertEqual(grid_shift(disagree, pair_floor_height=True), (0, 0, 0))
        self.assertIsNone(grid_shift(disagree, pair_floor_height=True, verify_floor=True))
        self.assertIsNone(grid_shift(plane_rows(0.12), pair_floor_height=True, verify_floor=True))
        self.assertAlmostEqual(grid_shift(paired, pair_floor_height=True, verify_floor=True)[2], -0.0655)

    def test_grid_face_tie_uses_two_nearby_normal_estimates(self):
        target = (0, 0)
        points = {target: (3.50, 5.52, 2.74), (0, 1): (3.59, 5.52, 2.72),
                  (1, 1): (3.62, 5.53, 2.78)}
        neighbors = [((0, 1), 1), ((1, 1), 1)]
        with patch("drone_inspection.gps_free_map.surface_axes", return_value=neighbors):
            self.assertEqual(dict(supported_face_axes(points))[target], 1)
        with patch("drone_inspection.gps_free_map.surface_axes", return_value=neighbors[:1]):
            self.assertNotIn(target, dict(supported_face_axes(points)))

    def test_edge_match_requires_repeated_support_from_the_same_side(self):
        start = (4.775, 0.6043, 0.872)
        corner_return = (5.4989, 1.4989, 0.8556)
        front = observed_surface_patch(start, (5.41, 1.501, 0.85), 1)
        self.assertEqual(front, (1, 1, (10, 3, 1)))
        self.assertIsNone(observed_surface_patch(start, corner_return, 1))
        east = (0, -1, (10, 3, 1))
        self.assertIsNone(matched_surface_patch(start, corner_return, {front: 2, east: 8}))
        self.assertEqual(matched_surface_patch(start, corner_return, {front: 3, east: 8}), front)
        conflicting = (0, 1, (11, 3, 1))
        self.assertIsNone(matched_surface_patch(start, corner_return, {front: 3, conflicting: 3}))

    def test_coplanar_tiles_use_the_ray_plane_intersection(self):
        start, end = (2.4883, 6.5813, 2.325), (3.4854, 5.5203, 2.7153)
        left = (1, -1, (6, 10, 5))
        right = (1, -1, (7, 10, 5))
        self.assertEqual(matched_surface_patch(start, end, {left: 3, right: 3}), right)

    def test_range_aware_return_requires_one_same_side_supported_face(self):
        start, end = (1.355, 4.833, 1.054), (5.956, 0.083, 1.104)
        south_wall = (1, -1, (11, -1, 2))
        self.assertEqual(nearby_supported_plane(start, end, {south_wall: 8}), south_wall)
        self.assertIsNone(nearby_supported_plane(start, end, {south_wall: 7}))
        self.assertIsNone(nearby_supported_plane(start, end, {(1, 1, (11, 0, 2)): 8}))
        self.assertIsNone(nearby_supported_plane(start, end, {south_wall: 8, (0, 1, (12, 0, 2)): 8}))
        self.assertIsNone(nearby_supported_plane((5.8, 1, 1.104), end, {south_wall: 8}))

    def test_range_aware_edge_requires_a_unique_supported_neighbor(self):
        start, end = (1.355, 4.833, 1.054), (5.504, 0.083, 1.498)
        face = (1, -1, (10, -1, 2))
        other = (1, -1, (11, -1, 3))
        self.assertIsNone(nearby_supported_plane(start, end, {face: 8}, normal=1))
        self.assertEqual(nearby_supported_plane(start, end, {face: 8}, normal=1, neighboring_tiles=True), face)
        self.assertIsNone(nearby_supported_plane(start, end, {face: 8, other: 8}, normal=1, neighboring_tiles=True))

    def test_grazing_return_requires_independent_support_on_its_raised_tile(self):
        start, end = (2.25, 2.25, 1.03), (4.25, 2.25, 1.06)
        top = (2, -1, (8, 4, 1))
        self.assertEqual(grazing_top_tile(start, end, {top: 8}), top)
        self.assertIsNone(grazing_top_tile(start, end, {top: 7}))
        self.assertIsNone(grazing_top_tile(start, end, {(2, -1, (8, 5, 1)): 10}))
        self.assertIsNone(grazing_top_tile((2.25, 2.25, 1.5), end, {top: 8}))
        self.assertIsNone(grazing_top_tile(start, (4.25, 2.25, 1.10), {top: 8}))

    def test_platform_edge_accepts_contiguous_coplanar_support_without_clearing_past_return(self):
        start = (1.834745081804812, 1.8896020227667079, 2.05580398820498)
        end = (4.990144220177929, 4.500146353738666, 1.0018990026739745)
        left, right = (2, -1, (9, 8, 1)), (2, -1, (10, 8, 1))
        self.assertEqual(nearby_supported_plane(start, end, {left: 8, right: 8},
                                               neighboring_tiles=True), left)
        self.assertIsNone(nearby_supported_plane(start, end, {left: 7, right: 7},
                                                 neighboring_tiles=True))
        diagonal = (2, -1, (10, 9, 1))
        self.assertIsNone(nearby_supported_plane(start, end, {left: 8, diagonal: 8},
                                                 neighboring_tiles=True))
        with TemporaryDirectory() as directory:
            source, target = (Path(directory) / name for name in ("source.csv", "registered.csv"))
            fields = ("scan_time_ns", "elevation_deg", "bearing_deg", "range_m", "hit",
                      "sensor_x_m", "sensor_y_m", "sensor_z_m", "endpoint_x_m", "endpoint_y_m", "endpoint_z_m")
            with source.open("w", newline="") as file:
                writer = csv.writer(file)
                writer.writerow(fields)
                writer.writerow((1, -15, -3, 4.228734970092773, 1, *start, *end))
            register_beams(source, target, {1}, track_surface_patches=True, range_aware=True,
                           neighboring_tiles=True, patch_counts=Counter({left: 8, right: 8}))
            _, free, hits = next(mapping_evidence(target))
            self.assertEqual(hits, {left[2]})
            self.assertNotIn((10, 9, 1), hits)
            self.assertNotIn(left[2], free)
            self.assertTrue(all(cell[2] >= 2 for cell in free))

    def test_pending_grazing_evidence_leaves_the_voxel_blocked_when_a_scan_also_has_a_firm_hit(self):
        with TemporaryDirectory() as directory:
            beams = Path(directory) / "beams.csv"
            beams.write_text("scan_time_ns,sensor_x_m,sensor_y_m,sensor_z_m,endpoint_x_m,endpoint_y_m,"
                             "endpoint_z_m,hit,grazing_candidate\n"
                             "10,2.25,2.25,1.03,4.25,2.25,1.06,1,8/4/1\n"
                             "20,2.25,2.25,1.03,4.25,2.25,1.06,1,8/4/1\n"
                             "20,2.25,2.25,1.06,4.25,2.25,1.25,1,\n", encoding="utf-8")
            first, mixed = return_evidence(beams)
        self.assertEqual(first, (10, set(), {(8, 4, 2)}, {((8, 4, 2), ((8, 4, 1),))}, set()))
        self.assertEqual(mixed[2:], ({(8, 4, 2)}, set(), set()))

    def test_grazing_candidate_can_account_for_a_hit_across_one_grid_face(self):
        with TemporaryDirectory() as directory:
            beams = Path(directory) / "beams.csv"
            beams.write_text("scan_time_ns,sensor_x_m,sensor_y_m,sensor_z_m,endpoint_x_m,endpoint_y_m,"
                             "endpoint_z_m,hit,grazing_candidate\n"
                             "10,2.25,2.25,1.03,4.49,2.25,1.06,1,8/4/1\n"
                             "20,2.25,2.25,1.03,4.49,2.25,1.06,1,8/3/1\n", encoding="utf-8")
            adjacent, diagonal = return_evidence(beams)
        self.assertEqual(adjacent[2:], ({(9, 4, 2)}, {((9, 4, 2), ((8, 4, 1),))}, set()))
        self.assertEqual(diagonal[2:], ({(9, 4, 2)}, set(), set()))

    def test_new_top_support_retires_only_provisional_hits_above_an_occupied_tile(self):
        surface, clear, firm = (8, 4, 1), (8, 4, 2), (8, 5, 2)
        other_surface = (8, 5, 1)
        state = ReplayState()
        state.history.free.update({clear: 3, firm: 5})
        state.history.returns.update({surface: 2, other_surface: 3, clear: 2, firm: 3})
        state.grazing_returns.update({(clear, (surface, other_surface)): 2, (firm, (other_surface,)): 1})
        self.assertEqual(state.reconcile_grazing({surface: 8, other_surface: 7}), 0)
        state.history.returns[surface] += 1
        self.assertEqual(state.reconcile_grazing({surface: 8, other_surface: 9}), 3)
        self.assertEqual(state.history.classify(3, 3), ({clear}, {surface, other_surface, firm}))
        self.assertEqual(state.reconcile_grazing({surface: 9, other_surface: 10}), 0)

    def test_wall_candidate_requires_a_same_side_hit_on_one_plausible_plane(self):
        hit = (6, 4, 2)
        row = dict(sensor_x_m="2.75", sensor_y_m="1.25", sensor_z_m="1.25",
                   endpoint_x_m="3.468", endpoint_y_m="2.25", endpoint_z_m="1.25")
        self.assertEqual(provisional_wall_faces(row, hit), ((0, 1, (7, 4, 2)),))
        self.assertEqual(provisional_wall_faces(row, (7, 4, 2)), ())
        self.assertEqual(provisional_wall_faces(dict(row, endpoint_y_m="2.468"), hit), ())
        self.assertEqual(provisional_wall_faces(dict(row, surface_patch="0/6/4/2"), hit), ())

    def test_wall_repair_requires_unique_supported_attribution_for_all_returns_in_a_scan(self):
        source, left, right, second = (6, 4, 2), (7, 4, 2), (7, 5, 2), (7, 4, 1)
        face, alternative, other_ray = ((0, 1, cell) for cell in (left, right, second))
        state = ReplayState()
        state.history.free[source] = 3
        state.history.returns.update({source: 2, left: 3, right: 3, second: 3})
        state.wall_returns[source, ((face, alternative), (other_ray,))] = 2
        self.assertEqual(state.reconcile_walls({face: 8, alternative: 9, other_ray: 9}), 0)
        self.assertEqual(state.reconcile_walls({face: 8, other_ray: 7}), 0)
        state.grazing_returns[left, ((7, 4, 1),)] = 1
        self.assertEqual(state.reconcile_walls({face: 8, other_ray: 9}), 0)
        del state.grazing_returns[left, ((7, 4, 1),)]
        self.assertEqual(state.reconcile_walls({face: 8, other_ray: 9}), 2)
        self.assertEqual(state.history.classify(3, 3), ({source}, {left, right, second}))

    def test_reconfirmed_free_cell_cannot_support_another_return_reassignment(self):
        source, surface = (6, 4, 2), (7, 4, 2)
        state = ReplayState()
        state.history.free[surface] = 100
        state.history.returns.update({source: 2, surface: 3})
        state.clear_scans[surface] = 30
        state.diverse_free.add(surface)
        face = (0, 1, surface)
        state.wall_returns[source, ((face,),)] = 2
        self.assertEqual(state.reconcile_walls({face: 8}, reconfirm_conflicts=True), 0)
        self.assertEqual(state.reconcile_walls({face: 8}), 2)

    def test_known_free_cell_discards_its_surface_tile_and_cannot_relearn_it_in_the_same_batch(self):
        face = (2, -1, (0, 0, 1))
        counts = Counter({face: 8})
        tops = Counter({face[2]: 8})
        with TemporaryDirectory() as directory:
            root = Path(directory)
            source, output = root / "source.csv", root / "registered.csv"
            rows = [dict(row, scan_time_ns=1_000_000_000, hit="1",
                         sensor_x_m=.25, sensor_y_m=.25, sensor_z_m=1.5)
                    for row in plane_rows(1.0)]
            with source.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
            register_beams(source, output, {1_000_000_000}, track_surface_patches=True, patch_counts=counts,
                           top_support=tops, excluded_surface_cells={face[2]})
            with output.open() as stream:
                self.assertTrue(all(not row["surface_patch"] for row in csv.DictReader(stream)))
        self.assertNotIn(face, counts)
        self.assertNotIn(face[2], tops)
        self.assertTrue(counts)

    def test_formerly_confirmed_disputed_cell_cannot_relearn_occupied_surface_support(self):
        from drone_inspection.registered_handoff import surface_support_exclusions
        face = (2, -1, (0, 0, 1))
        snapshot = dict(free=[], blocked=[face[2]], ever_free=[face[2]])
        excluded = surface_support_exclusions(snapshot, include_ever_free=True)
        self.assertNotIn(face[2], surface_support_exclusions(snapshot))
        counts, tops = Counter({face: 8}), Counter({face[2]: 8})
        with TemporaryDirectory() as directory:
            source, output = (Path(directory) / p for p in ("source.csv", "registered.csv"))
            rows = [dict(row, scan_time_ns=1_000_000_000, hit="1",
                         sensor_x_m=.25, sensor_y_m=.25, sensor_z_m=1.5) for row in plane_rows(1.0)]
            with source.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
            register_beams(source, output, {1_000_000_000}, track_surface_patches=True, patch_counts=counts,
                           top_support=tops, excluded_surface_cells=excluded)
            _, free, hits = next(mapping_evidence(output))
            # Excluding support must retain the new direct occupied observation.
            self.assertIn(face[2], hits)
            self.assertNotIn(face[2], free)
        self.assertNotIn(face, counts)
        self.assertNotIn(face[2], tops)

    def test_firm_return_in_the_same_scan_prevents_pending_wall_hit(self):
        with TemporaryDirectory() as directory:
            beams = Path(directory) / "beams.csv"
            beams.write_text("scan_time_ns,sensor_x_m,sensor_y_m,sensor_z_m,endpoint_x_m,endpoint_y_m,"
                             "endpoint_z_m,hit\n"
                             "10,2.75,1.25,1.25,3.468,2.25,1.25,1\n"
                             "20,2.75,1.25,1.25,3.468,2.25,1.25,1\n"
                             "20,2.75,1.25,1.25,3.40,2.25,1.25,1\n", encoding="utf-8")
            exclusive, mixed = return_evidence(beams, repair_walls=True)
        cell, face = (6, 4, 2), (0, 1, (7, 4, 2))
        self.assertEqual(exclusive[2:], ({cell}, set(), {(cell, ((face,),))}))
        self.assertEqual(mixed[2:], ({cell}, set(), set()))

    def test_wall_segment_requires_neighbors_on_the_same_surface(self):
        points = {(0, 0): (5.10, 1.501, 0.7), (0, 1): (5.16, 1.499, 0.7), (0, 2): (5.22, 1.502, 0.7)}
        start = (4.80, 0.61, 0.7)
        self.assertEqual(wall_segment_axis(points, (0, 1), start), 1)
        points[(0, 2)] = (5.22, 1.53, 0.7)
        self.assertIsNone(wall_segment_axis(points, (0, 1), start))
