import tempfile
import unittest
from pathlib import Path

from drone_inspection.voxel_coverage import combined_evidence, ray_evidence, scan_evidence


class VoxelEvidenceTests(unittest.TestCase):
    def test_depth_edge_limit_truncates_only_free_evidence(self):
        start, end = (.25, .25, .25), (3.0, .25, .25)
        original, original_hit = ray_evidence(start, end, True, grid_faces=True)
        limited, hit = ray_evidence(start, end, True, grid_faces=True, free_range_m=1)
        self.assertEqual(hit, original_hit)
        self.assertIn((3, 0, 0), original)
        self.assertNotIn((3, 0, 0), limited)
        self.assertLess(limited, original)
        self.assertEqual(ray_evidence(start, end, True, grid_faces=True, free_range_m=99),
                         (original, original_hit))
        free, hit = ray_evidence(start, end, False, free_range_m=1)
        self.assertIsNone(hit)
        self.assertNotIn((3, 0, 0), free)

    def test_grid_face_places_short_return_on_far_side_of_surface(self):
        start, end = (0.25, 0.25, 0.25), (0.978, 0.25, 0.25)
        free, hit = ray_evidence(start, end, True, grid_faces=True)
        self.assertEqual(hit, (2, 0, 0))
        self.assertEqual(free, {(0, 0, 0), (1, 0, 0)})

    def test_surface_normal_resolves_return_near_two_grid_faces(self):
        start, end = (2.48, 6.58, 2.34), (3.49, 5.522, 2.72)
        _, without_normal = ray_evidence(start, end, True, grid_faces=True)
        free, with_normal = ray_evidence(start, end, True, grid_faces=True, face_axis=1)
        self.assertEqual(without_normal[1], 11)
        self.assertEqual(with_normal, (6, 10, 5))
        self.assertNotIn(with_normal, free)

    def test_grid_face_does_not_clear_beyond_an_overlong_return(self):
        free, hit = ray_evidence((1.75, 0.25, 0.25), (0.98, 0.25, 0.25), True, grid_faces=True)
        self.assertEqual(hit, (1, 0, 0))
        self.assertEqual(free, {(2, 0, 0), (3, 0, 0)})

    def test_surface_patch_assigns_occupied_edge_tile_without_extending_free_ray(self):
        start, end = (4.8036, 0.638, 0.942), (5.4958, 1.4976, 0.9357)
        free_before, hit_before = ray_evidence(start, end, True, grid_faces=True)
        free_after, hit_after = ray_evidence(start, end, True, grid_faces=True, surface_patch=(1, (10, 3, 1)))
        self.assertEqual(hit_before, (11, 3, 1))
        self.assertEqual(hit_after, (10, 3, 1))
        self.assertEqual(free_before, free_after)

    def test_grazing_surface_assignment_records_one_hit_without_free_cells(self):
        with tempfile.TemporaryDirectory() as directory:
            beams = Path(directory) / "beams.csv"
            beams.write_text("scan_time_ns,sensor_x_m,sensor_y_m,sensor_z_m,endpoint_x_m,endpoint_y_m,"
                             "endpoint_z_m,hit,surface_patch,surface_only\n"
                             "10,2.25,2.25,1.03,4.25,2.25,1.06,1,2/8/4/1,1\n", encoding="utf-8")
            self.assertEqual(list(scan_evidence(beams, grid_faces=True)), [(10, set(), {(8, 4, 1)})])

    def test_fuses_only_matching_airborne_timestamps_and_preserves_returns(self):
        header = "scan_time_ns,sensor_x_m,sensor_y_m,sensor_z_m,endpoint_x_m,endpoint_y_m,endpoint_z_m,hit\n"
        with tempfile.TemporaryDirectory() as directory:
            upper, lower = (Path(directory) / name for name in ("upper.csv", "lower.csv"))
            upper.write_text(header + "10,0.25,0.25,1.25,1.25,0.25,1.25,0\n", encoding="utf-8")
            lower.write_text(header + "10,0.25,0.25,0.25,1,0.25,1.25,1\n"
                             "11,0.25,0.25,0.25,3,0.25,0.25,0\n", encoding="utf-8")
            (time, free, hits), = combined_evidence(upper, 0.8, lower_beams=lower)
        self.assertEqual(time, 10)
        self.assertIn((0, 0, 0), free)
        self.assertIn((2, 0, 2), hits)
        self.assertNotIn((2, 0, 2), free)
        self.assertNotIn((5, 0, 0), free)

    def test_edge_graze_does_not_mark_voxel_free(self):
        start, end = (0.25, 0.01, 0.25), (1.25, 0.01, 0.25)
        self.assertEqual(ray_evidence(start, end, False), (set(), None))
        self.assertIn((1, 0, 0), ray_evidence(start, end, False, free_margin=0)[0])

    def test_return_at_grid_boundary_marks_far_side_in_both_directions(self):
        self.assertEqual(ray_evidence((0.25, 0.25, 0.25), (1, 0.25, 0.25), True),
                         ({(0, 0, 0), (1, 0, 0)}, (2, 0, 0)))
        self.assertEqual(ray_evidence((1.25, 0.25, 0.25), (0.5, 0.25, 0.25), True),
                         ({(2, 0, 0), (1, 0, 0)}, (0, 0, 0)))

    def test_diagonal_no_return_crosses_altitudes_without_claiming_corner_touches(self):
        self.assertEqual(ray_evidence((0.25, 0.25, 0.25), (1.25, 1.25, 1.25), False),
                         ({(0, 0, 0), (1, 1, 1), (2, 2, 2)}, None))
