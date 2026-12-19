import csv
import math
import tempfile
import unittest
from pathlib import Path

from drone_inspection.replay import MODEL, ogre2_face_size, ogre2_pixel_ray, on_cube_face_boundary, replay
from drone_inspection.self_returns import calibrated_lower_return


class ReplayTests(unittest.TestCase):
    def test_lower_calibration_keeps_nearby_directions_and_different_ranges(self):
        self.assertTrue(calibrated_lower_return(45, 0, 0.25))
        self.assertFalse(calibrated_lower_return(45, 3, 0.25))
        self.assertFalse(calibrated_lower_return(45, 0, 0.3))

    def test_cube_boundary_checks_the_two_dominant_axes(self):
        self.assertTrue(on_cube_face_boundary((0, -math.sqrt(0.5), math.sqrt(0.5))))
        self.assertFalse(on_cube_face_boundary((1, 0, 0)))
        self.assertFalse(on_cube_face_boundary((0.85, 0.2, 0.2)))

    def test_ogre2_uses_first_pass_face_size_and_pixel_centers(self):
        scan = {"count": 91, "angleMin": -2.356195, "angleMax": 2.356195,
                "verticalCount": 11, "verticalAngleMin": -1.3, "verticalAngleMax": 1.3}
        self.assertEqual(ogre2_face_size(scan), 128)
        self.assertEqual(ogre2_face_size(dict(scan, count=1080)), 512)
        x, y, z = ogre2_pixel_ray((1, 0, 0), 128)
        self.assertAlmostEqual(y / x, -1 / 128)
        self.assertAlmostEqual(z / x, -1 / 128)
        self.assertAlmostEqual(math.hypot(x, y, z), 1)

    def test_steady_pose_projection_rejects_turns_and_accepts_equivalent_quaternions(self):
        positions = ((0, {"w": 1}), (100, {"w": -1}),
                     (200, {"w": math.sqrt(0.5), "z": math.sqrt(0.5)}))
        poses = [{"header": {"stamp": {"nsec": time * 1_000_000}},
                  "pose": [{"name": MODEL, "orientation": attitude}]} for time, attitude in positions]
        scans = [{"header": pose["header"], "frame": "link", "angleStep": 0.1,
                  "rangeMax": 5, "count": 2, "ranges": [2, 2]} for pose in poses]
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "beams.csv"
            paired, total, *_ = replay(poses, scans, output, steady_poses=True)
            with output.open(newline="", encoding="utf-8") as file:
                times = {int(row["scan_time_ns"]) for row in csv.DictReader(file)}
        self.assertEqual((paired, total), (1, 3))
        self.assertEqual(times, {100_000_000})

    def test_projects_lower_scan_from_its_own_mount(self):
        stamp = {"stamp": {"nsec": 40_000_000}}
        poses = [{"header": stamp, "pose": [{"name": MODEL, "orientation": {"w": 1}}]}]
        scan = {"header": stamp, "frame": "inspection_lidar_lower", "angleStep": 0.1,
                "rangeMax": 5, "count": 2, "ranges": [2, 2]}
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "beams.csv"
            replay(poses, [scan], output, lower_view=True)
            with output.open(newline="", encoding="utf-8") as file:
                first = next(csv.DictReader(file))
        self.assertAlmostEqual(float(first["sensor_z_m"]), 0.14)
        self.assertAlmostEqual(float(first["endpoint_x_m"]), 2.32)

    def test_lower_forward_sector_discards_upward_and_rear_rays(self):
        stamp = {"stamp": {"nsec": 40_000_000}}
        poses = [{"header": stamp, "pose": [{"name": MODEL, "orientation": {"w": 1}}]}]
        scan = {"header": stamp, "frame": "inspection_lidar_lower", "angleMin": -2,
                "angleStep": 1, "rangeMax": 5, "count": 5, "verticalCount": 3,
                "verticalAngleMin": -0.5, "verticalAngleStep": 0.5, "ranges": [2] * 15}
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "beams.csv"
            replay(poses, [scan], output, lower_view=True, lower_forward_sector=True)
            with output.open(newline="", encoding="utf-8") as file:
                rows = list(csv.DictReader(file))
        self.assertEqual(len(rows), 6)
        self.assertTrue(all(float(row["elevation_deg"]) <= 0 and abs(float(row["bearing_deg"])) <= 90
                            for row in rows))

    def test_self_return_filter_drops_the_whole_ray_and_retains_a_farther_hit(self):
        stamp = {"stamp": {"nsec": 40_000_000}}
        poses = [{"header": stamp, "pose": [{"name": MODEL, "orientation": {"w": 1}}]}]
        scan = {"header": stamp, "frame": "link", "angleMin": math.pi / 2, "angleStep": 0.01,
                "rangeMin": 0.1, "rangeMax": 5, "count": 2, "verticalAngleMin": -math.pi / 6,
                "ranges": [0.125, 2]}
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "beams.csv"
            replay(poses, [scan], output, filter_self_returns=True)
            with output.open(newline="", encoding="utf-8") as file:
                beam, = csv.DictReader(file)
        self.assertEqual(beam["hit"], "1")
        self.assertEqual(float(beam["range_m"]), 2)

    def test_replays_elevation_rows_and_can_select_the_center_row(self):
        stamp = {"stamp": {"nsec": 40_000_000}}
        poses = [{"header": stamp, "pose": [{"name": MODEL, "orientation": {"w": 1}}]}]
        scan = {"header": stamp, "frame": "link", "angleStep": 0.1, "rangeMax": 5, "count": 2,
                "verticalCount": 3, "verticalAngleMin": -math.pi / 4, "verticalAngleStep": math.pi / 4,
                "ranges": [2] * 6}
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "beams.csv"
            replay(poses, [scan], output, require_multielevation=True)
            with output.open(newline="", encoding="utf-8") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual([float(row["elevation_deg"]) for row in rows], [-45, -45, 0, 0, 45, 45])
            self.assertAlmostEqual(float(rows[0]["endpoint_z_m"]), 0.315 - math.sqrt(2))
            self.assertAlmostEqual(float(rows[4]["endpoint_z_m"]), 0.315 + math.sqrt(2))
            replay(poses, [scan], output, horizontal_only=True)
            with output.open(newline="", encoding="utf-8") as file:
                center = list(csv.DictReader(file))
            self.assertEqual(center, rows[2:4])

    def test_pairs_nearest_pose_and_projects_with_full_attitude(self):
        rotation = math.sqrt(0.5)
        poses = [{
            "header": {"stamp": {"nsec": time}},
            "pose": [{"name": MODEL, "position": {"x": x, "z": 1},
                      "orientation": {"y": rotation, "w": rotation}}],
        } for time, x in ((20_000_000, 1), (40_000_000, 2))]
        scan = {"frame": "link", "angleStep": 0.1, "rangeMax": 5, "count": 2, "ranges": [2, "Infinity"]}
        scans = [dict(scan, header={"stamp": {"nsec": time}}) for time in (38_000_000, 100_000_000)]
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "beams.csv"
            paired, total, skew, height = replay(poses, scans, output)
            with output.open(newline="", encoding="utf-8") as file:
                first, second = csv.DictReader(file)
        self.assertEqual((paired, total, skew), (1, 2, 2))
        self.assertAlmostEqual(height, 0.88)
        self.assertAlmostEqual(float(first["endpoint_x_m"]), 2.315)
        self.assertAlmostEqual(float(first["endpoint_z_m"]), -1.12)
        self.assertEqual(second["hit"], "0")
