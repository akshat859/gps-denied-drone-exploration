import math
import unittest
from pathlib import Path
from xml.etree import ElementTree

from drone_inspection.known_wall import check_wall, decode_scan


def synthetic_capture() -> dict:
    """Build an ideal scan from the dimensions in the Gazebo world."""
    root = ElementTree.parse(Path(__file__).resolve().parents[1] / "gazebo/worlds/known_wall.sdf")
    wall = root.find("world/model[@name='wall']")
    x_center, y_center, *_ = map(float, wall.findtext("pose").split())
    width, length, _ = map(float, wall.findtext("link/visual/geometry/box/size").split())
    face_x = x_center - width / 2
    lidar = root.find("world/model[@name='fixed_lidar']")
    x, y, z, _, _, yaw = map(float, lidar.findtext("pose").split())
    sensor = lidar.find("link/sensor/lidar")
    horizontal = sensor.find("scan/horizontal")
    angle_min = float(horizontal.findtext("min_angle"))
    angle_max = float(horizontal.findtext("max_angle"))
    count = int(horizontal.findtext("samples"))
    step = (angle_max - angle_min) / (count - 1)
    ranges = []
    for index in range(count):
        heading = yaw + angle_min + index * step
        distance = (face_x - x) / math.cos(heading)
        hit_y = y + distance * math.sin(heading)
        hit = 0 < distance < 5 and abs(hit_y - y_center) <= length / 2
        ranges.append(distance if hit else "Infinity")
    return {
        "worldPose": {
            "position": {"x": x, "y": y, "z": z},
            "orientation": {"z": math.sin(yaw / 2), "w": math.cos(yaw / 2)},
        },
        "angleMin": angle_min, "angleStep": step, "rangeMin": 0.08, "rangeMax": 5,
        "count": count, "verticalCount": 1, "ranges": ranges,
    }


class KnownWallTests(unittest.TestCase):
    def test_projects_ranges_from_the_world_file_onto_known_wall(self):
        distance, hits, cells = check_wall(synthetic_capture())
        self.assertAlmostEqual(distance, 1.5)
        self.assertGreater(hits, 0)
        self.assertGreater(cells, 0)

    def test_rejects_incorrect_wall_range(self):
        capture = synthetic_capture()
        capture["ranges"][75] = 2.0
        with self.assertRaisesRegex(ValueError, "should hit the wall"):
            check_wall(capture)

    def test_drops_invalid_ranges_and_keeps_no_return_as_max_range(self):
        capture = synthetic_capture()
        capture["ranges"][:5] = ["NaN", "-Infinity", 0.08, "Infinity", 5]
        _, _, beams = decode_scan(capture)
        self.assertEqual(len(beams), 178)
        for beam in beams[:2]:
            self.assertFalse(beam.hit)
            self.assertEqual(beam.distance_m, 5)
