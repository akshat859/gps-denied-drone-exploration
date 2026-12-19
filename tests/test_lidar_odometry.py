import math
import unittest
from unittest.mock import patch

from drone_inspection.lidar_odometry import LidarOdometry
from drone_inspection.replay import LIDAR_OFFSET, ogre2_pixel_ray
from drone_inspection.vertical_trial import first_return

CORNER_ATTITUDE = (math.cos(3 * math.pi / 8), 0.0, 0.0, -math.sin(3 * math.pi / 8))
CORNER_COS = -math.sqrt(0.5)


def room_scan(position, *, ceiling_visible=True):
    step = math.radians(3)
    pitch_step = math.radians(15)
    angle_min, angle_max = -45 * step, 45 * step
    pitch_min, pitch_max = -5 * pitch_step, 5 * pitch_step
    x, y, z = LIDAR_OFFSET
    offset = (CORNER_COS * (x - y), CORNER_COS * (x + y), z)
    sensor = tuple(p + o for p, o in zip(position, offset, strict=True))
    ranges = []
    for row in range(-5, 6):
        for column in range(-45, 46):
            pitch, bearing = row * pitch_step, column * step
            ray = (math.cos(pitch) * math.cos(bearing), math.cos(pitch) * math.sin(bearing), math.sin(pitch))
            rx, ry, rz = ogre2_pixel_ray(ray, 128)
            c = CORNER_COS
            distance = first_return(sensor, (c * (rx - ry), c * (rx + ry), rz), (10, 8, 3), ())
            ranges.append(distance if ceiling_visible or row <= 0 else "Infinity")
    return dict(frame="link", count=91, angleMin=angle_min, angleMax=angle_max, angleStep=step,
                verticalCount=11, verticalAngleMin=pitch_min, verticalAngleMax=pitch_max,
                verticalAngleStep=pitch_step, rangeMin=0.1, rangeMax=30, ranges=ranges)


class LidarOdometryTests(unittest.TestCase):
    def test_recovers_room_relative_translation_with_no_gazebo_pose(self):
        tracker = LidarOdometry()
        start = room_scan((1.25, 1.25, 0.0))
        moved = room_scan((1.28, 1.23, 0.06))
        self.assertEqual(tracker.update(1_000_000_000, start, CORNER_ATTITUDE), (0, 0, 0))
        position = tracker.update(1_100_000_000, moved, CORNER_ATTITUDE)
        for actual, expected in zip(position, (0.03, -0.02, 0.06), strict=True):
            self.assertAlmostEqual(actual, expected, delta=0.015)

    def test_withholds_height_without_ceiling_evidence(self):
        tracker = LidarOdometry()
        self.assertIsNone(tracker.update(1_000_000_000, room_scan((1.25, 1.25, 0.0), ceiling_visible=False),
                                         CORNER_ATTITUDE))
        self.assertIsNone(tracker.anchor_ns)

    def test_reuses_recent_heading_only_when_enabled_and_expires_it(self):
        tracker = LidarOdometry()
        scan = room_scan((1.25, 1.25, 0.0))
        self.assertIsNotNone(tracker.update(1_000_000_000, scan, CORNER_ATTITUDE))
        with patch("drone_inspection.lidar_odometry.wall_heading", return_value=None):
            self.assertIsNone(tracker.update(1_100_000_000, scan, CORNER_ATTITUDE))
            self.assertIsNotNone(tracker.update(1_200_000_000, scan, CORNER_ATTITUDE, allow_recent_heading=True))
            self.assertIsNone(tracker.update(2_260_000_000, scan, CORNER_ATTITUDE, allow_recent_heading=True))

    def test_learns_second_wall_after_three_overlapping_observations(self):
        tracker = LidarOdometry()
        planes = ([-1.25, 8.75], [-1.25, 6.75])
        tracker.horizontal.update(1, ([-1.25], [-1.25]), (0.0, 0.0))
        for stamp in (2, 3, 4):
            tracker.horizontal.update(stamp, planes, (0.0, 0.0))
            tracker.learn_visible_planes(stamp, planes)
            self.assertEqual(len(tracker.horizontal.references[0]), 2 if stamp == 4 else 1)
        east, north = tracker.horizontal.update(5, ([8.72], [6.75]), (0.0, 0.0))
        self.assertAlmostEqual(east, 0.03)
        self.assertAlmostEqual(north, 0.0)
