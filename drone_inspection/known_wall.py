"""Check a Gazebo LaserScan JSON message from the stationary known-wall test."""

import argparse
import json
import math
from pathlib import Path
from xml.etree import ElementTree

from .stage1 import Beam, Coverage, Pose, endpoint


def scan_channels(message: dict):
    """Decode Gazebo's row-major ranges as (elevation radians, beam) pairs."""
    ranges = message["ranges"]
    columns = int(message["count"])
    rows = int(message.get("verticalCount", 1))
    angle_step = float(message["angleStep"])
    angle_min = float(message.get("angleMin", 0))
    range_min = float(message.get("rangeMin", 0))
    range_max = float(message["rangeMax"])
    if columns < 2 or rows < 1 or len(ranges) != columns * rows:
        raise ValueError("range count does not match the scan metadata")
    if not (math.isfinite(angle_min) and 0 < angle_step < math.pi and 0 <= range_min < range_max < math.inf):
        raise ValueError("invalid angular or range limits")

    vertical_min = float(message.get("verticalAngleMin", 0))
    vertical_step = float(message["verticalAngleStep"]) if rows > 1 else 0.0
    if not (math.isfinite(vertical_min) and (rows == 1 or 0 < vertical_step < math.pi)):
        raise ValueError("invalid vertical scan angles")
    for index, value in enumerate(ranges):
        distance = float(value)
        if not range_min < distance <= math.inf:
            continue  # Invalid or too close to infer free space.
        row, column = divmod(index, columns)
        bearing = math.degrees(angle_min + column * angle_step)
        yield vertical_min + row * vertical_step, Beam(bearing, min(distance, range_max), distance < range_max)


def scan_beams(message: dict) -> tuple[Beam, ...]:
    if int(message.get("verticalCount", 1)) != 1:
        raise ValueError("expected a single horizontal scan row")
    return tuple(beam for _, beam in scan_channels(message))


def decode_scan(message: dict) -> tuple[Pose, float, tuple[Beam, ...]]:
    world_pose = message["worldPose"]
    position = world_pose.get("position", {})
    x, y, z = (float(position.get(axis, 0)) for axis in "xyz")
    orientation = world_pose["orientation"]
    qx, qy, qz, qw = (float(orientation.get(axis, 0)) for axis in "xyzw")
    if not all(map(math.isfinite, (x, y, z, qx, qy, qz, qw))):
        raise ValueError("nonfinite sensor pose")
    if abs(qx) > 1e-6 or abs(qy) > 1e-6 or not math.isclose(math.hypot(qz, qw), 1, abs_tol=1e-6):
        raise ValueError("expected a normalized, level sensor pose")
    yaw_deg = math.degrees(math.atan2(2 * qw * qz, 1 - 2 * qz * qz))
    return Pose(x, y, yaw_deg), z, scan_beams(message)


WORLD = Path(__file__).resolve().parents[1] / "gazebo/worlds/known_wall.sdf"


def check_wall(message: dict, surveyed_pose: tuple[Pose, float] | None = None) -> tuple[float, int, int]:
    if surveyed_pose is None:
        pose, z, beams = decode_scan(message)
    else:
        pose, z = surveyed_pose
        beams = scan_beams(message)
    if not (math.dist((pose.x_m, pose.y_m, z), (0.5, 0.5, 1.0)) <= 0.001
            and abs(pose.yaw_deg - 30) <= 0.01):
        raise ValueError(f"unexpected sensor pose {pose}, z={z:g} m")
    if len(beams) != 181:
        raise ValueError(f"expected 181 valid beams, received {len(beams)}")

    def beam_at(heading: int) -> Beam:
        beam = min(beams, key=lambda candidate: abs(pose.yaw_deg + candidate.bearing_deg - heading))
        if abs(pose.yaw_deg + beam.bearing_deg - heading) > 0.01:
            raise ValueError(f"scan is missing the expected beam at heading {heading}°")
        return beam

    for heading in (-30, 0, 30):
        beam = beam_at(heading)
        wall_x, _ = endpoint(pose, beam)
        if not beam.hit or abs(wall_x - 2.0) > 0.03:
            raise ValueError(f"beam at heading {heading}° should hit the wall at x=2.00 m, projected x={wall_x:.3f} m")

    rear = beam_at(180)
    if rear.hit or rear.distance_m != 5.0:
        raise ValueError("beam facing away from the wall should have no return within 5 m")
    observed = Coverage().record_scan(pose, beams)
    return beam_at(0).distance_m, sum(beam.hit for beam in beams), len(observed)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="one JSON message from gz topic --json-output")
    args = parser.parse_args()
    try:
        message = json.loads(args.capture.read_text(encoding="utf-8"))
        if message.get("frame") != "fixed_lidar::lidar_link::lidar":
            raise ValueError("expected the fixed LiDAR frame from gazebo/worlds/known_wall.sdf")
        # The sensor and link have identity transforms relative to this static model.
        # In Gazebo Harmonic the scan reports the sensor-relative identity pose here.
        pose_text = ElementTree.parse(WORLD).findtext("world/model[@name='fixed_lidar']/pose")
        x, y, z, _, _, yaw = map(float, pose_text.split())
        distance, hits, cells = check_wall(message, (Pose(x, y, math.degrees(yaw)), z))
    except (OSError, KeyError, TypeError, ValueError, ElementTree.ParseError) as error:
        parser.exit(1, f"Known-wall check failed: {error}\n")
    print(f"Known-wall check passed using surveyed pose: perpendicular range {distance:.3f} m (expected 1.500 m).")
    print(f"181 beams, {hits} returns, {cells} grid cells crossed by the scan.")


if __name__ == "__main__":
    main()
