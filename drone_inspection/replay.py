"""Project recorded Gazebo X500 LiDAR beams into the inspection room frame."""

import argparse
import csv
import json
import math
from bisect import bisect_left, bisect_right
from pathlib import Path

from .known_wall import scan_channels
from .self_returns import LOWER_LIDAR_FRAME, LOWER_LIDAR_OFFSET, calibrated_lower_return, self_return

MODEL = "x500_lidar_2d_0"
# PX4 v1.17.0 Gazebo model: lidar link offset (0.12, 0, 0.26) m,
# plus the sensor's 0.055 m offset along the link's vertical axis.
LIDAR_OFFSET = (0.12, 0.0, 0.315)
MAX_SKEW_NS = 30_000_000
TURN_WINDOW_NS = 100_000_000
MAX_SURVEY_ANGULAR_RATE_DEG_S = 15.0


def timestamp_ns(message: dict) -> int:
    stamp = message["header"]["stamp"]
    return int(stamp.get("sec", 0)) * 1_000_000_000 + int(stamp.get("nsec", 0))


def rotate(vector: tuple[float, float, float], orientation: dict) -> tuple[float, float, float]:
    qx, qy, qz, w = (float(orientation.get(axis, 0)) for axis in "xyzw")
    if not math.isclose(math.hypot(qx, qy, qz, w), 1, abs_tol=1e-6):
        raise ValueError("expected a normalized model orientation")
    x, y, z = vector
    # Quaternion rotation as v + 2w(q × v) + 2q × (q × v).
    tx, ty, tz = 2 * (qy * z - qz * y), 2 * (qz * x - qx * z), 2 * (qx * y - qy * x)
    return (x + w * tx + qy * tz - qz * ty,
            y + w * ty + qz * tx - qx * tz,
            z + w * tz + qx * ty - qy * tx)


def read_messages(path: Path) -> list[dict]:
    with path.open(encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def on_cube_face_boundary(direction: tuple[float, float, float]) -> bool:
    """Identify ties between the two largest axes of a Gazebo cubemap ray."""
    _, second, largest = sorted(map(abs, direction))
    return largest - second < 1e-5


def ogre2_face_size(scan: dict) -> int:
    """First-pass depth texture width in Gazebo Rendering 8.3."""
    def face_samples(count, span):
        return int(count * (math.pi / 2) / max(span, math.pi / 2))

    horizontal = face_samples(int(scan["count"]), float(scan["angleMax"]) - float(scan.get("angleMin", 0)))
    vertical = face_samples(int(scan.get("verticalCount", 1)),
                            float(scan.get("verticalAngleMax", 0)) - float(scan.get("verticalAngleMin", 0)))
    size = 1 << (max(horizontal, vertical, 1) - 1).bit_length()
    return min(1024, max(128, size))


def ogre2_pixel_ray(direction: tuple[float, float, float], size: int) -> tuple[float, float, float]:
    """Recover the nearest depth-pixel center ray in sensor coordinates."""
    x, y, z = direction
    axis = max(range(3), key=lambda index: abs(direction[index]))
    dominant = abs(direction[axis])

    def sample(value, sign):
        uv = 0.5 + sign * value / (2 * dominant)
        pixel = min(size - 1, max(0, int(uv * size)))
        return sign * ((2 * pixel + 1) / size - 1)

    # The six cubemap faces use different signs for their texture coordinates.
    if axis == 0:
        vector = (math.copysign(1, x), sample(y, -math.copysign(1, x)), sample(z, -1))
    elif axis == 1:
        vector = (sample(x, math.copysign(1, y)), math.copysign(1, y), sample(z, -1))
    else:
        vector = (sample(x, math.copysign(1, z)), sample(y, -1), math.copysign(1, z))
    length = math.hypot(*vector)
    return tuple(value / length for value in vector)


def angular_rate_deg_s(before: dict, after: dict, elapsed_ns: int) -> float:
    dot = sum(float(before.get(axis, 0)) * float(after.get(axis, 0)) for axis in "xyzw")
    # Both q and -q represent the same rotation.
    angle = 2 * math.acos(min(1.0, abs(dot)))
    return math.degrees(angle) * 1e9 / elapsed_ns


def replay(poses: list[dict], scans: list[dict], output: Path, *, horizontal_only: bool = False,
           require_multielevation: bool = False, filter_self_returns: bool = False,
           lower_view: bool = False, lower_forward_sector: bool = False,
           omit_diagonal_channels: bool = False,
           ogre2_pixel_centers: bool = False, steady_poses: bool = False) -> tuple[int, int, float, float]:
    if lower_forward_sector and not lower_view:
        raise ValueError("the forward sector applies only to the lower LiDAR")
    poses_by_time = {}
    for message in poses:
        for model in message["pose"]:
            if model.get("name") == MODEL:
                poses_by_time[timestamp_ns(message)] = model
    pose_times = sorted(poses_by_time)
    if not pose_times or not scans:
        raise ValueError("capture must contain model poses and LiDAR scans")

    output.parent.mkdir(parents=True, exist_ok=True)
    altitudes = []
    largest_skew = 0
    discarded = 0
    omitted = 0
    skipped_turning = 0
    offset = LOWER_LIDAR_OFFSET if lower_view else LIDAR_OFFSET
    frame = LOWER_LIDAR_FRAME if lower_view else "link"
    pixel_rays = {}
    with output.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(("scan_time_ns", "pose_time_ns", "sensor_x_m", "sensor_y_m", "sensor_z_m",
                         "bearing_deg", "range_m", "hit", "endpoint_x_m", "endpoint_y_m", "endpoint_z_m",
                         "elevation_deg"))
        for scan in scans:
            if scan.get("frame") != frame:
                raise ValueError(f"expected LiDAR frame {frame!r}")
            if require_multielevation and int(scan.get("verticalCount", 1)) <= 1:
                raise ValueError("expected a multi-elevation scan")
            scan_time = timestamp_ns(scan)
            index = bisect_left(pose_times, scan_time)
            nearby = pose_times[max(0, index - 1):index + 1]
            pose_time = min(nearby, key=lambda t: abs(t - scan_time))
            skew = abs(pose_time - scan_time)
            if skew > MAX_SKEW_NS:
                continue
            model = poses_by_time[pose_time]
            orientation = model["orientation"]
            if steady_poses:
                previous = bisect_right(pose_times, pose_time - TURN_WINDOW_NS) - 1
                if previous < 0 or pose_time - pose_times[previous] > TURN_WINDOW_NS + MAX_SKEW_NS:
                    skipped_turning += 1
                    continue
                elapsed = pose_time - pose_times[previous]
                if angular_rate_deg_s(poses_by_time[pose_times[previous]]["orientation"], orientation,
                                      elapsed) > MAX_SURVEY_ANGULAR_RATE_DEG_S:
                    skipped_turning += 1
                    continue
            position = model.get("position", {})
            origin = tuple(float(position.get(axis, 0)) + shift
                           for axis, shift in zip("xyz", rotate(offset, orientation), strict=True))
            beams = [(pitch, beam) for pitch, beam in scan_channels(scan)
                     if (not horizontal_only or abs(pitch) < 1e-6)
                     and (not lower_forward_sector or (pitch <= 1e-6 and abs(beam.bearing_deg) <= 90))]
            if not beams:
                continue
            altitudes.append(origin[2])
            largest_skew = max(largest_skew, skew)
            face_size = ogre2_face_size(scan) if ogre2_pixel_centers else None
            for pitch, beam in beams:
                angle = math.radians(beam.bearing_deg)
                body_ray = (math.cos(pitch) * math.cos(angle), math.cos(pitch) * math.sin(angle), math.sin(pitch))
                if omit_diagonal_channels and on_cube_face_boundary(body_ray):
                    omitted += 1
                    continue
                if face_size is not None:
                    key = (pitch, beam.bearing_deg, face_size)
                    if key not in pixel_rays:
                        pixel_rays[key] = ogre2_pixel_ray(body_ray, face_size)
                    body_ray = pixel_rays[key]
                if filter_self_returns and beam.hit and (
                    self_return(offset, body_ray, beam.distance_m)
                    or (lower_view and calibrated_lower_return(math.degrees(pitch), beam.bearing_deg, beam.distance_m))
                ):
                    discarded += 1
                    continue
                ray = rotate(body_ray, orientation)
                endpoint = tuple(a + b * beam.distance_m for a, b in zip(origin, ray, strict=True))
                writer.writerow((scan_time, pose_time, *origin, beam.bearing_deg, beam.distance_m,
                                 int(beam.hit), *endpoint, math.degrees(pitch)))
    if not altitudes:
        raise ValueError("no usable scans with a matching pose within 30 ms")
    if filter_self_returns:
        print(f"Discarded {discarded} returns consistent with X500 geometry.")
    if omit_diagonal_channels:
        print(f"Omitted {omitted} rays on cubemap face boundaries.")
    if steady_poses:
        print(f"Skipped {skipped_turning} scans without steady attitude evidence.")
    return len(altitudes), len(scans), largest_skew / 1_000_000, sum(altitudes) / len(altitudes)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("poses", type=Path)
    parser.add_argument("scans", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--horizontal-only", action="store_true", help="project only the zero-elevation row")
    parser.add_argument("--require-multielevation", action="store_true")
    parser.add_argument("--filter-self-returns", action="store_true", help="discard likely X500 self-returns")
    parser.add_argument("--lower-view", action="store_true", help="project scans from the experimental lower sensor")
    parser.add_argument("--lower-forward-sector", action="store_true",
                        help="retain forward and downward rays from the experimental lower sensor")
    parser.add_argument("--omit-diagonal-channels", action="store_true",
                        help="omit rays on Gazebo GPU LiDAR cube-face boundaries")
    parser.add_argument("--ogre2-pixel-centers", action="store_true",
                        help="project Gazebo Rendering 8.3 GPU ranges along sampled depth-pixel directions")
    parser.add_argument("--steady-poses", action="store_true",
                        help="skip scans without a recent pose history below the survey angular rate limit")
    args = parser.parse_args()
    try:
        paired, total, skew_ms, height = replay(read_messages(args.poses), read_messages(args.scans), args.output,
                                                horizontal_only=args.horizontal_only,
                                                require_multielevation=args.require_multielevation,
                                                filter_self_returns=args.filter_self_returns, lower_view=args.lower_view,
                                                lower_forward_sector=args.lower_forward_sector,
                                                omit_diagonal_channels=args.omit_diagonal_channels,
                                                ogre2_pixel_centers=args.ogre2_pixel_centers,
                                                steady_poses=args.steady_poses)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.exit(1, f"Replay failed: {error}\n")
    print(f"Paired {paired}/{total} scans, maximum time offset {skew_ms:.1f} ms, "
          f"mean LiDAR height {height:.3f} m.")
    print(f"Wrote world-frame beams to {args.output}")


if __name__ == "__main__":
    main()
