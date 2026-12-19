"""Conservative bounds for X500 self-returns in the sensor's body frame."""

import math

from .multilevel import Box, Point3

# Gazebo link origin is (0.12, 0, 0.26). The lower sensor sits 0.20 m
# forward and 0.12 m below it, ahead of the skids and below the rotor plane.
LOWER_LIDAR_LINK_OFFSET = (0.20, 0.0, -0.12)
LOWER_LIDAR_OFFSET = (0.32, 0.0, 0.14)
LOWER_LIDAR_FRAME = "inspection_lidar_lower"


def calibrated_lower_return(elevation_deg: float, bearing_deg: float, distance: float) -> bool:
    """Identify the repeatable short return on the lower sensor's forward 45-degree ray."""
    return abs(elevation_deg - 45) < 0.1 and abs(bearing_deg) < 0.1 and 0.24 <= distance <= 0.26

# Bounds in model coordinates for the stock frame, landing gear, and rotor sweep.
# Include a small allowance for visual meshes extending past the collision shapes.
AIRFRAME_BOXES: tuple[Box, ...] = (
    ((-0.185, -0.185, 0.210), (0.185, 0.185, 0.300)),
    ((-0.14, -0.155, 0.0), (0.14, -0.065, 0.240)),
    ((-0.14, 0.065, 0.0), (0.14, 0.155, 0.240)),
    *(((x - 0.145, y - 0.145, 0.262), (x + 0.145, y + 0.145, 0.309))
      for x in (-0.174, 0.174) for y in (-0.174, 0.174)),
)


def ray_interval(origin: Point3, direction: Point3, box: Box) -> tuple[float, float] | None:
    """Return entry and exit distances along a ray through an axis-aligned box."""
    entry, exit = -math.inf, math.inf
    for p, step, low, high in zip(origin, direction, *box, strict=True):
        if abs(step) < 1e-12:
            if not low <= p <= high:
                return None
            continue
        near, far = sorted(((low - p) / step, (high - p) / step))
        entry, exit = max(entry, near), min(exit, far)
        if entry >= exit:
            return None
    return entry, exit


def self_return(origin: Point3, direction: Point3, distance: float) -> bool:
    """Check whether the measured endpoint is consistent with the aircraft envelope."""
    point = tuple(p + distance * ray for p, ray in zip(origin, direction, strict=True))
    return any(all(lo <= value <= hi for value, lo, hi in zip(point, low, high, strict=True))
               for low, high in AIRFRAME_BOXES)
