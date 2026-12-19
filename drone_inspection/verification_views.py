"""Finite-sample calibrated LiDAR verification views."""
import math
from itertools import product

from .lidar_views import SampledLidarView
from .replay import LIDAR_OFFSET


def rotated(vector, roll, pitch, yaw):
    x, y, z = vector
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                            math.sin(pitch), math.cos(yaw), math.sin(yaw))
    y, z = cr*y-sr*z, sr*y+cr*z
    x, z = cp*x+sp*z, -sp*x+cp*z
    return cy*x-sy*y, sy*x+cy*y, z


class TiltedLidarView(SampledLidarView):
    """Use the existing calibrated-ray predictor with a tilted sensor and offset."""
    def __init__(self, heading_rad, interior_margin_m, *, roll_rad=0, pitch_rad=0, available_channels=None):
        super().__init__(heading_rad, interior_margin_m, available_channels=available_channels)
        self.roll, self.pitch = roll_rad, pitch_rad
        self.body = SampledLidarView(0, interior_margin_m, available_channels=available_channels)

    def direction(self, row, column):
        key = row, column % 120
        if key not in self.rays:
            body = self.body.direction(row, column)
            self.rays[key] = None if body is None else rotated(body, self.roll, self.pitch, self.heading)
        return self.rays[key]

    def visible(self, position, targets, free, range_m, sensor_height_m, *, guard_depth_edges=False):
        actual = rotated((LIDAR_OFFSET[0], LIDAR_OFFSET[1], sensor_height_m),
                         self.roll, self.pitch, self.heading)
        level = (LIDAR_OFFSET[0]*self.cos_heading, LIDAR_OFFSET[0]*self.sin_heading, sensor_height_m)
        virtual = tuple(p+a-b for p,a,b in zip(position, actual, level))
        return super().visible(virtual, targets, free, range_m, sensor_height_m,
                               guard_depth_edges=guard_depth_edges)


class StableVerificationView:
    """Intersect nominal visibility with independent axial pose perturbations.

    Thirteen samples cover the nominal pose, six translations and six attitude
    changes. This is a finite sensitivity screen, not a continuous uncertainty
    guarantee. Every returned target must pass the original nominal guard too.
    """
    def __init__(self, heading_rad, interior_margin_m, *, position_m, attitude_deg, available_channels=None):
        if not math.isfinite(position_m) or position_m < 0:
            raise ValueError("position perturbation must be finite and nonnegative")
        if not math.isfinite(attitude_deg) or not 0 <= attitude_deg <= 5:
            raise ValueError("attitude perturbation must be between zero and five degrees")
        self.nominal = SampledLidarView(heading_rad, interior_margin_m, available_channels=available_channels)
        self.samples = []
        if position_m:
            for axis in range(3):
                for sign in (-1, 1):
                    offset = tuple(sign*position_m if i == axis else 0 for i in range(3))
                    self.samples.append((offset, self.nominal))
        if attitude_deg:
            angle = math.radians(attitude_deg)
            for axis in range(3):
                for sign in (-1, 1):
                    roll, pitch, yaw = (sign*angle if i == axis else 0 for i in range(3))
                    model = TiltedLidarView(heading_rad+yaw, interior_margin_m, roll_rad=roll,
                                           pitch_rad=pitch, available_channels=available_channels)
                    self.samples.append(((0, 0, 0), model))

    def verification_visible(self, position, targets, free, range_m, sensor_height_m):
        visible = self.nominal.verification_visible(position, targets, free, range_m, sensor_height_m)
        for offset, model in self.samples:
            if not visible:
                break
            point = tuple(p+d for p,d in zip(position, offset))
            visible &= model.verification_visible(point, visible, free, range_m, sensor_height_m)
        return visible


class CombinedVerificationView(StableVerificationView):
    """Refine shortlisted views with all 27 translations by 27 attitudes.

    The cheap axial screen is an upper bound. Refinement only removes targets;
    it never changes map evidence. Finite samples do not certify all poses.
    """
    def __init__(self, heading_rad, interior_margin_m, *, position_m=.05, attitude_deg=.25,
                 available_channels=None):
        super().__init__(heading_rad, interior_margin_m, position_m=position_m,
                         attitude_deg=attitude_deg, available_channels=available_channels)
        positions = (-position_m, 0., position_m) if position_m else (0.,)
        angles = (-math.radians(attitude_deg), 0., math.radians(attitude_deg)) if attitude_deg else (0.,)
        self.offsets = tuple(product(positions, repeat=3))
        self.models = tuple(TiltedLidarView(heading_rad+yaw, interior_margin_m, roll_rad=roll,
                                           pitch_rad=pitch, available_channels=available_channels)
                            for roll,pitch,yaw in product(angles, repeat=3))
        self._free = None
        self._cache = {}
        self.refined_poses = 0

    def quick_visible(self, position, targets, free, range_m, sensor_height_m):
        return super().verification_visible(position, targets, free, range_m, sensor_height_m)

    def verification_visible(self, position, targets, free, range_m, sensor_height_m):
        if self._free != free:
            self._free = frozenset(free)
            self._cache.clear()
        prefix = tuple(position), range_m, sensor_height_m
        visible = self.quick_visible(position, targets, free, range_m, sensor_height_m)
        pending = {cell for cell in visible if (*prefix, cell) not in self._cache}
        if pending:
            self.refined_poses += 1
            survivors = set(pending)
            for model in self.models:
                if not survivors:
                    break
                for offset in self.offsets:
                    point = tuple(p+d for p,d in zip(position, offset))
                    survivors &= model.verification_visible(point, survivors, free, range_m, sensor_height_m)
                    if not survivors:
                        break
            for cell in pending:
                self._cache[(*prefix, cell)] = cell in survivors
        return {cell for cell in visible if self._cache[(*prefix, cell)]}
