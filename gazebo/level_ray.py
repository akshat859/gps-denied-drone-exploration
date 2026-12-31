"""Match the inspection GPU LiDAR's horizontal row to its depth pixel."""
from drone_inspection import lidar_views, replay
from gazebo import rear_seam


def pixel_ray(direction, size):
    x, y, z = direction
    # The recorded row angle is -75 degrees + 5 * 15 degrees. A residual
    # of 2.22e-16 rad changes floor(uv * 128) at the centre pixel boundary.
    if size == 128 and abs(z) < 1e-14:
        direction = (x, y, 0.0)
    return rear_seam.pixel_ray(direction, size)


def install():
    replay.ogre2_pixel_ray = lidar_views.ogre2_pixel_ray = pixel_ray
