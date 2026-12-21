"""Opt-in child process for registered maps with the rear seam calibration."""
from pathlib import Path
import runpy
import sys

from drone_inspection import gps_free_map, lidar_odometry
from gazebo import fast_mapping_worker as worker, rear_seam


if __name__ == '__main__':
    library = Path(sys.argv.pop(1)).resolve(strict=True)
    worker.install_geometry(worker.load_geometry(library))
    gps_free_map.surface_axes = lidar_odometry.surface_axes = worker.surface_axes
    rear_seam.install()
    if sys.argv[1:2] == ['--shared-verification']:
        from gazebo import shared_verification
        sys.argv.pop(1)
        shared_verification.install()
    runpy.run_module('drone_inspection.registered_handoff', run_name='__main__')
