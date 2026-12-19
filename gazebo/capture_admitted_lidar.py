"""Unarmed measured LiDAR and clock-loss study with send-admission evidence."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.admitted_lidar_transport import AdmittedLidarTransport
from gazebo.capture_measured_lidar_clock import PROTOCOL as LIDAR_PROTOCOL
from gazebo.capture_supervised_lifecycle import main
from gazebo.lidar_clock_lifecycle import LidarClockObserver, UnarmedLidarController


PROTOCOL = dict(LIDAR_PROTOCOL, final_admission_snapshot=True,
    admission_records='I/O owner final clock decision, send API entry, send API completion')


if __name__ == '__main__':
    main(protocol=PROTOCOL, controller_type=UnarmedLidarController, observer_factory=LidarClockObserver,
        transport_factory=AdmittedLidarTransport, cases=('clean', 'clock_rewind'), additional_logger_topics=('timesync_status',),
        additional_sources=tuple('gazebo/' + name for name in (
            'capture_admitted_lidar.py', 'admitted_lidar_transport.py', 'capture_measured_lidar_clock.py',
            'lidar_clock_lifecycle.py', 'native_clock_transport.py', 'native_clock_gate.py', 'simulator_clock_sync.py')))
