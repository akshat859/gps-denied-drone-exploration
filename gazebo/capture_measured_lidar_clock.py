"""Measured-LiDAR clock protocol, arming disabled at controller and transport."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.capture_supervised_lifecycle import main,PROTOCOL as LIFECYCLE
from gazebo.lidar_clock_lifecycle import LidarClockObserver,LidarClockTransport,UnarmedLidarController


PROTOCOL=dict(LIFECYCLE,allow_sitl_arming=False,unarmed_only=True,mission_timeout_wall_s=180,
    study_duration_sim_s=40,synthetic_pose_feed=False,measurement_source="unchanged live multi-elevation LiDAR",
    native_clock_epoch_ns=5000000000,measurement_age_limit_sim_ms=180,conversion_error_limit_us=8000,
    fault_after_open_sim_s=3,post_fault_observation_wall_s=6,clock_rewind_injection_ns=1000000000,
    native_restart_ack_required=False,clock_rewind_ack_required=True,
    clock_rewind_scope="one guard observation only; actual world/sensor time remains unchanged",
    movement=False,coverage_flight=False)


if __name__=="__main__":
    main(protocol=PROTOCOL,controller_type=UnarmedLidarController,observer_factory=LidarClockObserver,
        transport_factory=LidarClockTransport,cases=("clean","native_restart","clock_rewind"),
        additional_logger_topics=("timesync_status",),additional_sources=tuple("gazebo/"+name for name in (
            "capture_measured_lidar_clock.py","lidar_clock_lifecycle.py","native_clock_transport.py",
            "native_clock_gate.py","simulator_clock_sync.py")))
