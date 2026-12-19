"""Observation-only controller logging for the unchanged slow local SITL probe."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.capture_supervised_lifecycle import main
from gazebo.capture_supervised_motion_slow import SlowMotionHover,SLOW_PROTOCOL
from gazebo.capture_supervised_motion_response import OVERRIDES


TOPICS=("vehicle_local_position_setpoint","vehicle_attitude_setpoint")
PROTOCOL=dict(SLOW_PROTOCOL,additional_logger_topics=list(TOPICS),
    observation_only_change=True,control_response_candidate_changed=False)


if __name__=="__main__":
    main(protocol=PROTOCOL,controller_type=SlowMotionHover,movement=True,parameter_overrides=OVERRIDES,
        additional_logger_topics=TOPICS,additional_sources=("gazebo/capture_supervised_motion.py",
            "gazebo/supervised_motion.py","gazebo/capture_supervised_motion_response.py",
            "gazebo/capture_supervised_motion_slow.py","gazebo/capture_landing_diagnostics.py"))
