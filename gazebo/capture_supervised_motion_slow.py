"""Conservative speed qualification after both faster stop tests failed."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.capture_supervised_lifecycle import main
from gazebo.capture_supervised_motion_response import RESPONSE_PROTOCOL,OVERRIDES
from gazebo.supervised_motion import MotionHover


class SlowMotionHover(MotionHover):
    ramp_ms=12000
    peak_speed_m_s=.0625


SLOW_PROTOCOL=dict(RESPONSE_PROTOCOL,movement_ramp_ms=12000,peak_setpoint_speed_m_s=.0625,
    speed_candidate="half peak setpoint speed; same response gain and stopping/safety criteria")


if __name__=="__main__":
    main(protocol=SLOW_PROTOCOL,controller_type=SlowMotionHover,movement=True,parameter_overrides=OVERRIDES,
        additional_sources=("gazebo/capture_supervised_motion.py","gazebo/supervised_motion.py",
            "gazebo/capture_supervised_motion_response.py","gazebo/capture_supervised_motion_slow.py"))
