"""One predeclared simulator-only velocity-response gain candidate."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.capture_supervised_lifecycle import main
from gazebo.capture_supervised_motion import MOTION_PROTOCOL
from gazebo.supervised_motion import MotionHover

OVERRIDES={"MPC_XY_VEL_P_ACC":3.6}
RESPONSE_PROTOCOL=dict(MOTION_PROTOCOL,parameter_overrides=OVERRIDES,
    response_candidate="horizontal velocity proportional response only; default was 1.8",
    stopping_and_clearance_limits_changed=False)

if __name__=="__main__":
    main(protocol=RESPONSE_PROTOCOL,controller_type=MotionHover,movement=True,parameter_overrides=OVERRIDES,
        additional_sources=("gazebo/capture_supervised_motion.py","gazebo/supervised_motion.py","gazebo/capture_supervised_motion_response.py"))
