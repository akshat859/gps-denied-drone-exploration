"""Predeclared slow map-guarded local simulator moving probe."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))

from gazebo.capture_supervised_lifecycle import main,PROTOCOL
from gazebo.supervised_motion import MotionHover,OFFSET_NED,RAMP_MS,PEAK_SETPOINT_SPEED_M_S


MOTION_PROTOCOL=dict(PROTOCOL,motion_probe=True,clean_hold_sim_s=4,initial_hold_sim_s=4,
    movement_offset_ned_m=list(OFFSET_NED),movement_ramp_ms=RAMP_MS,
    peak_setpoint_speed_m_s=PEAK_SETPOINT_SPEED_M_S,post_motion_hold_sim_s=4,
    map_origin_enu_m=[8.65,6.10,0.],mapped_envelope_required=True,confirmed_descent_required=True,
    probe_is_scripted=True,reference_geometry_allowed_online=False,remaining_route_sections=1,
    fault_command_progress_trigger=.5,minimum_speed_at_land_command_m_s=.03,
    horizontal_stop_speed_m_s=.03,horizontal_stop_dwell_sim_s=.5,
    horizontal_stop_completion_limit_sim_s=1.5,maximum_post_command_horizontal_displacement_m=.15,
    maximum_truth_pose_gap_sim_s=.1,
    minimum_clean_displacement_m=.4,scored_clearance_scope="all settled hover, map wait and motion before landing; floor-contact descent reported separately")


if __name__=="__main__":
    main(protocol=MOTION_PROTOCOL,controller_type=MotionHover,movement=True,
        additional_sources=("gazebo/capture_supervised_motion.py","gazebo/supervised_motion.py"))
