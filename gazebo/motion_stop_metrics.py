"""Horizontal stopping metrics on recorded simulator poses, using simulation time."""
import math
from drone_inspection.gps_denied_hover import interpolate_position


def stopping(poses,command_ns,*,speed_limit=.03,dwell_s=.5):
    start=interpolate_position(poses,command_ns)
    if start is None: return None
    velocities=[]
    for (a,pa),(b,pb) in zip(poses,poses[1:]):
        if b>a: velocities.append((a,b,math.dist(pa[:2],pb[:2])/((b-a)/1e9)))
    prior=sorted(v for a,b,v in velocities if command_ns-300_000_000<=a<b<=command_ns)
    candidate=None
    stop_start=stop_end=None
    for a,b,speed in velocities:
        if b<=command_ns: continue
        a=max(a,command_ns)
        if speed>speed_limit:
            candidate=None
        elif candidate is None:
            candidate=a
        if candidate is not None and b-candidate>=dwell_s*1e9:
            stop_start,stop_end=candidate,b
            break
    after=[p for t,p in poses if t>=command_ns]
    return dict(precommand_horizontal_speed_m_s=prior[len(prior)//2] if prior else None,
        first_stable_stop_ns=stop_start,stop_confirmed_ns=stop_end,
        command_to_stop_confirmation_sim_s=(stop_end-command_ns)/1e9 if stop_end is not None else None,
        maximum_horizontal_displacement_after_command_m=max((math.dist(start[:2],p[:2]) for p in after),default=None),
        command_position_world_enu_m=start,
        maximum_truth_pose_gap_sim_s=max(((b-a)/1e9 for (a,_),(b,_) in zip(poses,poses[1:])),default=None))
