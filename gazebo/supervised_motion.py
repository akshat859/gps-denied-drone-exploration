"""Bounded scripted motion, authorized only by a same-flight measured free map."""
import hashlib
import json
import math
import time

from drone_inspection.frontier_3d import swept_cells,landing_cells
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M
from drone_inspection.registered_handoff import leg_envelope_confirmed
from drone_inspection.sitl_route import ned_delta
from gazebo.supervised_lifecycle import LifecycleHover,host_ns


OFFSET_NED=(.5,0.,0.)
PEAK_SETPOINT_SPEED_M_S=.125
RAMP_MS=6000


def validate_profile(duration_ms,peak_speed):
    if not duration_ms>0 or not math.isfinite(peak_speed) or not peak_speed>0:
        raise ValueError("invalid motion speed profile")
    if 1.5*math.hypot(*OFFSET_NED)/(duration_ms/1000)>peak_speed+1e-12:
        raise ValueError("smoothstep profile exceeds its declared peak setpoint speed")


def proposal(start_ned,map_origin,free,offset=OFFSET_NED):
    if not all(math.isfinite(v) for v in (*start_ned,*map_origin,*offset)):
        raise ValueError("nonfinite motion proposal")
    length=math.hypot(*offset)
    if not 0<length<=3: raise ValueError("probe must fit one existing three-metre section")
    start=tuple(p+o for p,o in zip(ned_delta(start_ned),map_origin,strict=True))
    end_ned=tuple(a+b for a,b in zip(start_ned,offset,strict=True))
    end=tuple(p+o for p,o in zip(ned_delta(end_ned),map_origin,strict=True))
    flight=swept_cells(start,end,ENVELOPE_RADIUS_M)
    descent=landing_cells(start,end,ENVELOPE_RADIUS_M)
    return dict(start_ned_m=list(start_ned),end_ned_m=list(end_ned),start_map_enu_m=start,end_map_enu_m=end,
        length_m=length,envelope_radius_m=ENVELOPE_RADIUS_M,
        missing_flight_cells=sorted(flight-free),missing_descent_cells=sorted(descent-free),
        envelope_and_descent_confirmed=leg_envelope_confirmed((start,end),free))


class MotionHover(LifecycleHover):
    ramp_ms=RAMP_MS
    peak_speed_m_s=PEAK_SETPOINT_SPEED_M_S

    def __init__(self,*args,**kwargs):
        validate_profile(self.ramp_ms,self.peak_speed_m_s)
        self.motion_active=False
        self.motion=None
        self.motion_events=None
        super().__init__(*args,**kwargs)
        self.map_origin=(8.65,6.10,0.)
        self.neighboring_tiles=True
        self.repair_grazing=True
        self.repair_walls=True
        self.reconfirm_conflicts=True
        self.registered_full_route=True

    def pump(self,target=None,yaw=None):
        if (self.motion_active and self.case=="diagnostic_silence" and target is not None
                and "injection_ns" not in self.motion and self.supervision.stop_request is None):
            offset=self.motion["offset_ned_m"]
            progress=sum((p-a)*d for p,a,d in zip(target,self.motion["start_ned_m"],offset,strict=True))/sum(d*d for d in offset)
            if progress>=.5:
                self.motion["injection_ns"]=self.position_sim_ms*1_000_000
                self.motion["injection_host_ns"]=host_ns()
                self.motion["injection_command_progress"]=progress
                self.motion["injection_position_ned_m"]=list(self.position)
                self.motion_events["lifecycle_hover"]["injection_ns"]=self.motion["injection_ns"]
                self.observer.event("moving_fault_injection",**self.motion)
                self.observer.suppress_diagnostics()
        return super().pump(target,yaw)

    def run_leg(self,target,events):
        events.pop("registered_leg",None)
        phase=events["lifecycle_hover"]=dict(target_ned_m=list(target),
            settled_start_ns=self.position_sim_ms*1_000_000,settled_start_host_ns=host_ns(),requested_clean_hold_sim_s=4)
        self.observer.event("settled_hover_started",**phase)
        if not self.observe(4,target): raise RuntimeError("initial probe hover lost tracking")
        phase.update(clean_hold_end_ns=self.position_sim_ms*1_000_000,end_ns=self.position_sim_ms*1_000_000,outcome="initial_hold_completed")
        self.observer.event("settled_hover_ended",**phase)
        mapping=events["motion_mapping"]={}
        self.fly_registered_leg(target,events,mapping,checkpoint=1,propose_route=False,remaining_route_sections=1)
        snapshot_path=self.run/"handoff_map-01.json"
        if not snapshot_path.exists(): raise RuntimeError("no same-flight map for movement")
        snapshot=json.loads(snapshot_path.read_text())
        free=set(map(tuple,snapshot.get("free",())))
        self.settle(target,registered=True)
        start_ned=tuple(self.position)
        planned=proposal(start_ned,self.map_origin,free)
        planned.update(map_sha256=hashlib.sha256(snapshot_path.read_bytes()).hexdigest(),map_handoff_ns=mapping["handoff_ns"],
            mapping_scans=snapshot.get("scans"),probe_is_scripted=True,reference_geometry_used_by_live_gate=False)
        (self.run/"movement-proposal.json").write_text(json.dumps(planned,indent=2)+"\n")
        if not planned["envelope_and_descent_confirmed"]:
            raise RuntimeError("motion flight or descent envelope is not confirmed by this flight's map")
        self.motion=events["motion_probe"]=dict(planned,offset_ned_m=OFFSET_NED,duration_ms=self.ramp_ms,
            peak_setpoint_speed_m_s=self.peak_speed_m_s,start_ns=self.position_sim_ms*1_000_000,
            start_host_ns=host_ns(),outcome="moving")
        self.motion_events=events
        self.motion_active=True
        self.observer.event("moving_segment_started",**self.motion)
        try:
            self.move_leg(start_ned,OFFSET_NED,self.position_sim_ms,duration_ms=self.ramp_ms)
            self.motion["ramp_completed_ns"]=self.position_sim_ms*1_000_000
            self.motion_active=False
            self.settle(tuple(planned["end_ned_m"]),registered=True)
            self.motion["settled_end_ns"]=self.position_sim_ms*1_000_000
            if self.case=="diagnostic_silence": raise RuntimeError("moving fault did not interrupt the ramp")
            if not self.observe(4,tuple(planned["end_ned_m"])): raise RuntimeError("post-motion hover lost tracking")
            self.motion["post_hold_end_ns"]=self.position_sim_ms*1_000_000
            self.motion["outcome"]="completed"
            events["outcome"]="clean_motion_completed"
        finally:
            self.motion_active=False
            self.motion.update(end_ns=self.position_sim_ms*1_000_000,end_host_ns=host_ns())
            if self.supervision.stop_request is not None:
                self.motion["outcome"]="supervisor_aborted"
                events["outcome"]="supervisor_aborted"
            self.observer.event("moving_segment_ended",**self.motion)
