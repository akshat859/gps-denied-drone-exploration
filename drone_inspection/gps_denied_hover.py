"""Test GPS-disabled PX4 position control in local SITL."""

import argparse
import json
import math
import subprocess
import sys
from bisect import bisect_right
from collections import Counter
from itertools import pairwise
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from .clearance import read_trajectory
from .lidar_gap_trial import error_metrics
from .lidar_odometry import LidarOdometry
from .multilevel import free_voxels, read_room
from .planned_leg import landing_column_clear, point_segment_distance, sampled_airframe_clearance
from .px4_pose_trial import angle_difference, heading, px4_orientation
from .registered_handoff import handoff_files, leg_envelope_confirmed
from .replay import MAX_SKEW_NS, MODEL, timestamp_ns
from .sitl_route import Flight, PLANNED_SPEED_M_S, ned_delta
from .vertical_trial import TRACKING_RESERVE_M, clearance_bound
from .voxel_coverage import write_map

HOVER_HEIGHT_M = 1.25
POSE_VARIANCE_M2 = 0.03 ** 2
LEG_RAMP_MS = 6000
TURN_MS = 5000
TURN_RAD = math.radians(135)
EAST_SURVEY_TURN_RAD = math.radians(105)
FAR_SIDE_TURN_RAD = math.radians(35)
MAX_TURN_GAP_NS = 2_500_000_000
LIVE_SCAN_MAX_AGE_NS = 180_000_000
REGISTERED_SETTLE_DISTANCE_M = 0.06
REGISTERED_SETTLE_AGREEMENT_M = 0.04
CONFLICT_REOBSERVATION_AFTER_LEGS = 10
TURN_TRIAL = "reference_wall_turn"
COVERAGE_TRIAL = "two_height_survey"
EXTENDED_COVERAGE_TRIAL = "extended_survey"
EAST_COVERAGE_TRIAL = "east_survey"
FAR_SIDE_COVERAGE_TRIAL = "far_side_survey"
EAST_LAUNCH_TRIAL = "east_launch_survey"
CROSSING_ONLY_TRIAL = "crossing_only"
LOW_LAYER_TRIAL = "low_layer_survey"
LOW_LAYER_HEIGHT_M = 0.83
SOUTH_PLATFORM_TRIAL = "south_platform_survey"
SOUTH_PLATFORM_HEIGHT_M = 1.70
NORTHWEST_TRIAL = "northwest_survey"
NORTHWEST_HEIGHT_M = 1.05
SOUTH_EDGE_TRIAL = "south_edge_survey"
SOUTH_EDGE_HEIGHT_M = 1.34
BEAM_NORTH_TRIAL = "beam_north_survey"
BEAM_NORTH_HEIGHT_M = 1.82
EAST_WALL_TRIAL = "east_wall_survey"
SOUTH_PARTITION_TRIAL = "south_partition_survey"
BEAM_WEST_TRIAL = "beam_west_survey"
BOUNDED_HEADING_TRIALS = (CROSSING_ONLY_TRIAL, LOW_LAYER_TRIAL, SOUTH_PLATFORM_TRIAL, NORTHWEST_TRIAL,
                          SOUTH_EDGE_TRIAL, BEAM_NORTH_TRIAL, EAST_WALL_TRIAL, SOUTH_PARTITION_TRIAL,
                          BEAM_WEST_TRIAL)
CLIMBING_DIAGONAL_NED = (0.75, 0.50, -0.45)
LOW_SURVEY_OFFSET_NED = (0.35, 0.35, 0.75)
NORTH_SURVEY_OFFSET_NED = (3.2, 0.0, 0.0)
NORTH_SURVEY_RAMP_MS = 20_000
SURVEY_STOPS = (
    ("low", LOW_SURVEY_OFFSET_NED, LEG_RAMP_MS, -TURN_RAD),
    ("north", NORTH_SURVEY_OFFSET_NED, NORTH_SURVEY_RAMP_MS, -TURN_RAD),
    ("east", (0.55, 3.3, 0.0), 21_000, -EAST_SURVEY_TURN_RAD),
    ("far_side", (0.30, 2.05, -0.20), 15_000, -FAR_SIDE_TURN_RAD),
)
COVERAGE_STOPS = {
    COVERAGE_TRIAL: SURVEY_STOPS[:1],
    EXTENDED_COVERAGE_TRIAL: SURVEY_STOPS[:2],
    EAST_COVERAGE_TRIAL: SURVEY_STOPS[:3],
    FAR_SIDE_COVERAGE_TRIAL: SURVEY_STOPS,
    EAST_LAUNCH_TRIAL: (),
    CROSSING_ONLY_TRIAL: (),
    LOW_LAYER_TRIAL: (),
    SOUTH_PLATFORM_TRIAL: (),
    NORTHWEST_TRIAL: (),
    SOUTH_EDGE_TRIAL: (),
    BEAM_NORTH_TRIAL: (),
    EAST_WALL_TRIAL: (),
    SOUTH_PARTITION_TRIAL: (),
    BEAM_WEST_TRIAL: (),
}
LEG_OFFSETS_NED = {
    "horizontal_leg": (0.75, 0.0, 0.0),
    "three_axis_leg": CLIMBING_DIAGONAL_NED,
    TURN_TRIAL: CLIMBING_DIAGONAL_NED,
    COVERAGE_TRIAL: CLIMBING_DIAGONAL_NED,
    EXTENDED_COVERAGE_TRIAL: CLIMBING_DIAGONAL_NED,
    EAST_COVERAGE_TRIAL: CLIMBING_DIAGONAL_NED,
    FAR_SIDE_COVERAGE_TRIAL: CLIMBING_DIAGONAL_NED,
    EAST_LAUNCH_TRIAL: CLIMBING_DIAGONAL_NED,
    CROSSING_ONLY_TRIAL: (0.12, 2.20, 0.0),
    LOW_LAYER_TRIAL: (-0.60, 0.80, 0.0),
    SOUTH_PLATFORM_TRIAL: (0.25, 0.80, 0.0),
    NORTHWEST_TRIAL: (-0.10, 0.60, -0.60),
    SOUTH_EDGE_TRIAL: (0.04, 0.30, -0.52),
    BEAM_NORTH_TRIAL: (0.10, -0.55, -0.22),
    EAST_WALL_TRIAL: (0.35, 0.25, -0.35),
    SOUTH_PARTITION_TRIAL: (-0.06, 0.22, 0.28),
    BEAM_WEST_TRIAL: (0.35, 0.06, -0.34),
}


def recent_messages(path, after_ns):
    with path.open("rb") as file:
        end = file.seek(0, 2)
        start = max(0, end - 65_536)
        file.seek(start)
        lines = file.read(end - start).split(b"\n")
    for line in reversed(lines[int(start > 0):-1]):
        if not line:
            continue
        message = json.loads(line)
        stamp = timestamp_ns(message)
        if stamp <= after_ns:
            break
        yield stamp, message


def recent_pose(path, after_ns):
    for stamp, message in recent_messages(path, after_ns):
        for pose in message["pose"]:
            if pose.get("name") == MODEL:
                point = tuple(float(pose.get("position", {}).get(axis, 0)) for axis in "xyz")
                if all(map(math.isfinite, point)):
                    return stamp, point
    return None


def timed_sample(samples, stamp):
    """Pair a scan with the nearest telemetry sample inside the projection tolerance."""
    pair = min(samples, key=lambda sample: abs(sample[0] - stamp), default=None)
    return pair[1] if pair is not None and abs(pair[0] - stamp) <= MAX_SKEW_NS else None


def registered_hover_settled(position, target, fix, fix_age_ns):
    """Require recent LiDAR to agree with PX4 before leaving a registered waypoint."""
    return (fix is not None and -2 * MAX_SKEW_NS <= fix_age_ns <= LIVE_SCAN_MAX_AGE_NS
            and math.dist(position, target) <= REGISTERED_SETTLE_DISTANCE_M
            and math.dist(position, fix) <= REGISTERED_SETTLE_AGREEMENT_M)


def interpolate_position(truth, stamp):
    i = bisect_right(truth, stamp, key=lambda item: item[0]) - 1
    if i < 0:
        return None
    a, first = truth[i]
    if stamp == a:
        return first
    if i + 1 == len(truth):
        return None
    b, second = truth[i + 1]
    fraction = (stamp - a) / (b - a)
    return tuple(x + fraction * (y - x) for x, y in zip(first, second, strict=True))


def leg_setpoint(start, offset, elapsed_ms, duration_ms=LEG_RAMP_MS):
    fraction = min(1.0, max(0.0, elapsed_ms / duration_ms))
    progress = fraction * fraction * (3 - 2 * fraction)
    return tuple(p + progress * d for p, d in zip(start, offset, strict=True))


class Hover(Flight):
    def __init__(self, mavutil, run, *, live_lidar=False, map_origin=None, registered_legs=1,
                 range_aware_returns=False, registered_full_route=False, scan_file=None, neighboring_tiles=False,
                 repair_grazing=False, repair_walls=False, reconfirm_conflicts=False, global_view_planner=False,
                 ever_free_surface_exclusion=False, stable_verification=False):
        super().__init__(mavutil)
        self.run = run
        self.scan_file = scan_file or run / "scans.jsonl"
        self.feed = True
        self.pose_stamp = 0
        self.position_fix = None
        self.origin = None
        self.lidar = LidarOdometry() if live_lidar else None
        self.scan_stamp = 0
        self.attitude_start_ns = None
        self.yaw_setpoint = 0.0
        self.turn_scans = None
        self.allow_recent_heading = False
        self.learn_wall_references = False
        self.odometry_holds = []
        self.map_origin = map_origin
        self.map_poses = []
        self.registered_legs = registered_legs
        self.range_aware_returns = range_aware_returns
        self.neighboring_tiles = neighboring_tiles
        self.repair_grazing = repair_grazing
        self.repair_walls = repair_walls
        self.reconfirm_conflicts = reconfirm_conflicts
        self.global_view_planner = global_view_planner
        self.ever_free_surface_exclusion = ever_free_surface_exclusion
        self.stable_verification = stable_verification
        self.registered_full_route = registered_full_route
        self.odometry_alignment = Counter()

    def map_position(self):
        return tuple(p + o for p, o in zip(ned_delta(self.position), self.map_origin, strict=True))

    def paired_scan(self):
        now_ns = self.attitude.time_boot_ms * 1_000_000
        for stamp, scan in recent_messages(self.scan_file, self.scan_stamp):
            if now_ns - stamp > LIVE_SCAN_MAX_AGE_NS:
                self.scan_stamp = stamp
                self.odometry_alignment["stale_scan"] += 1
                return None
            attitude = timed_sample(self.attitude_samples, stamp)
            if attitude is not None:
                self.scan_stamp = stamp
                if attitude is not self.attitude:
                    self.odometry_alignment["paired_with_earlier_attitude"] += 1
                return stamp, scan, attitude
        return None

    def pump(self, target=None, yaw=None):
        super().pump(target, yaw)
        if not self.feed or self.heartbeat is None:
            return
        if self.lidar is None:
            sample = recent_pose(self.run / "poses.jsonl", self.pose_stamp)
            if sample is None:
                return
            self.pose_stamp, point = sample
            if self.origin is None:
                self.origin = point
            point = tuple(p - o for p, o in zip(point, self.origin, strict=True))
        else:
            if self.attitude is None:
                return
            sample = self.paired_scan()
            if sample is None:
                return
            stamp, scan, attitude = sample
            if self.attitude_start_ns is None:
                self.attitude_start_ns = stamp
            if stamp - self.attitude_start_ns < 2_000_000_000:
                return
            q = tuple(getattr(attitude, f"q{i}") for i in range(1, 5))
            if not all(map(math.isfinite, q)) or not math.isclose(math.hypot(*q), 1, abs_tol=0.001):
                return
            point = self.lidar.update(stamp, scan, q, allow_recent_heading=self.allow_recent_heading,
                                      learn_wall_references=self.learn_wall_references)
            if self.turn_scans is not None:
                self.turn_scans.append((stamp, *(t == stamp for t in self.lidar.horizontal.fix_times),
                                        point is not None))
            if point is None:
                self.odometry_alignment["rejected_by_odometry"] += 1
                return
            self.pose_stamp = stamp
            self.odometry_alignment["position_fixes"] += 1
            if self.map_origin is not None:
                local = timed_sample(self.position_samples, stamp)
                if local is not None:
                    position_enu = tuple(p + o for p, o in zip(ned_delta(local), self.map_origin, strict=True))
                    self.map_poses.append((stamp, position_enu, px4_orientation(q)))
        position = ned_delta(point)
        self.position_fix = position
        covariance = [math.nan] * 21
        for index in (0, 6, 11):
            covariance[index] = POSE_VARIANCE_M2
        # Only position is fused. No velocity or attitude measurements are sent.
        self.link.mav.odometry_send(
            self.pose_stamp // 1000, self.mav.MAV_FRAME_LOCAL_NED, self.mav.MAV_FRAME_BODY_FRD,
            *position, [math.nan] * 4, *([math.nan] * 6), covariance, [math.nan] * 21,
            estimator_type=self.mav.MAV_ESTIMATOR_TYPE_VISION, quality=100,
        )

    def wait(self, seconds, target=None, condition=lambda: False, *, yaw=None):
        until = monotonic() + seconds
        while monotonic() < until:
            self.pump(target, yaw)
            if condition():
                return True
            sleep(.02)
        return False

    def observe(self, seconds, target):
        end = self.position_sim_ms + round(seconds * 1000)
        self.wait(20 + seconds * 4, target, lambda: self.position_sim_ms >= end or not self.can_track(),
                  yaw=self.yaw_setpoint)
        return self.can_track() and self.position_sim_ms >= end

    def can_track(self):
        if not super().can_track():
            return False
        if self.lidar and self.feed:
            timeout = MAX_TURN_GAP_NS if self.turn_scans is not None else 400_000_000
            return self.position_sim_ms * 1_000_000 - self.pose_stamp < timeout
        return True

    def hold_for_odometry(self, target):
        """Stop advancing the setpoint while waiting briefly for fresh odometry."""
        cutoff = self.position_sim_ms + 1000
        offboard_tracking = super().can_track
        start = self.position_sim_ms
        recovered = self.wait(
            6, target, lambda: self.can_track() or not offboard_tracking()
            or self.position_sim_ms >= cutoff, yaw=self.yaw_setpoint,
        ) and self.can_track()
        self.odometry_holds.append(dict(start_ms=start, end_ms=self.position_sim_ms, recovered=recovered))
        return recovered

    def settle(self, target, *, registered=False):
        deadline = monotonic() + 60
        end_sim_ms = self.position_sim_ms + 16_000
        within_tolerance_since = None
        while super().can_track() and monotonic() < deadline and self.position_sim_ms < end_sim_ms:
            if not self.can_track():
                within_tolerance_since = None
                if not self.hold_for_odometry(target):
                    break
            self.pump(target, yaw=self.yaw_setpoint)
            settled = (registered_hover_settled(self.position, target, self.position_fix,
                                               self.position_sim_ms * 1_000_000 - self.pose_stamp)
                       if registered else math.dist(self.position, target) <= TRACKING_RESERVE_M)
            if not settled:
                within_tolerance_since = None
            elif within_tolerance_since is None:
                within_tolerance_since = self.position_sim_ms
            elif self.position_sim_ms - within_tolerance_since >= 2_000:
                return
            sleep(.02)
        raise RuntimeError("did not establish a steady hover within 16 simulation seconds")

    def run_leg(self, target, events):
        start = self.position_sim_ms
        offset = LEG_OFFSETS_NED[events["test"]]
        destination = leg_setpoint(target, offset, LEG_RAMP_MS)
        events["leg_start_ns"] = start * 1_000_000
        events["leg_start_ned_m"] = target
        events["leg_end_ned_m"] = destination
        print(f"Flying {offset[0]:g} m north, {offset[1]:g} m east, and {-offset[2]:g} m up.", flush=True)
        duration = 15_000 if events["test"] == CROSSING_ONLY_TRIAL else LEG_RAMP_MS
        self.move_leg(target, offset, start, duration_ms=duration)
        events["leg_ramp_end_ns"] = self.position_sim_ms * 1_000_000
        self.settle(destination)
        events["leg_settled_ns"] = self.position_sim_ms * 1_000_000
        if events["test"] == TURN_TRIAL or events["test"] in COVERAGE_STOPS:
            angle = {EAST_LAUNCH_TRIAL: math.radians(70), CROSSING_ONLY_TRIAL: -FAR_SIDE_TURN_RAD,
                     LOW_LAYER_TRIAL: -FAR_SIDE_TURN_RAD,
                     SOUTH_PLATFORM_TRIAL: -FAR_SIDE_TURN_RAD,
                     NORTHWEST_TRIAL: math.radians(55),
                     SOUTH_EDGE_TRIAL: -FAR_SIDE_TURN_RAD,
                     BEAM_NORTH_TRIAL: FAR_SIDE_TURN_RAD,
                     EAST_WALL_TRIAL: -math.radians(15 if self.neighboring_tiles else 25),
                     SOUTH_PARTITION_TRIAL: -math.radians(25),
                     BEAM_WEST_TRIAL: math.radians(25)}.get(events["test"], TURN_RAD)
            if events["test"] in BOUNDED_HEADING_TRIALS:
                events["use_recent_heading"] = True
            self.run_turn(destination, events, angle=angle)
        for name, offset, duration, angle in COVERAGE_STOPS.get(events["test"], ()):
            print(f"Moving to the {name} survey point.", flush=True)
            next_target = leg_setpoint(destination, offset, duration, duration)
            self.allow_recent_heading = name == "far_side"
            transit_start = self.position_sim_ms * 1_000_000
            try:
                self.move_leg(destination, offset, self.position_sim_ms, duration_ms=duration)
                self.settle(next_target)
            except RuntimeError:
                events["interrupted_transit_ns"] = self.position_sim_ms * 1_000_000
                raise
            finally:
                self.allow_recent_heading = False
            survey = {"use_recent_heading": True} if name == "far_side" else {}
            try:
                self.run_turn(next_target, survey, angle=angle, scan_file=f"{name}_turn_scans.json")
            finally:
                events[f"{name}_survey"] = survey
                survey["transit_start_ns"] = transit_start
            destination = next_target
        if "registered_sortie" in events:
            self.fly_registered_sortie(destination, events)
        elif self.map_origin is not None:
            self.fly_registered_leg(destination, events, events["registered_leg"])

    def fly_registered_sortie(self, target, events):
        sortie = events["registered_sortie"]
        visited = []
        for cycle in range(1, self.registered_legs + 2):
            final = cycle > self.registered_legs
            for attempt in range(3):
                checkpoint = len(sortie["handoffs"]) + 1
                result = {}
                sortie["handoffs"].append(result)
                print(f"Registered handoff {checkpoint}.", flush=True)
                onward_target = self.fly_registered_leg(target, events, result, checkpoint=checkpoint,
                                                        visited=visited, propose_route=not final,
                                                        remaining_route_sections=max(0, self.registered_legs - cycle + 1),
                                                        reobserve_conflicts=len(visited) >= CONFLICT_REOBSERVATION_AFTER_LEGS)
                sortie["outcome"] = result["outcome"]
                if result["outcome"] != "stale_observation" or attempt == 2:
                    break
                print("Holding for fresh scans before retrying the handoff.", flush=True)
                if not self.observe(0.7 + 0.2 * attempt, target):
                    break
                result["resampled"] = True
            if onward_target is None:
                return
            target = onward_target
            visited.append(result["segments"][-1]["target_enu_m"])
            survey = result["survey"] = {"leg_start_ns": self.position_sim_ms * 1_000_000,
                                         "leg_start_ned_m": target, "leg_end_ned_m": target,
                                         "requested_hold_s": result.get("survey_hold_s", 4)}
            sortie["outcome"] = "resurvey_incomplete"
            print("Collecting 360-degree scans at the new viewpoint.", flush=True)
            if not self.observe(survey["requested_hold_s"], target):
                raise RuntimeError("lost tracking during the registered survey hold")
            survey["leg_settled_ns"] = self.position_sim_ms * 1_000_000

    def wait_for_registered_map(self, worker, target, started):
        """Refresh telemetry before applying tracking guards after handoff I/O."""
        while worker.poll() is None and monotonic() - started < 45:
            self.pump(target, yaw=self.yaw_setpoint)
            if not super().can_track():
                break
            if not self.can_track() and not self.hold_for_odometry(target):
                break
            sleep(.02)
        self.pump(target, yaw=self.yaw_setpoint)

    def fly_registered_leg(self, target, events, result, *, checkpoint=None, visited=(), propose_route=True,
                           reobserve_conflicts=False, remaining_route_sections=None):
        handoff = self.position_sim_ms * 1_000_000
        q = tuple(getattr(self.attitude, f"q{i}") for i in range(1, 5))
        self.allow_recent_heading = True
        request_file, snapshot_file = handoff_files(self.run, checkpoint)
        result.update(handoff_ns=handoff, launch_origin_enu_m=self.map_origin, outcome="mapping")
        if checkpoint is not None:
            result["snapshot_file"] = snapshot_file.name
        poses = [pose for pose in self.map_poses if events["climb_start_ns"] <= pose[0] < handoff]
        poses.append((handoff, self.map_position(), px4_orientation(q)))
        self.map_poses = [pose for pose in self.map_poses if pose[0] > handoff - MAX_SKEW_NS]
        request_file.write_text(json.dumps({
            "handoff_ns": handoff, "climb_start_ns": events["climb_start_ns"], "poses": poses,
            "visited_goals": visited, "propose_route": propose_route, "reobserve_conflicts": reobserve_conflicts,
            "remaining_route_sections": remaining_route_sections,
            "range_aware_returns": self.range_aware_returns,
            "neighboring_tiles": self.neighboring_tiles,
            "repair_grazing": self.repair_grazing,
            "repair_walls": self.repair_walls,
            "reconfirm_conflicts": self.reconfirm_conflicts,
            "global_view_planner": self.global_view_planner,
            "ever_free_surface_exclusion": self.ever_free_surface_exclusion,
            "stable_verification": self.stable_verification,
            "use_heading_prior": self.neighboring_tiles,
            "full_route": self.registered_full_route,
        }) + "\n", encoding="utf-8")

        print("Building a registered LiDAR map while holding position.", flush=True)
        started = monotonic()
        with TemporaryDirectory(prefix="inspection-handoff-") as scratch:
            command = [sys.executable, "-m", "drone_inspection.registered_handoff", str(self.run), scratch]
            command.extend(("--scan-file", str(self.scan_file)))
            if checkpoint is not None:
                command.extend(("--checkpoint", str(checkpoint)))
            with subprocess.Popen(command) as worker:
                try:
                    self.wait_for_registered_map(worker, target, started)
                    result["mapping_and_planning_wall_s"] = monotonic() - started
                    if not self.can_track():
                        result["outcome"] = "handoff_tracking_lost"
                        return
                    status = worker.poll()
                    if status != 0:
                        result["outcome"] = "handoff_timeout" if status is None else "handoff_worker_failed"
                        return
                finally:
                    if worker.poll() is None:
                        worker.kill()
        snapshot = json.loads(snapshot_file.read_text(encoding="utf-8"))
        result["survey_hold_s"] = snapshot.get("survey_hold_s", 4)
        result["outcome"] = snapshot["outcome"]
        print(f"Registered planner outcome: {result['outcome']}", flush=True)
        if result["outcome"] != "route_proposed":
            return

        path = snapshot["path_m"]
        free = {tuple(cell) for cell in snapshot["free"]}
        result["segments"] = []
        result["outcome"] = "departure_hover_unsettled"
        self.settle(target, registered=True)
        for waypoint in path[1:]:
            current = self.map_position()
            if not self.can_track() or not leg_envelope_confirmed((current, waypoint), free):
                result["outcome"] = "departure_envelope_unconfirmed"
                return
            start = self.position_sim_ms
            start_ned = self.position
            end_ned = ned_delta(tuple(p - o for p, o in zip(waypoint, self.map_origin, strict=True)))
            offset = tuple(b - a for a, b in zip(start_ned, end_ned, strict=True))
            duration = max(1000, math.ceil(1500 * math.hypot(*offset) / PLANNED_SPEED_M_S))
            segment = dict(leg_start_ns=start * 1_000_000, leg_start_ned_m=start_ned,
                           leg_end_ned_m=end_ned, start_enu_m=current, target_enu_m=waypoint,
                           start_lidar_agreement_m=math.dist(start_ned, self.position_fix))
            result["segments"].append(segment)
            result["outcome"] = "interrupted_leg"
            print(f"Flying registered planner segment to {waypoint}.", flush=True)
            self.move_leg(start_ned, offset, start, duration_ms=duration)
            self.settle(end_ned, registered=True)
            segment["leg_settled_ns"] = self.position_sim_ms * 1_000_000
        result["outcome"] = "completed"
        return end_ned

    def move_leg(self, target, offset, start, *, duration_ms=LEG_RAMP_MS):
        deadline = monotonic() + 15 + 4 * duration_ms / 1000
        command = target
        while self.position_sim_ms - start < duration_ms:
            if not super().can_track() or monotonic() >= deadline:
                raise RuntimeError("lost Offboard tracking during the leg")
            if not self.can_track():
                paused = self.position_sim_ms
                if not self.hold_for_odometry(command):
                    raise RuntimeError("LiDAR odometry did not recover during the leg")
                start += self.position_sim_ms - paused
            command = leg_setpoint(target, offset, self.position_sim_ms - start, duration_ms)
            self.pump(command, yaw=self.yaw_setpoint)
            sleep(.02)

    def run_turn(self, target, events, *, angle=TURN_RAD, scan_file="turn_scans.json"):
        start = self.position_sim_ms
        events["turn_start_ns"] = start * 1_000_000
        events["turn_start_yaw_rad"] = self.yaw_setpoint
        events["commanded_turn_deg"] = math.degrees(angle)
        self.turn_scans = []
        self.allow_recent_heading = events.get("use_recent_heading", False)
        deadline = monotonic() + 55
        print(f"Turning {math.degrees(angle):g} degrees and back at the endpoint.", flush=True)
        try:
            while (elapsed := self.position_sim_ms - start) < 2 * TURN_MS:
                if not self.can_track() or monotonic() >= deadline:
                    raise RuntimeError("lost tracking during the turn")
                if math.dist(self.position, target) > 2 * TRACKING_RESERVE_M:
                    raise RuntimeError("PX4 position left the endpoint during the turn")
                fraction = min(elapsed, 2 * TURN_MS - elapsed) / TURN_MS
                yaw = self.yaw_setpoint + angle * fraction
                self.pump(target, yaw=math.remainder(yaw, 2 * math.pi))
                sleep(.02)
            events["turn_command_end_ns"] = self.position_sim_ms * 1_000_000
            if not self.observe(2, target):
                raise RuntimeError("lost tracking before the end of the turn hold")
            if events.get("use_recent_heading"):
                cutoff = self.position_sim_ms + 1500
                self.wait(8, target, lambda: self.walls_current() or not self.can_track()
                          or self.position_sim_ms >= cutoff, yaw=self.yaw_setpoint)
                if not self.can_track() or not self.walls_current():
                    raise RuntimeError("wall matches did not refresh after the turn")
            events["turn_end_ns"] = self.position_sim_ms * 1_000_000
        finally:
            events["turn_last_sample_ns"] = self.position_sim_ms * 1_000_000
            (self.run / scan_file).write_text(json.dumps({
                "columns": ["scan_ns", "east_matched", "north_matched", "position_sent"],
                "scans": self.turn_scans,
            }) + "\n", encoding="utf-8")
            self.turn_scans = None
            self.allow_recent_heading = False

    def walls_current(self):
        now = self.position_sim_ms * 1_000_000
        return all(0 <= now - t < 250_000_000 for t in self.lidar.horizontal.fix_times)

    def run_hover(self, dropout_s, *, leg=None):
        m = self.mav
        self.learn_wall_references = leg in (FAR_SIDE_COVERAGE_TRIAL, CROSSING_ONLY_TRIAL, SOUTH_PLATFORM_TRIAL,
                                            SOUTH_EDGE_TRIAL, BEAM_NORTH_TRIAL, EAST_WALL_TRIAL,
                                            SOUTH_PARTITION_TRIAL, BEAM_WEST_TRIAL)
        self.allow_recent_heading = leg in BOUNDED_HEADING_TRIALS
        hover_height = {LOW_LAYER_TRIAL: LOW_LAYER_HEIGHT_M, SOUTH_PLATFORM_TRIAL: SOUTH_PLATFORM_HEIGHT_M,
                        NORTHWEST_TRIAL: NORTHWEST_HEIGHT_M,
                        SOUTH_EDGE_TRIAL: SOUTH_EDGE_HEIGHT_M,
                        BEAM_NORTH_TRIAL: BEAM_NORTH_HEIGHT_M}.get(leg, HOVER_HEIGHT_M)
        events = {"requested_dropout_s": dropout_s, "target_height_m": hover_height,
                  "external_position_source": "lidar_imu_attitude" if self.lidar else "gazebo_pose"}
        if leg:
            events["test"] = leg
            del events["requested_dropout_s"]
        if self.map_origin is not None and self.registered_legs > 1:
            events["registered_sortie"] = {"outcome": "survey_incomplete", "requested_legs": self.registered_legs,
                                           "handoffs": []}
        elif self.map_origin is not None:
            events["registered_leg"] = {"outcome": "survey_incomplete"}
        try:
            if not self.wait(60, condition=lambda: self.heartbeat is not None):
                raise RuntimeError("no PX4 heartbeat")
            self.command(m.MAV_CMD_SET_MESSAGE_INTERVAL, m.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 40_000)
            if self.lidar:
                self.command(m.MAV_CMD_SET_MESSAGE_INTERVAL, m.MAVLINK_MSG_ID_ATTITUDE_QUATERNION, 20_000)
            if not self.wait(20, condition=lambda: self.position is not None and self.pose_stamp > 0):
                raise RuntimeError("no local position or pose feed")
            self.wait(3)
            if self.lidar:
                events["lidar_origin_ns"] = self.lidar.anchor_ns
                self.yaw_setpoint = heading(tuple(getattr(self.attitude, f"q{i}") for i in range(1, 5)))
            ground = self.position
            for _ in range(4):
                self.wait(2, ground, yaw=self.yaw_setpoint)
                self.command(m.MAV_CMD_DO_SET_MODE, m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6)
                if self.wait(3, ground, self.offboard, yaw=self.yaw_setpoint):
                    self.command(m.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                    if self.wait(3, ground, self.armed, yaw=self.yaw_setpoint):
                        break
            else:
                raise RuntimeError("could not arm in Offboard with external position")

            start = self.position_sim_ms
            events["climb_start_ns"] = start * 1_000_000
            deadline = monotonic() + 45
            target = (*ground[:2], ground[2] - hover_height)
            climb_ms = 7000 if self.lidar else 5000
            command = ground
            while self.position_sim_ms - start < climb_ms:
                if not super().can_track() or monotonic() >= deadline:
                    raise RuntimeError("lost Offboard tracking during climb")
                if not self.can_track():
                    paused = self.position_sim_ms
                    if not self.hold_for_odometry(command):
                        raise RuntimeError("LiDAR odometry did not recover during climb")
                    start += self.position_sim_ms - paused
                up = hover_height * (self.position_sim_ms - start) / climb_ms
                command = (*ground[:2], ground[2] - up)
                self.pump(command, yaw=self.yaw_setpoint)
                sleep(.02)
            self.settle(target)

            if leg:
                self.run_leg(target, events)
                return

            if self.origin is not None:
                events["pose_origin_enu_m"] = self.origin
            events["dropout_start_ns"] = self.position_sim_ms * 1_000_000
            self.feed = False
            print(f"Pausing external pose updates for {dropout_s:g} simulation seconds.", flush=True)
            stayed_offboard = self.observe(dropout_s, target)
            events["dropout_end_ns"] = self.position_sim_ms * 1_000_000
            if stayed_offboard:
                self.feed = True
                print("External pose updates resumed.", flush=True)
                received = self.wait(5, target, lambda: self.pose_stamp >= events["dropout_end_ns"],
                                     yaw=self.yaw_setpoint)
                events["outcome"] = "resumed" if received and self.observe(3, target) else "lost_offboard_after_resume"
                events["recovery_end_ns"] = self.position_sim_ms * 1_000_000
            else:
                events["outcome"] = "left_offboard_during_dropout"
                print("PX4 left Offboard during the dropout.", flush=True)
        finally:
            try:
                if self.armed():
                    events["landing_requested"] = True
                    self.command(m.MAV_CMD_NAV_LAND, 0, 0, 0, math.nan, math.nan, math.nan, math.nan)
                    if not self.wait(35, condition=lambda: not self.armed()):
                        raise RuntimeError("PX4 did not disarm after the landing request")
                    events["disarm_confirmed_by_heartbeat"] = True
                    print("PX4 landed and disarmed.", flush=True)
            finally:
                if self.odometry_holds:
                    events["odometry_holds"] = self.odometry_holds
                if self.odometry_alignment:
                    events["odometry_alignment"] = dict(self.odometry_alignment)
                (self.run / "hover_events.json").write_text(json.dumps(events, indent=2) + "\n", encoding="utf-8")


def indices(data, a, b):
    return [i for i, t in enumerate(data["timestamp"]) if a <= int(t) * 1000 < b]


def lidar_fix_errors(visual, truth, origin, start, end):
    errors = []
    for j in indices(visual, start, end):
        point = interpolate_position(truth, int(visual["timestamp_sample"][j]) * 1000)
        if point is None:
            continue
        offset = tuple(p - o for p, o in zip(point, origin, strict=True))
        estimate = tuple(float(visual[f"position[{i}]"][j]) for i in range(3))
        errors.append(math.dist(estimate, ned_delta(offset)))
    return errors


def score_leg(events, truth, local, flags, visual, room, obstacles, report):
    if "leg_settled_ns" not in events:
        report["passed"] = False
        return
    origin = interpolate_position(truth, events["lidar_origin_ns"])
    start, end = (events[k] for k in ("leg_start_ns", "leg_settled_ns"))
    start_point = interpolate_position(truth, start)
    finish = interpolate_position(truth, end)
    if origin is None or start_point is None or finish is None:
        raise ValueError("Gazebo recording does not cover the leg")
    samples = indices(local, start, end)
    ev_samples = indices(flags, start, end)
    fix_stamps = [int(visual["timestamp"][i]) * 1000 for i in indices(visual, start, end)]
    maximum_gap_s = max(b - a for a, b in zip([start, *fix_stamps], [*fix_stamps, end], strict=True)) / 1e9
    fixes = lidar_fix_errors(visual, truth, origin, start, end)
    observed = [start_point, *(p for t, p in truth if start < t < end), finish]
    local_enu = [tuple(p - o for p, o in zip(point, origin, strict=True)) for point in observed]
    path_start = events["leg_start_ned_m"]
    path_end = events.get("leg_end_ned_m")
    if path_end is None:
        path_end = leg_setpoint(path_start, LEG_OFFSETS_NED[events["test"]], LEG_RAMP_MS)
    errors = []
    for i in samples:
        point = interpolate_position(truth, int(local["timestamp_sample"][i]) * 1000)
        if point is not None:
            reference = ned_delta(tuple(p - o for p, o in zip(point, origin, strict=True)))
            estimate = tuple(float(local[axis][i]) for axis in "xyz")
            errors.append(math.dist(estimate, reference))
    report.update(
        commanded_leg_length_m=math.dist(path_start, path_end),
        north_displacement_m=finish[1] - start_point[1],
        east_displacement_m=finish[0] - start_point[0],
        altitude_change_m=finish[2] - start_point[2],
        horizontal_displacement_m=math.dist(finish[:2], start_point[:2]),
        altitude_range_m=max(p[2] for p in observed) - min(p[2] for p in observed),
        maximum_distance_to_leg_m=max(point_segment_distance(ned_delta(p), path_start, path_end) for p in local_enu),
        endpoint_error_m=math.dist(ned_delta(local_enu[-1]), path_end),
        minimum_sampled_airframe_clearance_m=sampled_airframe_clearance(observed, room, obstacles),
        local_position_sample_count=len(samples),
        invalid_local_position_samples=sum(not (local["xy_valid"][i] and local["z_valid"][i]) for i in samples),
        external_position_fused_throughout=bool(ev_samples) and all(flags["cs_ev_pos"][i] for i in ev_samples),
        max_odometry_receipt_interval_s=maximum_gap_s,
        scored_lidar_fixes=len(fixes),
        lidar_3d_position_error=error_metrics(fixes) if fixes else None,
        px4_3d_position_error=error_metrics(errors) if errors else None,
    )
    report["passed"] = bool(
        not (report["gps_aiding_enabled"] or report["gps_fused"] or report["invalid_local_position_samples"])
        and report["external_position_fused_throughout"] and report["landed_and_disarmed"]
        and fixes and errors and len(errors) == len(samples) and len(fixes) == len(fix_stamps)
        and all(map(math.isfinite, (*fixes, *errors)))
        and max(max(fixes), max(errors), report["maximum_distance_to_leg_m"], report["endpoint_error_m"])
        <= TRACKING_RESERVE_M
        and report["minimum_sampled_airframe_clearance_m"] >= TRACKING_RESERVE_M
    )


def score_turn(run, events, truth, local, visual, room, obstacles, attitude, report,
               *, report_key="turn", scan_file="turn_scans.json", require_wall_gap=True):
    start = events.get("turn_start_ns")
    end = events.get("turn_last_sample_ns")
    if start is None or end is None or end <= start:
        report["passed"] = False
        return
    origin = interpolate_position(truth, events["lidar_origin_ns"])
    hold_start = interpolate_position(truth, start)
    if origin is None or hold_start is None:
        raise ValueError("Gazebo recording does not cover the turn anchor")
    observations = [hold_start, *(p for t, p in truth if start < t <= end)]
    scans = json.loads((run / scan_file).read_text(encoding="utf-8"))["scans"]
    last_seen = [start, start]
    maximum_wall_gap = [0, 0]
    for stamp, east_matched, north_matched, _ in scans:
        for axis, matched in enumerate((east_matched, north_matched)):
            if matched:
                maximum_wall_gap[axis] = max(maximum_wall_gap[axis], stamp - last_seen[axis])
                last_seen[axis] = stamp
    for axis in range(2):
        maximum_wall_gap[axis] = max(maximum_wall_gap[axis], end - last_seen[axis])
    fixes = lidar_fix_errors(visual, truth, origin, start, end)
    receipts = [int(visual["timestamp"][i]) * 1000 for i in indices(visual, start, end)]
    longest_fix_gap = max(b - a for a, b in zip([start, *receipts], [*receipts, end], strict=True))
    yaws = [heading(tuple(float(attitude[f"q[{i}]"][j]) for i in range(4)))
            for j in indices(attitude, start, end)]
    direction = math.copysign(1, events["commanded_turn_deg"])
    heading_change = [direction * math.degrees(angle_difference(yaw, events["turn_start_yaw_rad"])) for yaw in yaws]
    local_samples = indices(local, start, end)
    errors = []
    for i in local_samples:
        point = interpolate_position(truth, int(local["timestamp_sample"][i]) * 1000)
        if point is not None:
            reference = ned_delta(tuple(p - o for p, o in zip(point, origin, strict=True)))
            errors.append(math.dist(tuple(float(local[axis][i]) for axis in "xyz"), reference))
    recovered = all(end - stamp < 250_000_000 for stamp in last_seen)
    turn = dict(
        completed="turn_end_ns" in events,
        maximum_heading_change_deg=max(heading_change, default=None),
        final_heading_error_deg=abs(heading_change[-1]) if heading_change else None,
        maximum_wall_match_gap_s=dict(zip(("east_axis", "north_axis"),
                                          (gap / 1e9 for gap in maximum_wall_gap), strict=True)),
        both_wall_matches_recovered=bool(scans) and recovered,
        maximum_odometry_receipt_interval_s=longest_fix_gap / 1e9,
        odometry_updates=len(receipts),
        local_position_samples=len(local_samples),
        local_invalid_samples=sum(not (local["xy_valid"][i] and local["z_valid"][i]) for i in local_samples),
        maximum_excursion_m=max(math.dist(hold_start, p) for p in observations),
        minimum_sampled_airframe_clearance_m=sampled_airframe_clearance(observations, room, obstacles),
        maximum_lidar_error_m=max(fixes, default=None),
        maximum_px4_error_m=max(errors, default=None),
    )
    turn["passed"] = bool(
        turn["completed"] and heading_change and max(heading_change) >= abs(events["commanded_turn_deg"]) - 15
        and turn["final_heading_error_deg"] <= 10
        and (not require_wall_gap or max(maximum_wall_gap) >= 400_000_000) and turn["both_wall_matches_recovered"]
        and not turn["local_invalid_samples"] and len(errors) == len(local_samples)
        and fixes and errors and all(map(math.isfinite, (*fixes, *errors)))
        and max(max(fixes), max(errors), turn["maximum_excursion_m"]) <= TRACKING_RESERVE_M
        and turn["minimum_sampled_airframe_clearance_m"] >= TRACKING_RESERVE_M
    )
    report[report_key] = turn
    report["passed"] &= turn["passed"]


def score_registered_leg(run, result, report, truth, local, flags, visual, room, obstacles):
    snapshot_path = run / result.get("snapshot_file", "handoff_map.json")
    if not snapshot_path.is_file():
        result["passed"] = False
        return
    snapshot = json.loads(snapshot_path.read_text(encoding="utf-8"))
    if "free" not in snapshot:
        result["passed"] = False
        return
    free = {tuple(cell) for cell in snapshot["free"]}
    reference = free_voxels(room, obstacles)
    false = {tuple(cell) for cell in snapshot["ever_free"]} - reference
    map_name = snapshot_path.stem.replace("handoff_map", "handoff_coverage", 1)
    write_map(run / f"{map_name}.svg", room, free, {tuple(cell) for cell in snapshot["blocked"]})
    result.update(confirmed_reference_free=len(free & reference), reference_free_total=len(reference),
                  false_free_voxels=sorted(false), scan_count=snapshot["scans"],
                  range_aware_returns=snapshot.get("range_aware_returns", False),
                  neighboring_tiles=snapshot.get("neighboring_tiles", False),
                  grazing_returns_retired=snapshot.get("grazing_returns_retired", 0),
                  wall_returns_retired=snapshot.get("wall_returns_retired", 0),
                  reconfirmed_conflicts=snapshot.get("reconfirmed_conflicts", 0),
                  full_route=snapshot.get("full_route", False),
                  last_scan_age_s=snapshot["last_scan_age_s"], candidate_path_m=snapshot["path_m"])
    if result["outcome"] == "map_updated" or result.get("resampled"):
        result["passed"] = not false
        return
    passed = result["outcome"] == "completed" and not false
    origin = interpolate_position(truth, report["lidar_origin_ns"])
    if origin is None:
        result["passed"] = False
        return
    translation = tuple(a - b for a, b in zip(origin, result["launch_origin_enu_m"], strict=True))
    segments = result.get("segments", ())
    for segment in segments:
        segment_report = {k: report[k] for k in ("gps_aiding_enabled", "gps_fused", "landed_and_disarmed")}
        score_leg(dict(segment, lidar_origin_ns=report["lidar_origin_ns"]), truth, local, flags, visual,
                  room, obstacles, segment_report)
        path = (segment["start_enu_m"], segment["target_enu_m"])
        physical = tuple(tuple(a + b for a, b in zip(point, translation, strict=True)) for point in path)
        segment_report["planned_airframe_clearance_m"] = clearance_bound(physical, room, obstacles)
        segment_report["landing_column_clear"] = landing_column_clear(physical, obstacles)
        segment_report["passed"] &= (
            leg_envelope_confirmed(path, free) and segment_report["landing_column_clear"]
            and segment_report["planned_airframe_clearance_m"] >= TRACKING_RESERVE_M
        )
        segment["score"] = segment_report
        passed &= segment_report["passed"]
    destinations = [segment["target_enu_m"] for segment in segments]
    result["passed"] = bool(passed and destinations and destinations == snapshot["path_m"][1:])


def score(run, world):
    from pyulog import ULog

    events = json.loads((run / "hover_events.json").read_text(encoding="utf-8"))
    leg = events.get("test") in LEG_OFFSETS_NED
    if not (leg or "dropout_end_ns" in events):
        print("The flight ended before the planned dropout.")
        return False
    log = ULog(str(run / "flight.ulg"), ["vehicle_local_position", "estimator_status_flags", "vehicle_status",
                                        "vehicle_visual_odometry", "vehicle_land_detected", "vehicle_attitude"])
    flags = log.get_dataset("estimator_status_flags").data
    status = log.get_dataset("vehicle_status").data
    local = log.get_dataset("vehicle_local_position").data
    visual = log.get_dataset("vehicle_visual_odometry").data
    landed = log.get_dataset("vehicle_land_detected").data
    gps_flags = ("cs_gnss_pos", "cs_gnss_vel", "cs_gps_hgt", "cs_gnss_yaw")
    gps_used = any(any(flags[k]) for k in gps_flags)
    truth = read_trajectory(run / "poses.jsonl", complete_lines_only=True)
    room, obstacles = read_room(world)
    report = dict(events, gps_aiding_enabled=bool(log.initial_parameters.get("EKF2_GPS_CTRL", -1)),
                  gps_fused=gps_used,
                  disarm_recorded_in_ulog=bool(status["arming_state"][-1] == 1),
                  landed_and_disarmed=bool(landed["landed"][-1] and events.get("disarm_confirmed_by_heartbeat")))
    if leg:
        score_leg(events, truth, local, flags, visual, room, obstacles, report)
        if events["test"] == TURN_TRIAL or events["test"] in COVERAGE_STOPS:
            attitude = log.get_dataset("vehicle_attitude").data
            score_turn(run, events, truth, local, visual, room, obstacles, attitude, report,
                       require_wall_gap=events["test"] == TURN_TRIAL)
        if events["test"] in COVERAGE_STOPS:
            previous = events
            for name, *_ in COVERAGE_STOPS[events["test"]]:
                survey = dict(events.get(f"{name}_survey", {}), lidar_origin_ns=events.get("lidar_origin_ns"))
                score_turn(run, survey, truth, local, visual, room, obstacles, attitude, report,
                           report_key=f"{name}_survey_turn", scan_file=f"{name}_turn_scans.json", require_wall_gap=False)
                if "turn_start_ns" not in survey:
                    break
                a, b = previous["turn_end_ns"], survey["turn_start_ns"]
                points = [p for t, p in truth if a <= t <= b]
                samples = indices(local, a, b)
                valid = bool(samples) and all(local["xy_valid"][i] and local["z_valid"][i] for i in samples)
                clearance = sampled_airframe_clearance(points, room, obstacles)
                key = "survey_transition" if name == "low" else f"{name}_survey_transition"
                report[key] = dict(local_position_valid=valid, minimum_airframe_clearance_m=clearance)
                report["passed"] &= valid and clearance >= TRACKING_RESERVE_M
                if name == "far_side":
                    origin = interpolate_position(truth, events["lidar_origin_ns"])
                    fixes = lidar_fix_errors(visual, truth, origin, survey.get("transit_start_ns", a), b)
                    report[key]["scored_lidar_fixes"] = len(fixes)
                    report[key]["maximum_lidar_error_m"] = max(fixes, default=None)
                    report["passed"] &= bool(fixes) and max(fixes) <= TRACKING_RESERVE_M
                previous = survey
        if "registered_leg" in report:
            score_registered_leg(run, report["registered_leg"], report, truth, local, flags, visual, room, obstacles)
            report["passed"] &= report["registered_leg"]["passed"]
        if "registered_sortie" in report:
            sortie = report["registered_sortie"]
            completed = 0
            for handoff in sortie["handoffs"]:
                score_registered_leg(run, handoff, report, truth, local, flags, visual, room, obstacles)
                if "survey" in handoff:
                    survey = dict(handoff["survey"], lidar_origin_ns=events["lidar_origin_ns"])
                    if "turn_scan_file" in survey:
                        score_turn(run, survey, truth, local, visual, room, obstacles, attitude, handoff,
                                   report_key="survey_score", scan_file=survey["turn_scan_file"], require_wall_gap=False)
                    else:
                        score = {k: report[k] for k in ("gps_aiding_enabled", "gps_fused", "landed_and_disarmed")}
                        score_leg(survey, truth, local, flags, visual, room, obstacles, score)
                        handoff["survey_score"] = score
                        handoff["passed"] &= score["passed"]
                completed += handoff["outcome"] == "completed"
            sortie["completed_legs"] = completed
            sortie["passed"] = (completed == sortie["requested_legs"] and sortie["outcome"] == "map_updated"
                                and all(h["passed"] for h in sortie["handoffs"]))
            report["passed"] &= sortie["passed"]
        (run / "leg_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(report, indent=2))
        return report["passed"]

    cut, resume = (events[key] for key in ("dropout_start_ns", "dropout_end_ns"))
    recovery_end = events.get("recovery_end_ns", resume)

    # A packet already in flight can arrive just after the controller cuts the feed.
    receipt_times = [int(t) * 1000 for t in visual["timestamp"] if t]
    cutoff_grace_ns = 100_000_000
    last_update = max((t for t in receipt_times if t < cut + cutoff_grace_ns), default=cut)
    first_update = min((t for t in receipt_times if t >= resume), default=None)
    start = max(cut, last_update + 1)

    before = indices(flags, cut - 2_000_000_000, cut)
    during = indices(local, start, resume)
    after = indices(flags, resume, recovery_end)
    dropout_flags = indices(flags, start, resume)
    origin = interpolate_position(truth, start)
    live_lidar = events.get("external_position_source") == "lidar_imu_attitude"
    frame_origin = (interpolate_position(truth, events["lidar_origin_ns"]) if live_lidar
                    else events["pose_origin_enu_m"])
    if frame_origin is None or origin is None:
        raise ValueError("Gazebo recording does not cover the odometry origin and dropout start")
    points = [p for t, p in truth if start <= t <= recovery_end]
    error = []
    for j in during:
        sample_ns = int(local["timestamp_sample"][j]) * 1000
        point = interpolate_position(truth, sample_ns)
        if point is None:
            continue
        offset = tuple(p - o for p, o in zip(point, frame_origin, strict=True))
        estimate = tuple(float(local[axis][j]) for axis in "xyz")
        error.append(math.dist(estimate, ned_delta(offset)))
    report.update(external_position_fused_before=any(flags["cs_ev_pos"][i] for i in before),
                  external_position_fused_after=any(flags["cs_ev_pos"][i] for i in after),
                  inertial_dead_reckoning_during_dropout=any(flags["cs_inertial_dead_reckoning"][i] for i in dropout_flags),
                  local_position_samples_during_dropout=len(during),
                  local_xy_invalid_samples_during_dropout=sum(not local["xy_valid"][i] for i in during),
                  local_z_invalid_samples_during_dropout=sum(not local["z_valid"][i] for i in during),
                  received_updates_during_dropout=len(indices(visual, start, resume)),
                  updates_received_after_cut_before_gap=len(indices(visual, cut, start)),
                  dropout_duration_sim_s=(resume - cut) / 1e9,
                  odometry_receipt_gap_sim_s=(first_update - last_update) / 1e9 if first_update is not None else None,
                  scored_position_samples=len(error), max_local_3d_position_error_m=max(error, default=None),
                  maximum_horizontal_excursion_m=max((math.dist(origin[:2], p[:2]) for p in points), default=None),
                  maximum_altitude_excursion_m=max((abs(origin[2] - p[2]) for p in points), default=None),
                  maximum_3d_excursion_m=max((math.dist(origin, p) for p in points), default=None),
                  minimum_sampled_airframe_clearance_m=sampled_airframe_clearance(points, room, obstacles) if points else None)
    report["passed"] = bool(
        events["outcome"] == "resumed"
        and not (report["gps_aiding_enabled"] or gps_used or report["received_updates_during_dropout"])
        and report["external_position_fused_before"] and report["external_position_fused_after"]
        and report["dropout_duration_sim_s"] >= events["requested_dropout_s"]
        and first_update is not None
        and report["odometry_receipt_gap_sim_s"] >= events["requested_dropout_s"] - cutoff_grace_ns / 1e9
        and not (report["local_xy_invalid_samples_during_dropout"] or report["local_z_invalid_samples_during_dropout"])
        and during and len(error) == len(during) and all(math.isfinite(value) for value in error)
        and report["max_local_3d_position_error_m"] <= TRACKING_RESERVE_M
        and points and report["maximum_3d_excursion_m"] <= TRACKING_RESERVE_M
        and report["minimum_sampled_airframe_clearance_m"] >= TRACKING_RESERVE_M
        and report["landed_and_disarmed"]
    )
    if live_lidar:
        fixes = lidar_fix_errors(visual, truth, frame_origin, events["climb_start_ns"], recovery_end)
        report["scored_lidar_fixes"] = len(fixes)
        report["lidar_3d_position_error"] = error_metrics(fixes) if fixes else None
        report["passed"] &= bool(fixes and all(math.isfinite(e) for e in fixes) and max(fixes) <= TRACKING_RESERVE_M)
    (run / "hover_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return report["passed"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--score", action="store_true")
    parser.add_argument("--world", type=Path)
    parser.add_argument("--dropout-s", type=float, default=2.4)
    parser.add_argument("--live-lidar", action="store_true")
    parser.add_argument("--scan-file", type=Path)
    parser.add_argument("--registered-onward-origin-enu", type=float, nargs=3, metavar=("EAST", "NORTH", "UP"))
    parser.add_argument("--registered-legs", type=int, default=1)
    parser.add_argument("--range-aware-returns", action="store_true")
    parser.add_argument("--neighboring-tiles", action="store_true")
    parser.add_argument("--repair-grazing", action="store_true")
    parser.add_argument("--repair-wall-returns", action="store_true")
    parser.add_argument("--reconfirm-conflicts", action="store_true")
    parser.add_argument("--global-view-planner", action="store_true")
    parser.add_argument("--ever-free-surface-exclusion", action="store_true")
    parser.add_argument("--stable-verification", action="store_true")
    parser.add_argument("--registered-full-route", action="store_true")
    legs = parser.add_mutually_exclusive_group()
    legs.add_argument("--horizontal-leg", dest="leg", action="store_const", const="horizontal_leg")
    legs.add_argument("--three-axis-leg", dest="leg", action="store_const", const="three_axis_leg")
    legs.add_argument("--reference-wall-turn", dest="leg", action="store_const", const=TURN_TRIAL)
    legs.add_argument("--two-height-survey", dest="leg", action="store_const", const=COVERAGE_TRIAL)
    legs.add_argument("--extended-survey", dest="leg", action="store_const", const=EXTENDED_COVERAGE_TRIAL)
    legs.add_argument("--east-survey", dest="leg", action="store_const", const=EAST_COVERAGE_TRIAL)
    legs.add_argument("--far-side-survey", dest="leg", action="store_const", const=FAR_SIDE_COVERAGE_TRIAL)
    legs.add_argument("--east-launch-survey", dest="leg", action="store_const", const=EAST_LAUNCH_TRIAL)
    legs.add_argument("--crossing-only", dest="leg", action="store_const", const=CROSSING_ONLY_TRIAL)
    legs.add_argument("--low-layer-survey", dest="leg", action="store_const", const=LOW_LAYER_TRIAL)
    legs.add_argument("--south-platform-survey", dest="leg", action="store_const", const=SOUTH_PLATFORM_TRIAL)
    legs.add_argument("--northwest-survey", dest="leg", action="store_const", const=NORTHWEST_TRIAL)
    legs.add_argument("--south-edge-survey", dest="leg", action="store_const", const=SOUTH_EDGE_TRIAL)
    legs.add_argument("--beam-north-survey", dest="leg", action="store_const", const=BEAM_NORTH_TRIAL)
    legs.add_argument("--east-wall-survey", dest="leg", action="store_const", const=EAST_WALL_TRIAL)
    legs.add_argument("--south-partition-survey", dest="leg", action="store_const", const=SOUTH_PARTITION_TRIAL)
    legs.add_argument("--beam-west-survey", dest="leg", action="store_const", const=BEAM_WEST_TRIAL)
    args = parser.parse_args()
    if args.score:
        raise SystemExit(0 if score(args.run, args.world) else 1)
    if args.leg and not args.live_lidar:
        parser.error("leg trials require --live-lidar")
    if args.registered_onward_origin_enu is not None:
        if args.leg != EAST_WALL_TRIAL or not all(map(math.isfinite, args.registered_onward_origin_enu)):
            parser.error("the registered onward leg requires a finite launch origin and the east-wall survey")
    if args.registered_legs < 1 or (args.registered_legs > 1 and args.registered_onward_origin_enu is None):
        parser.error("multiple registered legs require a registered launch origin")
    if (args.range_aware_returns or args.neighboring_tiles or args.repair_grazing or args.repair_wall_returns
        or args.reconfirm_conflicts or args.global_view_planner or args.ever_free_surface_exclusion or args.stable_verification
        ) and args.registered_onward_origin_enu is None:
        parser.error("surface matching requires a registered launch origin")
    if args.registered_full_route and args.registered_onward_origin_enu is None:
        parser.error("full registered routes require a registered launch origin")
    if args.stable_verification and not (args.registered_full_route and args.global_view_planner and args.reconfirm_conflicts):
        parser.error("stable verification requires full-route global planning and conflict reconfirmation")
    if not args.leg and not 0.5 <= args.dropout_s <= 8:
        parser.error("dropout duration must be between 0.5 and 8 seconds")
    from pymavlink import mavutil
    if not mavutil.mavlink20():
        parser.error("external position requires MAVLink 2")
    controller = Hover(mavutil, args.run, live_lidar=args.live_lidar,
                       map_origin=args.registered_onward_origin_enu,
                       registered_legs=args.registered_legs,
                       range_aware_returns=args.range_aware_returns,
                       registered_full_route=args.registered_full_route,
                       scan_file=args.scan_file, neighboring_tiles=args.neighboring_tiles,
                       repair_grazing=args.repair_grazing, repair_walls=args.repair_wall_returns,
                       reconfirm_conflicts=args.reconfirm_conflicts, global_view_planner=args.global_view_planner,
                       ever_free_surface_exclusion=args.ever_free_surface_exclusion,
                       stable_verification=args.stable_verification)
    controller.run_hover(args.dropout_s, leg=args.leg)
