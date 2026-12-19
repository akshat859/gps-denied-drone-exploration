"""Fly a short scripted inspection route in the local PX4/Gazebo simulator."""

import argparse
import json
import math
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from itertools import pairwise
from multiprocessing import get_context
from pathlib import Path
from time import monotonic, sleep

from .clearance import AIRFRAME_RADIUS_M
from .frontier_3d import swept_cells
from .multilevel import read_room
from .planned_leg import MappingState, captured_position, first_leg, landing_column_clear, select
from .vertical_trial import TRACKING_RESERVE_M, clearance_bound

# Local north, east, and up offsets from the spawn point, in meters.
ROUTE = ((0, 0, 1.0), (0, 1.5, 1.0), (0, 1.5, 1.75), (1.75, 1.5, 1.75))
RATE_HZ = 20
SPEED_M_S = 0.4
POSITION_TOLERANCE_M = 0.20
PLANNED_SPEED_M_S = 0.25
PLANNED_TOLERANCE_M = 0.05


def ned_delta(enu):
    east, north, up = enu
    return north, east, -up


class Flight:
    def __init__(self, mavutil):
        self.link = mavutil.mavlink_connection("udpin:127.0.0.1:14550", source_system=255, source_component=190)
        self.mav = mavutil.mavlink
        self.started = monotonic()
        self.next_heartbeat = 0.0
        self.heartbeat = None
        self.position = None
        self.position_time = 0.0
        self.position_sim_ms = None
        self.attitude = None
        self.attitude_samples = deque(maxlen=32)
        self.position_samples = deque(maxlen=32)

    def pump(self, target=None, yaw=None):
        now = monotonic()
        if now >= self.next_heartbeat:
            self.link.mav.heartbeat_send(self.mav.MAV_TYPE_GCS, self.mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.next_heartbeat = now + 0.75
        if target is not None:
            m = self.mav
            mask = (m.POSITION_TARGET_TYPEMASK_VX_IGNORE | m.POSITION_TARGET_TYPEMASK_VY_IGNORE
                    | m.POSITION_TARGET_TYPEMASK_VZ_IGNORE | m.POSITION_TARGET_TYPEMASK_AX_IGNORE
                    | m.POSITION_TARGET_TYPEMASK_AY_IGNORE | m.POSITION_TARGET_TYPEMASK_AZ_IGNORE
                    | m.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
            if yaw is None:
                mask |= m.POSITION_TARGET_TYPEMASK_YAW_IGNORE
            self.link.mav.set_position_target_local_ned_send(
                int((now - self.started) * 1000), 1, 1, m.MAV_FRAME_LOCAL_NED, mask,
                *target, 0, 0, 0, 0, 0, 0, yaw if yaw is not None else 0, 0,
            )
        for _ in range(200):
            message = self.link.recv_match()
            if message is None:
                break
            if (message.get_srcSystem(), message.get_srcComponent()) != (1, 1):
                continue
            if message.get_type() == "HEARTBEAT" and message.autopilot == self.mav.MAV_AUTOPILOT_PX4:
                self.heartbeat = message
            elif message.get_type() == "LOCAL_POSITION_NED":
                self.position = (message.x, message.y, message.z)
                self.position_time = now
                self.position_sim_ms = message.time_boot_ms
                self.position_samples.append((message.time_boot_ms * 1_000_000, self.position))
            elif message.get_type() == "ATTITUDE_QUATERNION":
                self.attitude = message
                self.attitude_samples.append((message.time_boot_ms * 1_000_000, message))

    def wait(self, seconds, target=None, condition=lambda: False, *, yaw=None):
        until = monotonic() + seconds
        while monotonic() < until:
            self.pump(target, yaw)
            if condition():
                return True
            sleep(1 / RATE_HZ)
        return False

    def command(self, command, *params):
        self.link.mav.command_long_send(1, 1, command, 0, *params, *(0,) * (7 - len(params)))

    def armed(self):
        return self.heartbeat is not None and bool(self.heartbeat.base_mode & self.mav.MAV_MODE_FLAG_SAFETY_ARMED)

    def offboard(self):
        return self.heartbeat is not None and (self.heartbeat.custom_mode >> 16) & 0xff == 6

    def can_track(self):
        return self.armed() and self.offboard() and monotonic() - self.position_time < 1

    def hold_simulation_time(self, target, yaw, duration_ms):
        until = self.position_sim_ms + duration_ms
        self.wait(10 + 4 * duration_ms / 1000, target,
                  lambda: not self.can_track() or self.position_sim_ms >= until, yaw=yaw)
        if not self.can_track() or self.position_sim_ms < until:
            raise RuntimeError("lost tracking or simulation progress during the survey hover")

    def survey(self, target):
        for yaw in (0, math.pi, 0):
            self.hold_simulation_time(target, yaw, 6_000)

    def move_planned_segment(self, start, target, run, segment):
        duration_ms = 1000 * math.dist(start, target) / PLANNED_SPEED_M_S
        progress_ms = 0
        previous_ms = self.position_sim_ms
        deadline = monotonic() + 20 + 4 * duration_ms / 1000
        last_pose_at = monotonic()
        pose_was_available = False
        settled_since = None
        command = self.position
        while True:
            if not self.can_track() or monotonic() >= deadline:
                raise RuntimeError("lost tracking or simulation progress during planner leg")
            world = captured_position(run, self.position_sim_ms * 1_000_000)
            if world is not None:
                if pose_was_available:
                    progress_ms += max(0, self.position_sim_ms - previous_ms)
                last_pose_at = monotonic()
                fraction = min(1.0, progress_ms / duration_ms) if duration_ms else 1.0
                desired = tuple(a + (b - a) * fraction for a, b in zip(start, target, strict=True))
                delta = ned_delta(tuple(a - b for a, b in zip(desired, world, strict=True)))
                command = tuple(a + b for a, b in zip(self.position, delta, strict=True))
                if fraction > 0 and "first_ramp_setpoint_ns" not in segment:
                    segment["first_ramp_setpoint_ns"] = self.position_sim_ms * 1_000_000
                    segment["position_at_first_setpoint_m"] = world
                if fraction == 1 and math.dist(world, target) <= PLANNED_TOLERANCE_M:
                    if settled_since is None:
                        settled_since = self.position_sim_ms
                    elif self.position_sim_ms - settled_since >= 500:
                        return command
                else:
                    settled_since = None
            else:
                settled_since = None
                if monotonic() - last_pose_at > 1:
                    raise RuntimeError("lost Gazebo position alignment during planner leg")
            pose_was_available = world is not None
            previous_ms = self.position_sim_ms
            self.pump(command, yaw=0)
            sleep(1 / RATE_HZ)

    def align_planned_position(self, target, run):
        until = monotonic() + 2
        while self.can_track() and monotonic() < until:
            self.pump(target, yaw=0)
            world = captured_position(run, self.position_sim_ms * 1_000_000)
            if world is not None:
                return world
            sleep(1 / RATE_HZ)
        raise RuntimeError("stale departure pose")

    def planned_leg(self, target, run, room, obstacles, output, state, vertical_only=False):
        result = {"ogre2_mapping": True}

        def record(outcome):
            result["outcome"] = outcome
            (output / "planner_leg.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
            print(f"Planner leg outcome: {outcome}", flush=True)

        handoff_ns = self.position_sim_ms * 1_000_000
        result["handoff_ns"] = handoff_ns
        with ProcessPoolExecutor(max_workers=1, mp_context=get_context("spawn")) as worker:
            candidate = worker.submit(select, run, handoff_ns, output, state, vertical_only)
            self.wait(45, target, lambda: candidate.done() or not self.can_track(), yaw=0)
            if not self.can_track() or not candidate.done():
                worker.shutdown(wait=False, cancel_futures=True)
                record("handoff_timeout" if self.can_track() else "handoff_tracking_lost")
                return
            outcome, path, mapped, state, metrics = candidate.result()
        result.update(metrics)
        if outcome != "route_proposed":
            record(outcome)
            return
        result["candidate_path_m"] = path
        result["handoff_confirmed_free_voxels"] = len(mapped)
        path = first_leg(path)

        # Re-anchor the map to PX4 after the planning hover so estimator drift
        # during map processing does not translate the entire flight leg.
        try:
            current_world = self.align_planned_position(target, run)
        except RuntimeError as error:
            record(str(error))
            return
        path = (current_world, *path[1:])
        result["path_m"] = path
        radius = AIRFRAME_RADIUS_M + TRACKING_RESERVE_M
        if not all(swept_cells(a, b, radius) <= mapped for a, b in pairwise(path)):
            record("departure_envelope_unconfirmed")
            return
        if clearance_bound(path, room, obstacles) < TRACKING_RESERVE_M or not landing_column_clear(path, obstacles):
            record("simulator_geometry_guard_held")
            return

        print(f"Executing planner leg in Gazebo ENU: {path}", flush=True)
        result["start_ns"] = self.position_sim_ms * 1_000_000
        result["segments"] = []
        try:
            for index, waypoint in enumerate(path[1:]):
                if index:
                    current_world = self.align_planned_position(target, run)
                    remaining = (current_world, waypoint)
                    if (not swept_cells(*remaining, radius) <= mapped
                            or clearance_bound(remaining, room, obstacles) < TRACKING_RESERVE_M
                            or not landing_column_clear(remaining, obstacles)):
                        record("connector_alignment_guard_held")
                        return
                planned_start = path[index]
                segment = {"start_m": current_world, "target_m": waypoint,
                           "vertical_grid_segment": planned_start[:2] == waypoint[:2]
                           and abs(planned_start[2] - waypoint[2]) >= 0.5}
                result["segments"].append(segment)
                target = self.move_planned_segment(current_world, waypoint, run, segment)
                segment["settled_ns"] = self.position_sim_ms * 1_000_000
            result["end_ns"] = self.position_sim_ms * 1_000_000
            self.survey(target)
            result["scan_end_ns"] = self.position_sim_ms * 1_000_000
        except RuntimeError as error:
            record(f"leg_interrupted: {error}")
            raise
        record("leg_completed")
        return target, state

    def planned_sortie(self, target, run, world, leg_count, vertical_only=False):
        room, obstacles = read_room(world)
        state = MappingState()
        if leg_count == 1:
            self.planned_leg(target, run, room, obstacles, run, state, vertical_only)
            return

        legs = []
        try:
            for index in range(1, leg_count + 1):
                relative = f"legs/{index:02d}"
                output = run / relative
                output.mkdir(parents=True)
                legs.append(relative)
                print(f"Planning leg {index}/{leg_count} from current survey", flush=True)
                try:
                    if vertical_only and index == leg_count:
                        completed = self.planned_leg(target, run, room, obstacles, output, state, vertical_only=True)
                    else:
                        completed = self.planned_leg(target, run, room, obstacles, output, state)
                except (OSError, RuntimeError, ValueError) as error:
                    decision = output / "planner_leg.json"
                    if not decision.exists():
                        result = {"outcome": f"leg_interrupted: {error}"}
                        decision.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
                    raise
                if completed is None:
                    break
                target, state = completed
        finally:
            manifest = {"requested_legs": leg_count, "legs": legs}
            (run / "planner_sortie.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    def route(self, survey_start=False, planned_leg_run=None, world=None, leg_count=1, vertical_only=False):
        m = self.mav
        if not self.wait(15, condition=lambda: self.heartbeat is not None):
            raise RuntimeError("no local PX4 heartbeat on UDP port 14550")
        self.command(m.MAV_CMD_SET_MESSAGE_INTERVAL, m.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50_000)
        if not self.wait(10, condition=lambda: self.position is not None):
            raise RuntimeError("PX4 did not publish a local position")
        if self.armed():
            raise RuntimeError("expected a disarmed simulation vehicle")
        self.wait(3)
        origin = self.position
        route = ((0, 0, 1.25), *ROUTE[1:]) if survey_start else ROUTE
        self.link.mav.param_set_send(1, 1, b"MIS_TAKEOFF_ALT", route[0][2], m.MAV_PARAM_TYPE_REAL32)
        self.wait(0.5)
        try:
            # Startup can take longer when Gazebo is rendering extra sensor rows.
            # Reissue the regular takeoff and arm requests while preflight settles.
            for _ in range(4):
                self.command(m.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, math.nan, math.nan, math.nan, math.nan)
                self.wait(0.5)
                self.command(m.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                if self.wait(6, condition=self.armed):
                    break
            else:
                raise RuntimeError("PX4 did not arm")
            if not self.wait(35, condition=lambda: self.position[2] <= origin[2] - 0.75):
                raise RuntimeError(f"PX4 did not climb after takeoff; last position {self.position}")
            previous = self.position
            self.wait(2, previous)
            self.command(m.MAV_CMD_DO_SET_MODE, m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6)
            if not self.wait(6, previous, self.offboard):
                raise RuntimeError("PX4 did not enter Offboard mode after takeoff")
            for index, (north, east, up) in enumerate(route):
                target = (origin[0] + north, origin[1] + east, origin[2] - up)
                steps = math.ceil(math.dist(previous, target) * RATE_HZ / SPEED_M_S)
                for step in range(1, steps + 1):
                    if not self.armed() or not self.offboard() or monotonic() - self.position_time > 1:
                        raise RuntimeError("lost armed Offboard state or position telemetry")
                    self.pump(tuple(a + (b - a) * step / steps for a, b in zip(previous, target)))
                    sleep(1 / RATE_HZ)
                reached = self.wait(8, target, lambda: self.position is not None and self.offboard()
                                    and self.armed() and monotonic() - self.position_time < 1
                                    and math.dist(self.position, target) < POSITION_TOLERANCE_M)
                if not reached:
                    raise RuntimeError(f"did not reach waypoint {(north, east, up)}; "
                                       f"last NED position {self.position}, target {target}")
                print(f"Reached (north, east, up) = {(north, east, up)} m", flush=True)
                if survey_start and index == 0:
                    if planned_leg_run is not None:
                        self.survey(target)
                    else:
                        for yaw in (0, math.pi, 0):
                            if self.wait(5, target, lambda: not self.armed() or not self.offboard(), yaw=yaw):
                                raise RuntimeError("lost armed Offboard state during the startup survey")
                    print("Completed scripted startup hover survey.", flush=True)
                    self.wait(1, target, yaw=0)
                    if monotonic() - self.position_time >= 1 or not self.armed() or not self.offboard():
                        raise RuntimeError("lost Offboard state or position telemetry before the handoff")
                    print(f"Startup handoff simulation time: {self.position_sim_ms} ms", flush=True)
                    if planned_leg_run is not None:
                        self.planned_sortie(target, planned_leg_run, world, leg_count, vertical_only)
                        return
                self.wait(1, target)
                previous = target
        finally:
            # Request a controlled landing even if waypoint tracking fails.
            if self.armed():
                self.command(m.MAV_CMD_NAV_LAND, 0, 0, 0, math.nan, math.nan, math.nan, math.nan)
                if not self.wait(20, condition=lambda: not self.armed()):
                    raise RuntimeError("PX4 did not report disarmed after the landing request")
                print("PX4 landed and disarmed.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--survey-start", action="store_true", help="turn in place at the first hover waypoint")
    parser.add_argument("--planned-leg-run", type=Path, help="use the Gazebo captures in this directory to select one leg")
    parser.add_argument("--world", type=Path, help="Gazebo geometry for the planner-leg safety check")
    parser.add_argument("--leg-count", type=int, choices=(1, 2), default=1)
    parser.add_argument("--vertical-only", action="store_true", help="test only clear vertical frontier viewpoints")
    args = parser.parse_args()
    if args.planned_leg_run is not None and (not args.survey_start or args.world is None):
        parser.error("--planned-leg-run requires --survey-start and --world")
    if args.leg_count != 1 and args.planned_leg_run is None:
        parser.error("--leg-count 2 requires --planned-leg-run")
    if args.vertical_only and args.planned_leg_run is None:
        parser.error("--vertical-only requires --planned-leg-run")
    from pymavlink import mavutil

    try:
        Flight(mavutil).route(args.survey_start, args.planned_leg_run, args.world, args.leg_count, args.vertical_only)
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"SITL route failed: {error}\n")


if __name__ == "__main__":
    main()
