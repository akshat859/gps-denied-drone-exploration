# Map-guarded supervised movement — 1 December 2026

## Purpose and scope

This experiment extends the [supervised hover/landing test](supervised-lifecycle-2026-12-01.md)
to one bounded moving segment. It uses the same isolated PX4 candidate, LiDAR
estimated-pose feed, reset monitoring and latched stop transport. All activity is
inside an owned local PX4/Gazebo simulator. No hardware connection or coverage
mission is involved.

The original clean movement passes its independent audit, but its matching
moving fault trial fails the declared stopping deadline. A simulator-only gain
candidate also fails that deadline. Both failures remain preserved. A lower-speed
candidate improves stopping distance but also fails the same deadline. All
three clean/fault pairs are retained; the moving interruption response remains
unqualified and no candidate is promoted into the coverage runner.

Best passing coverage remains **1,785/1,788 (99.83%)**. The latest coverage flight
remains rejected at 1,763/1,788 (98.60%). The objective is still maximizing honest
current confirmations, with repeatable 99%+ as a floor. The denominator remains
1,788 modeled-free half-metre cells (223.5 m³). Partial probe maps below are map
diagnostics, not replacement coverage results.

## Observation preview before a new flight

A separate offline preview uses the preserved qualified clean hover recording.
It constructs map poses from logged **PX4 local position and attitude**, not
Gazebo truth, at LiDAR scan times. Its nearest-sample pairing is approximate:
maximum position skew 4 ms, attitude skew zero; it is not labeled an exact replay
of the original MAVLink pose pairs.

The preview map contains 66 accepted scans and 861 confirmed free cells. The
proposed 0.5 m northward segment has both the 0.65 m swept envelope and its entire
descent footprint confirmed. Independent scene evaluation finds no current or
ever-false-free cell; the negative beam cell `(3,10,4)` never becomes free. Scene
geometry enters only this separate offline evaluator. The preview does not
authorize the fresh flight: that flight must build and check its own map.

Preview files are under
`output/gazebo/supervised-motion-envelope-preview-2026-12-01/`.

## Live map gate and declared movement

`gazebo/capture_supervised_motion.py` selects a probe subclass through the local
lifecycle harness. Ordinary lifecycle behavior remains the default. The new
subclass uses the existing registration/classification implementation, with its
three-scan base requirement, conflict/reconfirmation thresholds, surface-history
rules, self-return filtering and depth-edge guard unchanged.

After the established climb and steady hover, the aircraft holds while an
existing registered-handoff worker builds a map from the **same flight's** scans
and estimated poses through a fixed handoff timestamp. It does not request an
exploration route. The probe target is a **scripted relative 0.5 m north step**,
and the measured map decides whether it can be executed. This should not be
described as a planner-selected exploration goal.

Before departure the controller settles using the existing registered-position
and LiDAR-agreement check, then evaluates the measured current position-to-target
segment with `leg_envelope_confirmed`. Both the 0.65 m flight envelope and every
descent column must be confirmed free. Missing cells cause an abort and landing;
no reference occupancy or hand-coded free cells enter the live gate. The known
launch origin and nominal-floor/grid assumptions remain existing limitations.

| Declared item | Value |
| --- | --- |
| Relative movement | 0.5 m north; no commanded vertical change |
| Original ramp | Existing smoothstep position profile over 6 simulation seconds |
| Original nominal peak setpoint speed | 0.125 m/s |
| Slower candidate | Same 0.5 m segment over 12 simulation seconds; peak 0.0625 m/s |
| Initial / post-movement steady hold | 4 / 4 simulation seconds |
| Route allowance | One existing section; segment below the unchanged 3 m limit |
| Mapped envelope | Existing 0.50 m airframe sphere + 0.15 m reserve |
| Actual extra-clearance minimum | Existing 0.150 m |
| Path, time-aligned tracking and pose-error limits | 0.150 m |
| Diagnostic fault injection | At 50% of commanded ramp progress, if no earlier fault |
| Diagnostic-feed suppression | 450 wall ms; actual sensors/pose feeding continue |
| Silence / diagnostic age / dispatch / ACK limits | Existing 250 / 100 / 50 / 500 wall ms |
| Translation required at native landing command | At least 0.03 m/s horizontal speed |
| Stopped criterion | At most 0.03 m/s horizontal speed continuously for 0.5 simulation seconds |
| Stop confirmation deadline | Within 1.5 simulation seconds of native landing command |
| Maximum horizontal displacement after that command | 0.150 m |
| Maximum truth-pose sampling gap | 0.1 simulation seconds |

Stopping is scored against the native landing-command timestamp and recorded
Gazebo positions, on the same simulation clock. It is separate from wall-clock
fault detection, command API timing and the eventual disarmed heartbeat. An
instantaneous pause does not qualify as stopping, and an earlier unrelated fault
cannot be relabeled as the planned interruption.

The moving fault case requires a separately scored passing **clean movement**
with identical source, binary, world, model and protocol hashes. A stationary
hover qualification is insufficient. Component hover/landing analysis cannot
write the probe's prerequisite qualification; only the combined movement audit
does that. The full coverage mission budget remains 24 sections; this small
probe is a separate declared test, not a shortened benchmark mission.

## Clean result

`supervised-motion-clean-2026-12-01` completed the segment and landed/disarmed,
with the supervisor remaining OPEN. Its fresh map has **46 accepted scans and
801 confirmed free cells**. Both required envelopes are confirmed; independent
evaluation finds zero current/ever false-free cells and keeps the negative beam
cell non-free. The latest accepted map scan precedes the fixed handoff, and the
handoff precedes departure.

| Independent clean measurement | Result |
| --- | ---: |
| Actual horizontal displacement after settling | **0.500973 m** |
| Minimum actual extra clearance during movement | **0.736190 m** |
| Minimum across initial hover, map wait and movement before landing | **0.687082 m** |
| Maximum distance from the intended segment | **0.003786 m** |
| Maximum time-aligned setpoint error | **0.135973 m** |
| Endpoint error after the post-motion hold | 0.000858 m |
| Maximum PX4 / LiDAR 3D pose error during movement | 0.007492 / 0.006849 m |
| Scored local-position samples / LiDAR fixes | 750 / 90 |

The 0.136 m time-aligned tracking error is close to the 0.150 m limit even though
geometric path deviation is small. Along-path lag and deviation from the safe
corridor are different measurements. This is not evidence that a higher speed
is qualified, or that a faster planning decision alone would remove control lag.

The clean audit retains GPS-disabled/unfused operation, valid local position,
external-position fusion, independent reset freshness, complete raw/integrated
IMU delivery and the landing/mode/disarm checks. There is no coverage gain claim.

## Moving fault trial

`supervised-motion-silence-2026-12-01` lands and disarms, but **fails** the
unchanged 1.5 simulation-second stop-confirmation deadline. The median horizontal
speed in the 0.3 seconds preceding the native landing command is 0.117591 m/s.
It takes **2.708 simulation seconds** to establish speed at most 0.03 m/s for
0.5 continuous seconds. Maximum displacement from the command point over the
remaining recording is 0.085647 m, within the separate 0.150 m bound. Every other
combined qualification check passes, including motion clearance of 0.735669 m
and zero current/ever false-free cells. Prompt dispatch and eventual landing do
not erase the failed physical stop requirement.

The preserved native trajectory trace shows landing setpoints reset near the
current position, followed by overshoot and return. It does not support a claim
that landing simply retained the old mission target. A second matched pair tests
only `MPC_XY_VEL_P_ACC` from 1.8 to 3.6 in a private simulator environment. The
installed PX4 binary and production configuration are unchanged; this is not a
hardware tuning recommendation. The clean gain candidate passes, reducing peak
time-aligned tracking error from 0.135973 to 0.122900 m. Its fault case reduces
post-command displacement to 0.068908 m, yet takes **2.752 simulation seconds**
to confirm stopping and **fails the same single check**. Increasing this gain
alone therefore does not establish the required stopping response.

The third configuration keeps the same response gain and halves peak setpoint
speed to **0.0625 m/s**, using a **12-second** ramp for the same 0.5 m segment.
No classification, IMU freshness, map, clearance, tracking, minimum-moving-speed,
stopping, dispatch, ACK or descent criterion changes. Its clean capture passes:
44 scans produce 799 confirmed free cells with zero ever-false-free cells;
actual displacement is 0.500663 m, motion extra clearance 0.735550 m, minimum
initial-hover/map/motion extra clearance 0.677296 m, and maximum time-aligned
tracking error 0.067087 m.

The matching slower interruption capture has 44 accepted scans and 788 confirmed
free cells, with zero current/ever false-free cells and both required envelopes
confirmed. Median pre-command horizontal speed is **0.061557 m/s**, so this is
an actually moving interruption rather than a near-stationary test. Sustained
stop confirmation takes **2.020 simulation seconds**, still above 1.5 seconds.
Maximum post-command displacement is **0.036520 m**. Motion extra clearance is
0.735172 m; minimum initial-hover/map/motion clearance is 0.679139 m, and maximum
time-aligned tracking error is 0.068766 m. Every combined check except
`horizontal_stop_confirmed` passes. The supervisor stays latched through cleanup,
sends one landing command, and sends no mission setpoint after inhibition.
Detection-to-landing-API completion takes 0.424 wall ms; the accepted ACK follows
10.197 wall ms later. Those fast command timings do not qualify physical stopping.

| Moving interruption configuration | Stop confirmed, sim s (limit 1.5) | Maximum post-command displacement, m (limit 0.150) | Overall result |
| --- | ---: | ---: | --- |
| Original gain; 6 s ramp / 0.125 m/s peak | 2.708 | 0.085647 | Failed stopping deadline |
| Response gain; 6 s ramp / 0.125 m/s peak | 2.752 | 0.068908 | Failed stopping deadline |
| Same response gain; 12 s ramp / 0.0625 m/s peak | 2.020 | 0.036520 | Failed stopping deadline |

The slower native trace again shows a reset near the current position, continuing
forward motion and then a return. At +0.5 s actual north displacement is 0.219036 m
from launch versus 0.186598 m at the command; at +1.5 s it is 0.198245 m. Native
position/velocity setpoints and measured states are retained in
`output/gazebo/supervised-motion-slow-stop-trace-2026-12-01/`. These observations
guide the next handoff/control investigation; they do not isolate a single
causal controller term or justify further blind gain changes.

The fault remains **diagnostic transport loss with healthy navigation**. It does
not exercise a bad estimator, loss of LiDAR position, actual IMU failure or a
dead flight controller. A qualified response is still an aborted mission; later
healthy records cannot reopen the session.

## Tests, artifacts and next step

All **59 focused tests passed** before the slow capture. The tests cover the complete
mapped envelope, independently missing descent/flight cells, nonfinite/overbudget
proposals, midpoint injection without masking prior faults, sustained stopping,
brief pauses, continued translation, the declared simulator parameter whitelist
and the analytic peak speed of each ramp. Historical regression tests remain in
the same focused batch.

Capture folders preserve original native output, raw LiDAR/truth/IMU/clock data,
ULog, exact source snapshots and hashes, protocol, map request/snapshot,
movement proposal and event trace. Analyses retain lifecycle component results
separately from combined motion qualification. Original production code,
recordings, scores and the handoff prompt are preserved.

Next inspect the recorded offboard-to-AUTO_LAND state transfer, trajectory
smoothing and controller state around the overshoot/return. Use the saved native
setpoint, velocity and actual-position traces to formulate a bounded simulator
change and offline checks before another matched clean/fault pair. Keep the
1.5-second stop deadline and all other criteria fixed. A coverage flight remains
deferred until the translating fault response passes. Only then prepare an
opt-in supervised coverage runner and replay its integration; freeze the full
configuration for a declared repeatability batch after full mission checks pass.
Higher speed, neural decision acceleration and recognition/cooperative tracking
remain later phases.

The slower profile doubles this segment's commanded travel time. Its effect on
the full mission time, battery budget and attainable coverage has not been
measured. No speed is qualified by the combined moving-fault protocol. A future
passing local pair would qualify only its scripted low-speed probe,
not the original coverage runner, longer or vertical legs, unseen layouts,
invalid-navigation recovery, hardware operation or statistical reliability.
There is no automatic stop at 99%: maximize current confirmed coverage within
the unchanged safety and resource limits, and report the final map honestly.

The final preservation check is saved under
`output/gazebo/supervised-motion-slow-silence-analysis-2026-12-01/evidence-v2/`.
Its artifact manifest indexes the six retained recording folders and original
qualifications, both trajectory traces and the other experiment artifacts.
The source ZIP contains captured source versions, protocols, documentation and
the controller/estimator/IMU/sensor parameter comparison; it does not contain
the large recording bytes. Preserve the entire project including `output/`.
The first integrity archive is also preserved. Integrity validation
is distinct from flight qualification: preserving a failed experiment correctly
does not make it a passing experiment.
