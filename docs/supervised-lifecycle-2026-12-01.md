# Supervised simulator startup, hover and landing — 1 December 2026

## Goal and scope

This continuation exercises the **full inherited Hover lifecycle** through the
opt-in supervisor: LiDAR-based external-position feeding, offboard startup,
arming, the existing bounded climb, steady hover, landing and disarm. It follows
the [unarmed command-path qualification](offboard-supervision-2026-12-01.md).
All work uses an owned local PX4/Gazebo simulator, with no hardware connection.

The current clean configuration passes the steady-hover, estimation, reset
telemetry, native IMU delivery and normal-landing checks. The matching diagnostic
feed-loss trial also demonstrates a recorded **fault-triggered landing and
disarm in simulation**, with healthy underlying navigation inputs. Its initial
overly narrow reason check and separate refined audit are both retained below.
There is no coverage flight or new coverage score.

The project still aims to maximize honest current confirmed coverage, with a
repeatable 99%+ floor. Best passing coverage remains **1,785/1,788 (99.83%)**,
against **223.5 m³**. The latest coverage flight remains rejected at
1,763/1,788 (98.60%). Historical production files, evidence thresholds, the 0.50 m
airframe sphere, 0.15 m tracking reserve, 0.65 m mapped envelope, descent checks,
3 m section limit and 24-section coverage mission budget are unchanged.

These are controlled **stationary-hover** tests at the existing known launch
location. They do not establish moving-segment clearance, stopping distance from
translation, general unfamiliar-room robustness or a repeatable coverage mission.
The climb and floor-contact approach are separate from the scored steady-hover
clearance window. A physical landing in simulation is distinct from hardware
flight readiness.

## Declared protocol and implementation

`gazebo/capture_supervised_lifecycle.py` launches its own headless world, isolated
PX4 binary and six topic/process captures under a unique partition. It refuses a
running PX4, occupied UDP 14550 or an existing output folder. The only MAVLink
endpoint is the owned local SITL endpoint. It copies startup files privately,
retains the frozen candidate binary and does not enable the native relay-delay
injection. GPS aiding stays disabled.

`gazebo/supervised_lifecycle.py` inherits the existing Hover behavior through the
already tested transport. It records command API calls, command ACKs, setpoints,
heartbeats, reset telemetry and lifecycle phases. An independent receive thread
supplies the supervisor with simulation time, so qualification and fault dispatch
continue while the controller runs. Full LiDAR scans are staged on the Linux
filesystem for pose feeding; truth poses are recorded only for offline scoring.

The requested height is the existing **1.25 m** above the estimated ground
position. The ordinary climb ramp and settling criteria are retained. A clean
case holds eight simulation seconds after settling; the fault case first holds
four. The fault case then suppresses only the supervisor's diagnostic feed for
450 wall ms. PX4's actual IMU and LiDAR pose input keep running.

Before any fault case can start, its wrapper requires a separately scored,
passing clean lifecycle with identical capture source hashes, binary, world,
sensor-file hashes and protocol. Historical results with missing required
telemetry cannot serve as that prerequisite.

| Acceptance item | Limit or requirement |
| --- | --- |
| Native diagnostic warm-up | 20 simulation seconds |
| Native diagnostic delivery age / silence | Existing 100 / 250 wall ms |
| Independent reset-counter stream | Received, fresh and equal to native reset count before arming |
| Independent reset stream silence | At most 250 wall ms; later silence latches |
| Reset after activation | None allowed; existing latch retained |
| Fault detection → landing command API completion | Less than 50 wall ms |
| Landing API completion → accepted ACK | Less than 500 wall ms |
| Native landing command → AUTO_LAND | At most 1 simulation second |
| Landing API completion → disarmed heartbeat | Less than 35 wall seconds |
| Steady-hover actual extra clearance | At least 0.150 m |
| Steady-hover target deviation and pose error | At most 0.150 m |
| GPS fusion / HIL | Disabled / disabled |
| Commands after inhibition | No new mission setpoints; one supervisor landing request |

The independent stream is requested only after PX4's heartbeat establishes the
UDP peer; missing streams are retried. At the actual arming command, the wrapper
again requires fresh, agreeing native and MAVLink reset counters. A reset is not
ignored because it occurs around arming. The original latched monitor remains
unchanged; the lifecycle wrapper adds the independent-stream arming/silence gate.

## Initial partial result retained

`supervised-lifecycle-clean-2026-12-01` completed the physical simulation sequence
and passed its original motion/landing score: minimum steady-hover extra
clearance 0.688554 m, maximum target deviation 0.056066 m, AUTO_LAND after 0.020
simulation seconds and disarm after 12.609 wall seconds.

The native reset counter was 9, but **no independent MAVLink ODOMETRY reset
stream was recorded**. The initial interval requests preceded the first known
UDP peer and had no recorded ACKs. Default telemetry was sufficient for the
flight to complete; the missing independent stream prevents treating that trial
as complete lifecycle qualification. Its original passing motion score remains
unchanged, and a separate `reset-stream-audit.json` marks it ineligible as the
fault-case reference. It is not silently upgraded by the subsequent correction.

The corrected wrapper and strengthened preflight checks have **44 passing focused
tests**, including arming refusal without a current matching reset baseline,
independent-stream silence latching, known-peer subscription, reset-change
latching, audit-writer failure and the existing command-path regressions.

## Fully qualified clean lifecycle

`supervised-lifecycle-clean-2026-12-01-v2` passes all saved checks with fixed
sources. Reset counters progress from 6 to 7 to 9 during warm-up; both native and
MAVLink counts are **9 at arming and at study end**. No reset is excused after
activation. The maximum independent reset-stream receipt gap is **146.884 wall
ms**, below the unchanged 250 ms gate.

| Recorded clean result | Value |
| --- | ---: |
| Steady hover | 8.000 simulation seconds |
| Minimum actual extra clearance beyond the 0.50 m sphere | **0.686620 m** |
| Maximum actual distance from the commanded hover target | **0.059524 m** |
| Maximum PX4 / LiDAR 3D pose error | 0.009046 / 0.002365 m |
| Scored local-position samples / LiDAR fixes | 1,000 / 120 |
| Maximum LiDAR odometry receipt gap | 0.076 simulation seconds |
| Landing API → accepted ACK | 10.920 wall ms |
| Native landing command → AUTO_LAND | 0.016 simulation seconds |
| Landing API → disarmed heartbeat | 12.717 wall seconds |
| Final supervisor state | OPEN, no faults |
| Final physical state | Recorded landed and disarmed |

The actual hover altitude ranges from 1.186620 to 1.236571 m. The local command's
1.25 m offset is relative to the estimated ground/anchor frame; it should not be
relabeled as an exact world-coordinate altitude. Target deviation is scored
against the corresponding independently reconstructed world target.

The raw-data study covers 22.008–51.628 simulation seconds, spanning activation,
startup/arming, climb, hover and landing. All **7,406** source measurements match
uniquely in each raw sensor stream, with zero timestamp offsets. All 7,406
integrator packets also reach the estimator input. Integration periods remain
4 ms, with no oversized intervals, omissions or ULog dropouts. External position
is fused throughout the scored hover, with valid local position and no GPS fusion.

Active native-emission-to-supervisor latency is median/p95/maximum
**0.150 / 7.219 / 26.017 wall ms**. The audit writer drains all 28,625 records;
its maximum individual write is 124.456 ms. Logging I/O remains separate from the
fault-processing thread.

## Fault-triggered landing trial

The matching diagnostic-silence case is in
`output/gazebo/supervised-lifecycle-silence-2026-12-01/`. Both deliberately
interrupted diagnostic streams time out; the **voter-status message silence**
watchdog fires first after **250.025 wall ms** since its last qualified receipt.
This is missing diagnostic status, not PX4 declaring an actual bad inertial sensor.

| Fault response result | Recorded value |
| --- | ---: |
| Pre-fault steady hover | 4.000 simulation seconds |
| Pre-fault minimum actual extra clearance | **0.685207 m** |
| Maximum pre-fault distance from hover target | **0.058985 m** |
| Maximum PX4 / LiDAR 3D pose error | 0.008635 / 0.002910 m |
| Fault detection → completed transport landing call | **0.206 wall ms** |
| Completed transport call → accepted PX4 ACK | **36.300 wall ms** |
| Native landing command → AUTO_LAND | **0.024 simulation seconds** |
| Landing call → disarmed heartbeat | **12.401 wall seconds** |
| Maximum reset-stream receipt gap | 162.635 wall ms |
| Native / MAVLink reset counters at end | 9 / 9 |
| Final state | Landed and disarmed; supervisor remains LATCHED |

ULog records offboard immediately before the external landing command and
AUTO_LAND afterwards. Only one landing command is sent, and no new mission
setpoint is transmitted after inhibition. The inherited controller exits with
SupervisionAbort after executing its landing cleanup. Subsequent healthy
diagnostics do not reopen the gate. This remains an **aborted mission with a
qualified response**, not an uninterrupted successful inspection flight.

All **6,626** source measurements in the active study window join uniquely to
both raw sensors and reach the integrator and estimator input. All integration
periods are 4 ms, with zero omissions, timestamp offsets, oversized periods or
ULog dropouts. GPS stays disabled/unfused, external position remains fused in
the scored hover, and independent reset telemetry remains fresh.

During the subsequent descent and recording tail, maximum horizontal distance
from the nominal hover target is 0.026749 m, and minimum side/ceiling/obstacle
extra clearance is 0.853774 m. The floor-contact approach is not forced to meet
an impossible positive floor-clearance requirement. These separately reported
landing-path observations do not replace the fixed 0.150 m steady-hover gate or
qualify a translating route. Truth positions and native landed/disarmed states
are both preserved.

### Response-validator correction and unchanged records

The first fault analysis and the capture's legacy `controller_error_expected`
flag incorrectly require **input_silence** to be the first reason. The saved
monitor already has both input and voter silence watchdogs, and this experiment
deliberately suppresses both P and V records. Their last receipts differ, so
either timer can expire first. The initial analysis fails only
`declared_silence_is_first_fault`; all its timing, reset, IMU, pose, clearance,
landing-mode, disarm and command-inhibition checks pass.

That original failed analysis and the capture's original `qualification.json`
and metadata are **unchanged**. A separate refined analysis at
`output/gazebo/supervised-lifecycle-silence-analysis-2026-12-01-v2/qualification.json`
accepts either existing silence reason only **inside the actual suppression
window**. It additionally requires suppressed records from both streams and both
silence faults to be present. It rejects earlier, later and unrelated faults.
The refined response audit passes. The native monitor and every 100/250/50/500 ms
timing limit, 0.150 m tracking/clearance limit and reset rule are unchanged.

Three additional validator tests exercise both permitted reasons, reject
unrelated faults and reject faults outside the injection. Together with the
44 control/monitor regressions, **47 distinct focused tests have passed**; the
nine lifecycle guards were also rechecked after a test-assertion placement fix.
The twelve-case validator/lifecycle test log includes the three new checks and
those nine existing checks, not twelve additional unique tests.

After capture, the CLI's expected-reason metadata was corrected and its protocol
now explicitly names both existing watchdog reasons for future trials. This
changes one experimental capture-source file, with **no flight-control change**.
The exact sources used in all three flights remain in their capture snapshots.
Future source/protocol matching prevents silently reusing an older qualification
for a changed configuration.

This experiment tests loss of the **companion's diagnostic feed with healthy
navigation inputs**. It does not establish recovery from an invalid estimator,
lost LiDAR position, actual inertial-sensor failure or a dead flight controller.
Those fault classes require their own declared tests. Healthy data returning
cannot clear the latched session or authorize additional routes.

## Artifacts and next step

Captures keep `hover_events.json`, `capture-events.json`, the source snapshot and
hashes, declared protocol, complete LiDAR/truth/IMU/clock captures, ULog, original
native diagnostics, audit records, command ACKs and transport report. Analyses
save raw value matches, integrator/input CSVs, exact analysis source and a
qualification report. Existing captures and scores are preserved separately.
The final integrity/source archive is under
`output/gazebo/supervised-lifecycle-silence-analysis-2026-12-01-v2/evidence/`.
The historical 32 production files, installed PX4 binary, old recordings, source
archives, scores and handoff prompt retain their prior bytes/status. No simulator
process is intentionally left running after this experiment.

Next validate a focused moving segment and its swept actual clearance under the
same supervisor. Preserve
mapped-envelope/descent and path/pose checks before reconnecting the candidate
to coverage missions. Only then freeze a repeatability batch and resume further
honest coverage gains. Neural acceleration and recognition/cooperative tracking
remain later phases.
