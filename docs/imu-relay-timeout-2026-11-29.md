# IMU relay timeout diagnosis — 29 November 2026

The relay omission mechanism is now directly observed: **PX4's native voter
rejects an integrated packet whose publication time is more than 40 ms old**.
It selects no valid sensor and does not publish that packet to the estimator.
This is a validity decision, not an observed bookkeeping-copy loss.

The new instrumented recording reproduces one such rejection after the existing
external process-pause test, **before** an additional relay-delay experiment.
The additional delay then reproduces five more rejections. Native voter,
failover and freshness rules were preserved. Do not bypass them to make an
all-samples-delivered counter pass.

An offline latched integrity-monitor prototype now identifies both the recorded
input gap and invalid voter selection, and keeps its fault state after healthy
inputs resume. It is **not connected to the flight controller**. The candidate
is not promoted, actual-clearance validation remains outstanding, and no airborne
or coverage trial occurred. Best passing coverage remains **1,785/1,788 (99.83%)**.
The goal remains to maximize honest current confirmed coverage with repeatable
99%+ as a floor, using the unchanged fixed denominator and safety requirements.

## Native timeout controls

The installed PX4 version remains v1.17.0, commit
`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`. The native `DataValidator` default
timeout is 40,000 µs. `VotedSensorsUpdate` keeps that default in this non-HIL
simulation; its separate HIL timeout is not used here.

`gazebo/native_voter_timeout_probe.cpp` links the installed native validator
library. It initializes a selected sensor, supplies a packet, checks selection
at the declared age, then supplies fresh input. All five cases passed:

| Packet publication age | Selected sensor | Timeout flag | Fresh input recovers selection |
| --- | ---: | --- | --- |
| 0 µs | 0 | No | Yes |
| 39,999 µs | 0 | No | Yes |
| 40,000 µs | 0 | No | Yes |
| 40,001 µs | −1 | Yes | Yes |
| 96,000 µs | −1 | Yes | Yes |

This probe has no simulator, vehicle or MAVLink connection. Recovery of native
selection does not demonstrate safe mission continuation or airborne recovery.

## Instrumentation and builds

The [previous normally built candidate](imu-repeated-pauses-2026-11-29.md)
retains 64-entry raw/integrated queues and ordered processing. This continuation
adds observational trace points at:

* `I`: relay consumption of a `vehicle_imu` input, including publication/sample
  time, polling-entry time and subscription generations before/after consumption.
* `V`: selected acceleration/gyro indices and native validity flags after voting.
* `C`: subscription generation before/after callback-bookkeeping `copy()`.
* `S`: `sensor_combined` publication time, source time and integration durations.

These traces cover 60–66 simulation seconds, including the earlier failure's
timeout boundary. They use getters and output statements; the observational
variant does not change voting or subscription calls. Main IMU/EKF traces still
cover the wider interval, allowing the 35–75 s common window to be audited.

Two separate normal CMake/Ninja builds completed all 1,141 steps. The first is
observational. The second adds an **opt-in diagnostic delay** before relay
polling: once after 62.5 s, only while unarmed and with pending input, it waits
120 wall milliseconds. The delay is enabled only by
`INSPECTION_RELAY_DELAY=1`; it is outside the production runner. It deliberately
holds relay work long enough for queued packets to age beyond the unchanged
native limit. It does not alter the limit, regenerate observations, change
timestamps or mark stale data valid.

The first executable compiled successfully, but its artifact export attempted
to copy a startup directory not present in the fresh build. That failure and
temporary-tree loss are disclosed in build metadata. The saved executable was
retained, all eight edited source files were reconstructed to their recorded
hashes, and unchanged installed startup files at the same commit were frozen
for the run. The second build exports its sources, all four generated 64-entry
queue headers, executable and frozen startup tree successfully. The exporter now
preserves the build artifacts independently of temporary-tree lifetime.

Executable SHA-256 values:

* Observational:
  `060ffcfffe46d5057dd4669eada5c11964ab5f7b2c3173ed25839cf55e70f83d`.
* Delay-capable diagnostic:
  `7b1a103a43420d8820283c5994d0b1f92af13405f58118da87874dfeeddffea4`.

Installed PX4, production mapping/planning/controller code, classifier thresholds,
native estimator time clamp and prior recordings remain unchanged.

## Two unarmed simulator recordings

Both recordings retain the previous room/model, half-speed execution, diagnostic
logger topics and five external pauses at elapsed 40/45/50/55/60 s for
40/80/120/160/200 wall milliseconds. Each has an 80-second study, twenty-second
warm-up and explicit one-second unarmed capture tail. The common source-time
trace is 35–75 s inclusive: 10,001 source messages.

All recorded vehicle states are unarmed, landed-state checks pass, and all owned
processes exit with code zero. Both full scoring windows pass the unchanged
log-completeness checks. Independent source records have exact 4 ms intervals
and no sequence gaps. Logged raw vectors uniquely match source measurements
after the installed coordinate conversion, with no timestamp distortion.

These recordings exercise IMU delivery; they do not run a live LiDAR mapping
mission, establish continuous external-pose fusion, or score airborne dynamics.

| Common trace measurement | Observational run | Delay-enabled run |
| --- | ---: | ---: |
| Source/raw subscriber/integrator records | 10,001 each | 10,001 each |
| Actual estimator input records | 10,001 | 9,995 |
| Oversized integrated packets | 0 | 0 |
| Missing integrator publications at estimator | 0 | 6 |
| Consuming bookkeeping copies observed | 0 | 0 |
| Original all-samples gate | Passed | **Failed** |

The clean observational run is retained rather than discarded because it does
not reproduce the fault. Instrumentation and thread scheduling affect timing;
one clean run does not invalidate the prior failure or prove repeatability.

## Directly traced external-pause rejection

The delay-enabled recording first rejects a packet **before** the added delay
starts. The relevant input has source timestamp **61.920 s**:

1. The relay consumes its integrated input at polling-entry time **62.012 s**.
   Its `vehicle_imu` publication timestamp is **61.968 s**, so publication age is
   **44 ms**. The packet contains a valid 4 ms acceleration and gyro integral.
2. The voter returns acceleration/gyro selected indices **−1/−1** and native
   timeout flags **4/4**.
3. That transaction publishes no `sensor_combined` packet. The EKF trace also
   lacks the sample. No bookkeeping copy consumed it.

This directly reproduces the missing-packet mechanism in the existing external
pause scenario. It is consistent with the preserved earlier failure, but does
not retroactively add relay traces to that older recording. The native guard is
working as designed; simply treating stale history as valid would be a different
and unjustified change.

## Controlled relay-delay reproduction

The added delay starts at **62.500 s** and ends at **62.560 s** in simulation
time, while the relay subscription generation remains unchanged at 15,317.
Other simulator/IMU work continues. Thus queued inputs age while that relay
subscriber deliberately waits.

Five subsequent relay inputs have publication ages **60, 56, 52, 48 and 44 ms**.
For every one, the trace records invalid selected indices, timeout flags,
no relay publication and an absent EKF input. Their source timestamps are
62.500, 62.504, 62.508, 62.512 and 62.516 s. None is consumed by callback
bookkeeping. All six missing publications in the complete recording are
therefore explained by observed native timeout rejection.

The native code also emits a sensor-failure event and reduces the affected
sensor's priority. Its warning is not treated as a benign log artifact. The
run still fails the original all-samples-delivery gate. A successful fault
reproduction is a diagnostic result, **not a passed flight or promoted fix**.

Raw/integrated ULog topics have eight individual omissions in this deliberately
loaded recording even though the independent raw-subscriber traces retain all
source measurements. This again shows why missing ULog rows cannot alone measure
estimator delivery. The diagnosis above uses actual subscriber and relay traces.

## Offline latched integrity monitor

`gazebo/imu_integrity_monitor.py` is a prototype for fault detection, not flight
control. It checks positive integral fields, the unchanged 20 ms input bound,
sample-time order, and timestamp spacing against the gyro integral, allowing
one microsecond for integer rounding. Acceleration can have a separate sampling
period and is not incorrectly forced to equal the gyro period.

An invalid native sensor selection or continuity fault latches the prototype
closed for the rest of the recording. Later healthy samples do not clear it.
It does not fill missing data, reset the estimator or send a landing command.
It also lacks a live wall-clock silence watchdog and does not certify the
native downsampler, full fusion, pose validity or actual clearance.

Five relay-analysis tests and six monitor tests passed. Three actual-record
replays in `imu-relay-gate-replay-2026-11-29/gate-replay.json` show:

| Recording | Offline result |
| --- | --- |
| Clean observational trace | No monitored fault; remains open |
| New timeout reproduction | Latches closed on invalid selection at 62.000 s, before the subsequently missing input |
| Preserved earlier single omission, without voter traces | Latches closed when the next estimator input exposes an 8 ms interval with only a 4 ms gyro integral |

The monitor cannot mistake subsequent recovery for an uninterrupted valid
mission. These are offline results only; they do not yet demonstrate that the
actual flight supervisor receives or acts on such a fault.

## Artifacts and current decision

The following folders are preserved under `output/gazebo/`:

* `native-voter-timeout-2026-11-29/`: native executable/source, library hashes,
  compiler commands and all five boundary/recovery cases.
* `imu-relay-trace-build-2026-11-29/` and
  `imu-relay-delay-build-2026-11-29/`: both normal builds, source hashes/patches,
  exported binaries and startup files, with the first export failure disclosed.
* `imu-relay-trace-capture-2026-11-29/` and
  `imu-relay-delay-capture-2026-11-29/`: complete original recordings and harness
  provenance for the clean and controlled-fault runs.
* `imu-relay-trace-analysis-2026-11-29/` and
  `imu-relay-delay-analysis-2026-11-29-v2/`: exact source matches, subscriber CSVs,
  ordered relay transactions and per-packet diagnoses. The initial delay-analysis
  snapshot is retained; the final version explicitly labels fault injection.
* `imu-relay-gate-replay-2026-11-29/`: offline latch results and final source/
  integrity archive.

The full coverage candidate remains outside the flight runner. Older accepted
and rejected scores, recordings, source archives and the handoff prompt retain
their original status and bytes. All simulator processes are stopped. There is
no new coverage value, hardware result or clearance pass.

## Next engineering step

Carry this latched validity/continuity signal into a live **diagnostic supervisor**
and demonstrate, in an unarmed fault-injection test, that a native sensor failure
cannot be silently cleared by a subsequent healthy sample. Include a wall-clock
input-silence watchdog and explicit handling of estimator resets and new sessions.
Verify the available telemetry and delivery latency before relying on it.

Then test an explicit controlled-stop/landing response in simulation, preserving
PX4's stabilization, native voting and all existing offboard freshness checks.
The mission should distinguish normal-data qualification from fault-response
qualification; it should not claim an uninterrupted valid mission across an
unhandled input gap. The earlier all-samples failures remain failures.

A later focused hover/motion trial must independently meet the unchanged
**0.150 m actual extra clearance** requirement and existing path/pose checks
before another coverage experiment. Resume reliable 99%+ qualification and further
confirmed gains after that validation, with the fixed denominator and mission
budget preserved. Neural acceleration and recognition/tracking remain later
phases as recorded in the current roadmap.
