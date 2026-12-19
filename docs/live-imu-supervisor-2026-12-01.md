# Live IMU diagnostic supervisor — 1 December 2026

## Result and scope

The previously offline integrity latch now receives native PX4 diagnostics live
through an owned simulator process pipe. Three unarmed PX4/Gazebo cases completed:
clean input remained open; a native sensor timeout and an interrupted diagnostic
feed each latched closed, inhibited subsequent diagnostic work and produced one
unarmed landing command acknowledged by PX4. Healthy input returning did not
clear either latch.

This is a diagnostic and command-path result. There was **no airborne run**, no
actual stop/landing maneuver and no new clearance or coverage score. The
experimental ordered-processing PX4 candidate remains outside the production
flight runner. Five missing estimator inputs in the native-fault case remain
missing; fault detection does not turn this into a complete-delivery pass.

The objective remains maximizing honest current confirmed coverage, with
repeatable **99%+ as a floor**, under the existing safety checks. Best passing
coverage remains **1,785/1,788 (99.83%)**. The latest coverage flight remains
rejected at 1,763/1,788 (98.60%). The denominator, classifier thresholds, motion
limits, recordings and handoff prompt are unchanged.

## Implementation

An isolated normal PX4 build extends the previous ordered-processing candidate
with a private diagnostic stream. The installed PX4 binary is unchanged. The
candidate exports source, generated queue headers, binary and startup files to
the workspace rather than depending on temporary build directories.

Native records carry a session-start marker; each estimator input's simulation
sample time and gyro/accelerometer integration periods; native estimator reset
counters; and the actual sensor-voter selection and flags. The unchanged native
40 ms voter timeout remains authoritative. No diagnostic alters that decision,
fills omitted packets or changes the estimator integration-time limits.

Native emission, Python pipe receipt and supervisor processing use the same
Linux **CLOCK_MONOTONIC_RAW** host clock. Simulation timestamps are used only for
sample continuity and study-window selection. Local installed PX4 source confirms
that this clock is passed through to the system clock; the simulator's special
handling of CLOCK_MONOTONIC is avoided. These measurements are diagnostic
emission-to-observation latency, **not sensor-to-command latency**, onboard
performance or hardware timing.

A reader thread immediately timestamps and preserves the original PX4 output.
A separate worker consumes diagnostics and checks for silence every 5 ms without
depending on simulation-time advancement. The declared diagnostic budgets are
250 ms of input/voter silence and 100 ms of native-to-worker delivery age. They
are experimental watchdog settings, not newly qualified flight-control limits.
Stale diagnostic records cannot refresh the watchdog. Queue overflow and worker
failure fail closed.

The supervisor has explicit warm-up, priming, open and latched states. A study
activates after 20 simulation seconds, with two input records and a voter record
required before opening. It checks the existing integer/positive integration
fields, 20 ms integration upper bound, sample-time continuity, native invalid
selection and estimator resets. A new session requires a new supervisor object;
later good data never reopen a latched session.

MAVLink 2 ODOMETRY supplies an independent reset-counter observation. Native and
MAVLink reset counters both settled at **7**, which is retained as the startup
baseline rather than incorrectly requiring zero. Reset changes, time rewinds,
missing handshakes, session restarts and stale records have focused tests. No
estimator reset was deliberately injected into these three native runs.

The wrapper sends no arming command and aborts on an armed heartbeat. On a latched
fault it queues one STOP_DIAGNOSTIC action. The harness sends MAV_CMD_NAV_LAND
only after verifying an unarmed heartbeat and records COMMAND_ACK. These are
ground-only command checks; normal PX4 position validity for airborne navigation
was not established. Diagnostic work ticks are bookkeeping, not flight setpoints.

## Three preserved cases

All use the same isolated binary, frozen capture harness, private startup files,
unchanged estimator/IMU parameters and the same static room. There are no global
process pauses in this batch. Requested simulator speed is 0.5; measured rates
were approximately 0.4997 simulation seconds per wall second. Each recording has
a one-simulation-second logging tail outside the scored window.

| Case | Post-warm-up study | Native raw samples per sensor | Integrator / estimator-input rows | Final state | Diagnostic ticks inhibited |
| --- | ---: | ---: | ---: | --- | ---: |
| Clean | 35 s | 8,751 | 8,751 / 8,751 | OPEN, no faults | 0 |
| Native fault | 55 s | 13,751 | 13,751 / 13,746 | LATCHED | 157 |
| Diagnostic silence | 35 s | 8,751 | 8,751 / 8,751 | LATCHED | 259 |

Raw rows match unique Gazebo sensor values exactly after the native coordinate
transform. Source measurements and logged raw sample/publication times agree;
all raw intervals are 4 ms, with no sequence gaps, ambiguous matches or ULog
dropouts. All captured states are unarmed and landed. No integrated interval
exceeds 4 ms in this batch. Inclusive ULog study-window counts above differ at
the boundary from records accepted after live activation; those live counts are
saved separately and are not substituted for raw-data counts.

The native-fault case opts into the previously isolated **120 wall-ms relay
delay**, beginning at 62.500 simulation seconds. Selection becomes invalid at
62.560 s, with flags 4/4 and selections -1/-1. Native voting rejects five stale
packets; the integrator retains all source packets while sensor_combined omits
five. The live latch first records native_sensor_invalid and subsequently records
invalid selection and the sample-continuity gap. This is expected fault
qualification, not a successful uninterrupted mission.

The silence case suppresses only the observer's diagnostic feed for **450 wall
ms**, starting after 30 elapsed simulation seconds. All **112 suppressed
diagnostic records** remain in the original PX4 log and annotated telemetry file.
PX4's raw and integrated streams remain complete. The worker detects 251.815 ms
without estimator input, then also records voter silence and the gap exposed
when its own diagnostic feed resumes. The scope is diagnostic transport failure,
not failure of the simulated IMU itself.

| Host-clock timing | Native fault | Diagnostic silence |
| --- | ---: | ---: |
| Native invalid-selection emission → detection | 0.178 ms | Not applicable |
| Last qualified input → silence detection | Not applicable | 251.815 ms |
| Detection → unarmed landing-command send | 7.322 ms | **159.452 ms** |
| Command send → PX4 ACK | 25.721 ms | 15.948 ms |
| ACK result | 0, accepted | 0, accepted |

The 159 ms command-dispatch delay is a material limitation: this harness services
queued requests from its MAVLink receive loop, rather than a dedicated flight
command dispatcher. Accepted ACKs do not prove stopping distance, physical landing,
offboard exit or safe recovery from invalid navigation. No flight-response
deadline was declared or qualified by these diagnostic tests.

Active-window native-emission-to-worker latency, excluding intentionally
suppressed records:

| Case | Records | Median | p95 | Maximum |
| --- | ---: | ---: | ---: | ---: |
| Clean | 17,500 | 0.131 ms | 0.502 ms | 77.599 ms |
| Native fault | 27,495 | 0.130 ms | 0.454 ms | 19.228 ms |
| Diagnostic silence | 17,389 | 0.130 ms | 0.405 ms | 89.163 ms |

The large maximums remain visible; medians alone would conceal host scheduling
tails. Per-record native emission, pipe receipt and processing times are saved
for independent recomputation.

## Verification and provenance

* **23 focused tests passed**: nine live-supervisor state/protocol checks, three
  reader/worker pipe-closure checks, six offline-integrity checks and five relay
  diagnosis checks.
* After the three captures, inspection found that an unexpectedly closed native
  pipe could end the worker before its silence watchdog fired. Current source
  now latches on early pipe closure, including closure during warm-up that would
  otherwise permit later activation. Actual reader/worker thread tests exercise
  unexpected EOF, normal closure after the declared study end and warm-up EOF.
  **This branch was added after capture**; the five original capture sources and
  hashes are preserved separately. It is thread-tested, not a fourth native run.
* The first attempt is retained as a failed startup: the default MAVLink 1 dialect
  lacked ODOMETRY. The second wrapper explicitly selects and verifies MAVLink 2
  before importing it. That failed attempt is not counted among the three cases.
* The candidate binary SHA-256 is
  `be6fee1b751cb10b32704c651e193c129cd13a15e04a52881517902139bd1e5f`.
  Installed PX4 remains at commit
  `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`, binary SHA-256
  `33105dc78cc74a0a55a5d1752ff16b0eac7352cb2eb82561e4eee0bccbbd05c9`.

Artifacts under `output/gazebo/`:

* `imu-live-supervisor-build-2026-12-01/`: normal build log, metadata, patch,
  exported binary/startup, eight changed native sources and four queue headers.
* `imu-live-supervisor-capture-2026-12-01/`: preserved failed initial attempt.
* `imu-live-supervisor-capture-2026-12-01-v2/`: all three completed recordings,
  full telemetry, live decisions, acknowledgements and original capture sources.
* `imu-live-supervisor-analysis-2026-12-01/`: exact raw-value joins, packet CSVs,
  latency comparison and completion evidence/source archive.

## Next engineering step

Connect an opt-in simulator supervisor to the actual offboard command lifecycle,
with prompt action dispatch independent of blocking mapping/planning or the
MAVLink receive timeout. Define response timing and command/mode acknowledgement
criteria before testing. First exercise this connection unarmed, including a
silent pipe, unexpected process exit and recovered healthy data; a latch must
continue inhibiting new routes for that session. Keep current production files
and historical flight results as the baseline until that integration is reviewed.

Then run a separately declared controlled simulator stop/landing test that
observes actual motion and mode transitions, retaining PX4 stabilization, native
freshness checks and existing offboard checks. Validity faults need explicit
abort reporting rather than being relabeled as uninterrupted successful flights.

Independently revalidate settled-hover and moving-segment actual extra clearance
of at least **0.150 m**, plus path/pose requirements, before another coverage
flight. Only then freeze a configuration for the repeatability batch and further
honest coverage gains. Neural acceleration and recognition/cooperative tracking
remain later phases in the [current direction](project-direction.md).
