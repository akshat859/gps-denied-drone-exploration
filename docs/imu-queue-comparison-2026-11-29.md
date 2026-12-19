# IMU queue and ordered-delivery comparison — 29 November 2026

An isolated simulation candidate passed the controlled unarmed pause test:
**all 3,751 source measurements in the 15-second trace window reached the raw
IMU subscribers, integrator output and actual EKF input in order**, as 4 ms
packets, with no generation gaps, relay omissions or duration mismatches.
There were also no oversized packets in its full post-warm-up recording.

Two negative controls show why both buffering and scheduling matter. The
instrumented original implementation lost seven raw samples per sensor and
delivered a 60 ms integrated packet to the EKF. Larger queues preserved every
raw sample but still delivered a 60 ms packet through native catch-up behavior.
The ordered candidate preserved the individual packet boundaries through all
three processing stages instead.

This is a **successful unarmed timing experiment**, not a clearance pass or a
coverage improvement. The candidate remains outside the production flight
runner and the installed PX4 build. No airborne simulation or coverage flight
was performed. Best passing coverage remains **1,785/1,788 (99.83%)**, and the
[latest coverage flight](combined-verification-2026-11-28.md) remains rejected.
The fixed denominator is still 223.5 m³. Stage 3 remains in progress.

## Experiment design

This follows the [source-timestamp and native estimator probe](imu-delivery-2026-11-29.md).
The installed PX4 v1.17.0 commit remains
`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`, with its source, executable and
existing link inputs unchanged.

`gazebo/build_imu_queue_variants.py` copies selected source files, compiles those
copies with the installed compiler configuration, and relinks separate
executables against the existing libraries. All compiler and linker outputs
go to new experiment directories. It reads Ninja's commands with `-t commands`;
it does not execute an installed-tree build or its post-link mutations. Each
private executable has its own startup aliases and module entry points.

All variants have identical trace instrumentation in `VehicleIMU` and `EKF2`:
source sample times, consumed subscription generations, previous generations,
integrated packet times/durations, and actual EKF input generations/durations.
The traces cover source timestamps **35.000–50.000 s inclusive**, containing
3,751 regularly spaced source measurements. Read-only `sensors status` and
`ekf2 status` snapshots are saved before the pause, two simulation seconds later,
and at the end. This closes the preceding experiment's missing pre-pause
counter snapshot.

| Variant | Buffering and scheduling |
| --- | --- |
| `trace8` | Original raw queue capacity of eight; original integration, relay and estimator scheduling; added trace output only |
| `queue64` | Runtime queue metadata expanded to 64 for `sensor_accel`, `sensor_gyro`, `vehicle_imu` and `sensor_combined`; IMU read-loop bounds increased to 64; original catch-up and downstream scheduling |
| `ordered64` | Same 64-entry queues and bounds; ordered IMU packet processing and explicit rescheduling while retained updates remain in IMU, sensor relay and EKF |

The ordered candidate removes the IMU's **mean-publication-latency catch-up
block** that can combine a retained backlog into one large integral. It keeps
the original unconfigured-integrator and genuine-data-gap handling. After
publishing one ordinary packet it schedules another work-queue turn if raw
updates remain. The sensor relay and EKF likewise schedule another turn when
their own input queue still has updates. Their backup timeouts remain present.
This preserves the work-queue structure rather than emitting every backlog
packet in one tight loop into a downstream single-entry queue.

No measurement timestamp, delta value, calibration, classifier, controller gain,
estimator time clamp, route budget, freshness check or acceptance threshold is
changed. There is no synthetic subdivision or interpolation in this candidate.
In particular, the native EKF IMU downsampler and unchanged 5–20 ms buffered
time bounds remain linked from the installed libraries.

These are **diagnostic relinks**, not a normal distributable PX4 build. Queue
capacity changes are made in copied generated topic metadata; message layouts
and generated-header constants remain unchanged, while the IMU read-loop bounds
are explicitly adjusted. A proper isolated full build using consistent message
declarations is required before considering flight integration. This limitation
does not change the consumed-generation and packet measurements recorded here.

## Unarmed captures

`gazebo/capture_imu_queue_variants.py` runs the three variants sequentially with
the same preserved room/model, 4 ms physics step, native half-speed execution,
GPS-disabled configuration and eleven full-rate logger topics. Each trial lasts
at least 60 simulation seconds from its first attitude telemetry and pauses only
its own PX4 process for a requested **120 wall milliseconds** at approximately
40 simulation seconds after that telemetry. Independent Gazebo IMU and clock
recorders continue. Analysis excludes the first 20 simulation seconds.

Measured pause lengths were 120.178 ms, 120.248 ms and 120.081 ms for `trace8`,
`queue64` and `ordered64`, respectively. The source has **4 ms minimum and
maximum intervals and zero sequence gaps in every post-warm-up window**.
Measured simulation/wall ratios are 0.499885, 0.499722 and 0.499519. The baseline
and queue-only analysis windows are 40.000 s; the ordered trial's is 40.060 s
because its first available telemetry after the requested boundary is later.
The common absolute trace window remains exactly the same for all variants.

The harness sends no arming commands, refuses a pre-existing PX4 or occupied
UDP 14550, and checks received heartbeats. Post-processing independently verifies
every logged vehicle state is unarmed and all landed records in the analysis
windows report landed. All four owned processes in every completed trial exited
with code zero; ULogs closed and no simulator remains running.

The first attempted capture stopped before collection because the isolated
folders lacked `px4-alias.sh`. The failed startup and its logs are preserved in
`imu-queue-captures-2026-11-29/`. Adding the private alias file and module entry
points did not change the compiled executable hashes. Completed captures use
the fresh `imu-queue-captures-2026-11-29-v2/` directory. All paths in this report
begin under `output/gazebo/` unless a source path is shown.

## Actual subscriber and estimator measurements

| Measurement in common 15-second trace | Original `trace8` | Queues only `queue64` | Ordered `ordered64` |
| --- | ---: | ---: | ---: |
| Source measurements per raw sensor | 3,751 | 3,751 | 3,751 |
| Acceleration / gyro consumed records | 3,744 / 3,744 | 3,751 / 3,751 | **3,751 / 3,751** |
| Acceleration / gyro skipped generations | 7 / 7 | 0 / 0 | **0 / 0** |
| Integrator output packets | 3,735 | 3,737 | **3,751** |
| Actual EKF input packets | 3,734 | 3,733 | **3,751** |
| Largest acceleration / gyro packet duration at EKF | **60 / 60 ms** | **60 / 60 ms** | **4 / 4 ms** |
| Packets at EKF exceeding unchanged 20 ms bound | 1 | 1 | **0** |
| Published IMU packet timestamps absent from EKF trace | 1 | 4 | **0** |
| Complete ordered 4 ms delivery across all traced stages | No | No | **Yes** |

![Subscriber intervals and actual EKF packet durations](../output/gazebo/imu-queue-analysis-2026-11-29/plot-v2/queue-comparison.png)

The original variant's raw data-gap counters rise from **0/0 before the pause
to 1/1 after it**. At 41.928 s the raw subscriber generation advances by eight
instead of one, skipping seven source samples. It subsequently publishes the
60 ms integral at 41.956 s, which the EKF consumes. The trace therefore locates
the subscriber loss and oversized packet rather than inferring them from ULog
omissions.

The queue-only variant's raw counters stay at zero and its subscribers consume
all source samples. However, its native catch-up behavior publishes a 60 ms
integral at **43.420 s**, about **1.100 simulation seconds after the pause
marker** at 42.320 s. The EKF receives that integral at 43.436 s. Buffering alone
prevents the raw loss while leaving the excessive combined interval unresolved.

The ordered variant's before/after/end raw gap counters and EKF missed-message
counter all remain zero. All four traces preserve the complete source timestamp
sequence. Each published packet has matching acceleration and gyro durations at
the EKF, with no packet timestamp absent and no mismatch between timestamp
interval and integrated duration. Maximum receipt-minus-source delay is still
**40 ms at the raw subscriber/integrator and 48 ms at the EKF** during catch-up.
Preserving order does not make processing instantaneous.

Missing individual source timestamps at an integrated stage do **not** by
themselves mean data loss: a longer integral can legitimately combine them.
The analyzer separately reports packet durations, interval-versus-integral
residuals and correspondence between integrator output and EKF input. The
original and queue-only variants also omit one and four published 4 ms packets,
respectively, between the integrator and EKF in this trace. Those relay omissions
are visible in the stage comparison even though the EKF's own missed-generation
counter remains zero; that counter cannot detect a packet never relayed to its
input topic. The ordered candidate has neither bundling nor relay omissions in
the traced window.

## Full post-warm-up log checks

Exact float32 acceleration/gyro value matching independently identifies source
measurements. Every logged raw record in every trial has exactly one source
match, and its sample and publication timestamps equal that source timestamp:
**zero unmatched records, zero ambiguous matches, zero timestamp distortion**.
This is not a nearest-time association.

The ordered trial logs 10,010 records in each raw and integrated stream across
its 40.060-second analysis window; all internal logged intervals and all
integrated packet durations are 4 ms. Source and ULog endpoints differ slightly
at shutdown, so this count is not presented as an exact full-window delivery
certificate. The independent 15-second subscriber trace supplies the complete
stage-by-stage correspondence.

The original and queue-only variants each have one 60 ms integrated packet in
the full post-warm-up log; the ordered candidate has zero packets above 20 ms.
There are no recorded ULog dropout notifications. Individual raw log omissions
remain distinct from the actual subscriber counts in the table.

## Evidence, checks and reproduction

* `imu-queue-variants-2026-11-29/`: copied/modified native sources and local
  headers, compiler/linker commands, original link-input hashes, replacement
  libraries, executable hashes and private frontends for all three variants.
* `imu-queue-captures-2026-11-29-v2/`: original ULogs, independent source/clock
  recordings, full trace/startup logs, counter snapshots and fixed harness hashes.
* `imu-queue-analysis-2026-11-29/`: unique-match and integrated CSVs, subscriber
  trace CSVs, exact anomaly rows, comparison JSON, checked plot, compact source
  archive and completion validation.
* Earlier failed startup, preliminary trace reports and first plot rendering
  remain in place. Existing coverage recordings and the original handoff archive
  are preserved.

The three native executables compiled and linked successfully. Exact matching,
unarmed/landed state, source sequence, trace correspondence and the successful
candidate's complete-delivery checks pass. Negative controls retain their
recorded faults. All 32 production files still match the rejected flight's
preflight hashes. The prior 144-test production result is retained; it is not
reported as a new test run. No production-code change required another mapping
replay during this diagnostic.

From Ubuntu in the repository root, choose fresh output names:

```sh
python3 gazebo/build_imu_queue_variants.py --output output/gazebo/NEW-queue-builds
python3 gazebo/capture_imu_queue_variants.py --variants output/gazebo/NEW-queue-builds --models output/gazebo/lidar-east-wall-second-view-2026-11-24/models --output output/gazebo/NEW-queue-captures
python3 gazebo/analyze_imu_queue_variants.py output/gazebo/NEW-queue-captures --output output/gazebo/NEW-queue-analysis
```

## Decision and next work

Keep `ordered64` as an **unarmed-tested experimental candidate**, outside the
production runner. The evidence supports a specific correction to investigate:
retain enough raw history and process queued packets through every stage without
merging their elapsed time into an oversized estimator input. It does not yet
show behavior under changing acceleration/rotation, repeated or longer stalls,
coverage-flight host load, estimator fusion during airborne motion, or adequate
actual clearance.

Next, exercise varying acceleration and angular motion and repeated bounded
pauses, checking both timing and integrated motion. Prepare a normal isolated PX4
build with consistent queue declarations before flight integration; preserve the
installed baseline. A later focused simulated hover/motion test must independently
meet **0.150 m actual extra airframe clearance** during both holds and motion,
along with the existing 0.150 m path-error, estimator and freshness requirements.
Only after those checks pass should coverage work resume. The evidence rules,
0.65 m mapped envelope, descent checks, 24-section budget, recordings and fixed
1,788-cell denominator remain unchanged. The handoff prompt is unchanged.
