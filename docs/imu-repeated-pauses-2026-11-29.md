# Normal PX4 build, changing inputs and repeated pauses — 29 November 2026

The ordered-delivery candidate removes oversized IMU packets in this repeated
unarmed test, but **does not pass complete estimator delivery**. In the final
candidate recording, all **10,001** source samples in the common trace reach
the raw subscribers and integrator output; only **10,000** reach the estimator.
The omitted 4 ms packet coincides with a native accelerometer timeout. Preserve
that failure: the candidate is **not promoted**, and no clearance pass or new
coverage flight is established.

The normal isolated build succeeded, and a separate native changing-input probe
passed twelve expected-result checks, including negative controls. These are
useful advances, but neither compensates for the relay omission.

The [current goal](project-direction.md) remains to maximize honest current
confirmed coverage, with repeatable 99%+ as a qualification floor. That spatial
coverage floor does not relax timing, freshness, classification or flight safety
requirements. Best passing coverage remains **1,785/1,788 (99.83%)**, with the
fixed 223.5 m³ reference volume. Stage 3 remains in progress.

## Normal isolated build

The preceding [queue comparison](imu-queue-comparison-2026-11-29.md) used diagnostic
relinks whose runtime queue metadata differed from generated-header constants.
`gazebo/build_isolated_imu_px4.py` now copies PX4 into a separate Linux build tree,
modifies the actual message declarations, and performs a normal CMake/Ninja build
at PX4 commit `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`.

The seven changed native source files are:

* `SensorAccel.msg`, `SensorGyro.msg`, `VehicleImu.msg`, `SensorCombined.msg`:
  declare 64-entry queues through the normal message generator.
* `VehicleIMU.cpp`: preserve ordinary packet boundaries and reschedule while
  retained inputs remain; remove the mean-latency catch-up bundling block.
  Unconfigured-integrator and actual-generation-gap handling remain present.
* `sensors.cpp` and `EKF2.cpp`: reschedule when their respective input queues still
  contain retained updates.

IMU and EKF trace instrumentation records generations, source times and packet
durations from 35–90 simulation seconds. Generated queue headers were checked
for 64-entry definitions by the builder. All **1,141 build steps completed**.
The installed PX4 source, executable and existing estimator libraries remain
unchanged. No controller gain, estimator integration-time clamp, flight guard,
classifier threshold or live planner policy changed.

Normal-build candidate executable SHA-256:
`aa3828134f82e435ba0dba4fe46c9fe2f539adbb3279516eebbb0eebfa8188d9`.
The candidate remains a separate experimental executable, outside the production
flight runner. Baseline instrumentation was separately rebuilt against the
installed original libraries with the same extended trace window.

### Temporary-tree recovery

The first repeated-pause baseline finished, but the temporary candidate build
tree was no longer available before the candidate stage started. The compiled
executable, patch, build logs and source hashes had already been preserved in
the workspace. No candidate data were collected in that failed transition.

The candidate then ran from its unchanged saved executable using a frozen copy
of the unchanged installed startup files at the same PX4 commit. Its seven
modified sources were reconstructed and verified **byte for byte against the
build's recorded hashes**. The original generated headers were checked before
the temporary tree disappeared, but their original bytes were not retained.
`runtime-recovery.json` explicitly records these limits. The builder now saves
startup files, changed sources and generated headers alongside future outputs.
This recovery is not represented as a second compilation or a recovered full
build cache.

## Changing acceleration and rotation inputs

`gazebo/native_imu_motion_probe.cpp` is an isolated executable with no simulator,
vehicle or MAVLink connection. It uses the installed native acceleration
integrator, gyro coning integrator, estimator-interface downsampler and buffered
time clamp. Three deterministic synthetic body-vector profiles exercise
three-axis sine waves, chirps and alternating inputs. Each supplies 20,000 raw
samples at 4 ms spacing, covering 80 seconds of synthetic input.

A test FIFO controls when preserved samples are submitted; **this FIFO is a test
harness, not the live uORB scheduler**. The test compares native output times,
delta angles and delta velocities bit for bit with direct submission.

| Submission case, repeated for each profile | Result |
| --- | --- |
| Direct control | 9,989 delayed native output records |
| Capacity 64; five pauses of 5, 15, 25, 45 and 60 input steps | Maximum 61 queued samples; zero drops; output bitwise identical to direct |
| Capacity 8 with those same pauses | 117 dropped samples; output differs, as expected |
| Capacity 64, with one pause increased to 80 steps | 17 dropped samples; output differs, as expected |

All **12 expected-result checks passed**. The overflow controls show that finite
buffering is not a guarantee against arbitrary delays. These tests establish
native integration conservation given ordered retained inputs; they do not
validate complete EKF fusion, actual body trajectory estimation, controls or
vehicle dynamics under changing motion. They also do not prove live uORB
delivery; that is tested separately below.

## Repeated unarmed simulator protocol

Each run uses the existing partitioned room, multi-elevation model, 4 ms source
IMU interval, native half-speed execution and eleven diagnostic logger topics.
The harness pauses only its owned unarmed PX4 process; Gazebo and the independent
source/clock recorders continue. The declared pause schedule is:

| Seconds after first attitude telemetry | Requested wall-time pause |
| --- | ---: |
| 40 | 40 ms |
| 45 | 80 ms |
| 50 | 120 ms |
| 55 | 160 ms |
| 60 | 200 ms |

Measured pauses are saved individually. Read-only sensor and EKF counters are
captured before and two simulation seconds after each pause, and at the study
end. The scoring interval is the sixty seconds after a fixed twenty-second
warm-up in an eighty-second study. An additional common **35–75 s** absolute
source-time trace contains exactly **10,001** source samples and includes all
five pauses.

No arming commands are sent. Heartbeats are checked, and the postflight log
reader independently verifies unarmed status and landed records. All owned
processes exited cleanly with code zero. These captures do not run the live
LiDAR mapping/pose-fusion mission or demonstrate GPS-free airborne navigation.
Their purpose is IMU delivery, with the relevant estimator/IMU parameters checked
between baseline and candidate.

## Recording-completeness failure and correction

The first candidate recording has a complete common internal trace, but its
logged raw/integrated topics stop at **81.696 s**, while the study end is
**81.920 s**. The 224 ms gap fails the existing requirement that an integrated
topic extend to within 100 ms of the end. Its internal trace continues through
81.932 s. This is consistent with queued logger lag, but is not accepted as a
complete full-window log simply because the internal trace looks clean.

That recording, exact harness sources, partial analysis and failed check remain
preserved. A repeat of the candidate adds **one simulation second of unarmed
recording after the fixed study end**, allowing the logged streams to cover the
scoring boundary. The extra time is explicitly recorded as capture tail; it does
not change the pause schedule, scoring interval, packet checks or acceptance
threshold. This repeat passes the unchanged log-completeness check, but exposes
the relay fault below. The initial bounded pass is not used to erase that fault.

## Completed comparison

Both completed scoring windows have 15,001 independently recorded source
messages at exactly 4 ms spacing, with zero sequence gaps. Every logged raw
acceleration and gyro vector has one exact float32 match after the installed
FLU-to-FRD conversion, with no ambiguous matches or sample timestamp distortion.

| Measurement | Original baseline | Normal-build candidate, final repeat |
| --- | ---: | ---: |
| Post-warm-up scoring duration | 60 s | 60 s |
| Source samples in common trace | 10,001 | 10,001 |
| Raw acceleration / gyro consumed records | 9,981 / 9,980 | **10,001 / 10,001** |
| Skipped acceleration / gyro generations | 20 / 21 | **0 / 0** |
| Integrator output packets in trace | 9,937 | **10,001** |
| Actual estimator input packets in trace | 9,937 | **10,000** |
| Oversized integrated packets in full logged window | 6 | **0** |
| Maximum logged acceleration / gyro integral | 64 / 64 ms | **4 / 4 ms** |
| Complete ordered delivery across all traced stages | Failed | **Failed: one relay omission** |

The smallest baseline pause has no oversized estimator input in its two-second
follow-up window. The 80, 120, 160 and 200 ms pauses have respectively one, one,
one and two oversized inputs in their follow-up windows. One additional baseline
oversized interval lies outside those pause follow-up windows and is retained
in the full-window count. It is not attributed to an injected pause without
evidence. Acceleration and gyro integrals can also differ in this failed baseline.

The candidate keeps 4 ms packet durations across every pause and retains all
raw samples. Maximum source-to-consumption delay reaches **92 ms**, so this is
not a zero-latency result. All raw generation-gap and EKF missed-message counters
remain zero; those counters alone would miss the relay omission.

## Exact remaining relay fault

At source time **61.920 s**, the candidate consumes the acceleration and gyro
sample and publishes its 4 ms integrated packet. The log then records:

`ERROR [sensors] Accel #0 fail: TIMEOUT!`

The packet does not appear in `sensor_combined` or the actual EKF input trace.
The next estimator input is at **61.924 s** with only a 4 ms integral, leaving
an **8 ms timestamp interval with 4 ms of uncovered input**. The raw source,
raw subscribers and integrator do not have a gap at this point. This locates the
omission between integrator publication and estimator input. It is not merely a
missing ULog row: the independent EKF trace also omits it.

`relay-failure.json` and `relay-timeout-window.log` preserve the exact sequence.
The native timeout and omission coincide, but the precise decision path has not
yet been instrumented. The source also uses a subscription `copy()` during
callback-selection bookkeeping, and that copy shares generation state. A timeout
decision and a bookkeeping side effect are hypotheses to distinguish, not a
proven root cause. **Do not disable sensor voting, failover or freshness checks
to make all-samples delivery pass.**

The candidate fails the complete-delivery criterion despite eliminating the
oversized-packet symptom. No flight promotion or relaxed acceptance follows.

## Preserved artifacts and verification

All folders below are under `output/gazebo/`:

* `imu-isolated-build-2026-11-29/`: normal build logs/metadata, executable,
  seven-file patch and hash-verified source snapshots, frozen runtime and recovery.
* `imu-changing-motion-2026-11-29/`: native motion executable, source, build
  metadata and twelve complete results including overflow controls.
* `imu-repeated-baseline-build-2026-11-29/`: original-behavior trace binary and
  exact copied sources.
* `imu-repeated-pauses-2026-11-29/`: baseline recording, original harness
  snapshots and the failed candidate transition record.
* `imu-repeated-pauses-candidate-2026-11-29/`: first candidate recording and
  its exact source snapshot; retained despite full-log completeness failure.
* `imu-repeated-pauses-analysis-2026-11-29/` and
  `imu-repeated-bounded-trace-2026-11-29/`: initial failed full-window audit and
  separate bounded trace result.
* `imu-repeated-pauses-candidate-tail-2026-11-29/`: final candidate recording
  with an explicit unarmed logging tail.
* `imu-repeated-pauses-analysis-2026-11-29-v2/`: comparison, raw-match and
  subscriber CSVs, exact omission, failure window, source archive and integrity
  validation. Integrity validation is separate from the failed candidate test.
  The final completion record is `evidence-v2/completion-validation.json`;
  the earlier evidence snapshot remains preserved.

The 32 production files, installed PX4 binary/libraries, original coverage
recordings, source archives and handoff prompt remain unchanged. The existing
144 production tests and seven revised-target tests are not claimed as new
reruns. New native component checks and the repeated-pause recording audits are
reported at their actual scope. All simulator processes are stopped.

## Next task

Instrument the relay at each consumed `vehicle_imu` generation, voter selection
and validity decision, bookkeeping copy and `sensor_combined` publication. Repeat
the timeout-boundary case with the normal candidate while preserving the native
freshness and failover rules. Determine whether the missing input is intentionally
rejected as stale, consumed by bookkeeping, or follows another path; verify how
control freshness and estimator history should be handled separately before
changing behavior. Preserve this recording as a regression.

Only after delivery behavior and all safety conditions are justified should a
focused simulated hover/motion probe attempt the unchanged **0.150 m actual extra
clearance** requirement. Reliable 99%+ coverage and further honest gains follow
that work, with the fixed denominator, safety checks and mission budget retained.
