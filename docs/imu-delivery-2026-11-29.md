# Unarmed IMU delivery investigation — 29 November 2026

The controlled unarmed test reproduced a **36 ms integrated IMU packet** while
Gazebo's independently recorded IMU continued producing measurements every
**4 ms**, without a measurement sequence gap. All uniquely matched logged raw
PX4 samples retained their original Gazebo measurement timestamps exactly.
Receipt-time distortion was therefore **not observed in these captures**.
PX4's internal IMU subscriber also reported a generation gap. Sample consumption
and queue handling are the next investigation target; a timestamp-only change
is not supported as a sufficient fix by this test.

A separate executable linked against the installed native PX4 estimator
libraries reproduced the integration-time inconsistency in **30/30 checks**.
These findings strengthen the timing diagnosis but do **not** resolve the
clearance failure or establish a flight-ready correction. No airborne test or
coverage flight was performed in this continuation. No simulator is left running.

The [latest coverage flight](combined-verification-2026-11-28.md) remains rejected
for inadequate actual clearance. Its 1,763/1,788 result does not replace the best
passing **1,785/1,788 (99.83%)**. The fixed denominator remains 223.5 m³; Stage 3
is still in progress.

## Exact installed implementation

The installed PX4 v1.17.0 commit is
`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`. Its source and binary were not edited
or rebuilt. Read-only copies and hashes of the relevant installed source are in
the evidence archive described below.

* `GZBridge::imuCallback` stamps both `timestamp` and `timestamp_sample` using
  `hrt_absolute_time()`. It rotates acceleration and angular rate from FLU to
  FRD, then publishes `sensor_accel` and `sensor_gyro`. The clock callback
  synchronizes PX4's simulation clock with Gazebo.
* Both raw sensor topics have **eight-entry uORB queues**. `VehicleIMU` detects
  discontinuous subscription generations and increments separate acceleration
  and gyro data-gap counters. It uses differences between consumed sample
  timestamps for integration. A detected gap also causes it to drain available
  gyro updates before publishing.
* The estimator's native downsampler accumulates IMU increments. With the
  unchanged `EKF2_PREDICT_US=10000`, `EstimatorInterface::setIMUData` constrains
  the downsampled integration times to **5–20 ms**, while retaining the
  accumulated delta velocity and delta angle. The output predictor receives
  the original input before this buffering step.

This source audit identifies possible mechanisms. The measurements below
distinguish what was actually observed from what the source makes possible.

## Native estimator interface probe

`gazebo/native_imu_timing_probe.cpp` derives a minimal `EstimatorInterface`
instance with actual IMU/output buffers, and calls its installed native
`setIMUData` implementation. The build helper reuses the installed compiler
configuration and existing EKF libraries. It has no MAVLink, simulator or
vehicle connection, and makes no installed-source changes.

The synthetic input is stationary, zero-rotation acceleration of −9.80665 m/s²
on body Z. Tests use normal 4 ms packets and one injected packet of 24, 28, 36
or 40 ms, at three downsampler phases. Each case is compared with uniform
4 ms subdivisions covering exactly the same elapsed time: **30 combinations**
including the regular-input controls.

| Native probe result | Measurement |
| --- | ---: |
| Completed checks | 30/30 passed their expected assertions |
| Unchanged buffered integration-time bounds | 5–20 ms |
| Largest original level-gravity imbalance | −0.235359594 m/s |
| Original 36 ms cases, phase dependent | −0.156906381 to −0.196132973 m/s |
| Largest absolute imbalance after uniform subdivision | 0.0 m/s at printed precision; assertion <10⁻⁶ m/s |
| Original and subdivided terminal input times | Equal for every comparison |

The diagnostic imbalance is buffered delta-Z velocity plus gravity multiplied
by the buffered integration time. A nonzero result shows that those two terms
no longer cancel in ideal level hover. It is **not** a complete EKF state
prediction, fusion replay, controller test or vehicle-dynamics result.
Subdivision assumes constant motion within each original packet; it cannot
recover missing measurements or establish a valid treatment of arbitrary
rotating motion. It is a diagnostic control, **not a promoted flight fix**.

The final successful build is `native-imu-probe-2026-11-29/build-v5/`, under
`output/gazebo/`. Its binary SHA-256 is
`4da13de973b2864dbf3f1b26668169657c7d62ad65c4bb945a5886dfb734fd9a`.
The complete passing results are in `results-v2/summary.json` and thirty CSVs.
Earlier build failures and the earlier result checker failure are preserved:
the checker initially compared the last changed delayed-buffer output rather
than the terminal input time. The successful version always prints that terminal
input row. No duration mismatch was inferred from the earlier checker failure.

## Controlled unarmed recordings

`gazebo/capture_imu_delivery.py` ran two separate trials using the existing
partitioned room and multi-elevation model, unchanged physics, GPS disabled and
native half-speed execution. Each lasted 80 simulation seconds from its first
attitude telemetry. Analysis excludes a fixed first 20 seconds, leaving a
60-second window per trial.

The second trial pauses **only its own unarmed PX4 process**, using SIGSTOP and
SIGCONT, for a requested 120 wall milliseconds at 40 simulation seconds after
the first telemetry sample. Gazebo and the two external topic recorders continue.
Measured pause wall time was **120.511 ms**. This is a controlled scheduling
disturbance, not an assertion that every natural flight anomaly has the same
cause.

Each PX4 run uses a private temporary working directory and a real private copy
of its `etc` tree. Its custom logger captures eleven selected topics at full
rate, including raw acceleration, raw gyro, integrated IMU, estimator state,
vehicle status and landed state. Separate Gazebo recorders capture source IMU
measurements and clocks. The installed v1.17 logger source uses the custom list
in place of its default list; both logs confirm eleven configured topics.
This diagnostic logging load differs from a coverage flight, and is shared by
both trial configurations.

The harness sends no arming commands, checks every received vehicle heartbeat
for an unarmed state, and refuses a pre-existing PX4 or occupied UDP 14550.
Post-processing independently verifies every recorded vehicle state is unarmed
and all landed-state records in the scored windows report landed. All four
owned processes in each trial exited with code zero and both ULogs closed.
No hardware is involved.

| Post-warm-up measurement | Baseline | 120 ms pause |
| --- | ---: | ---: |
| Window duration | 60 s | 60 s |
| Measured simulation / wall time | 0.499758 | 0.499648 |
| Independently recorded source IMU messages | 15,001 | 15,001 |
| Source interval min / max | 4 / 4 ms | 4 / 4 ms |
| Source sequence gaps | 0 | 0 |
| Uniquely matched logged raw acceleration records | 14,984 | 14,982 |
| Unmatched / ambiguous raw acceleration records | 0 / 0 | 0 / 0 |
| Raw sample timestamp minus matched source stamp | Always 0 µs | Always 0 µs |
| Largest interval between logged raw samples | 8 ms | 28 ms |
| Largest integrated acceleration / gyro duration | 16 / 16 ms | **36 / 36 ms** |
| Integrated packets exceeding unchanged 20 ms bound | 0 | **1** |
| Recorded ULog dropout notifications | 0 | 0 |

Gyro records give the same matching counts and timing results as acceleration.
Raw publication and sample timestamps are equal throughout both windows.
Matching uses exact float32 triples after the installed bridge's `(x,−y,−z)`
conversion, rather than assigning a measurement by nearest timestamp. The noisy
source triples are unique in these recordings. The raw capture and ULog can end
at slightly different times during shutdown; stream counts and summed logged
integration durations are not claimed as proofs of complete sample delivery.

### Exact pause sequence

The last attitude message before the pause is at 42.168 s. The largest logged
raw gap is 42.176→42.204 s, skipping six source sequence numbers in that logged
stream. Gazebo independently retains those six measurements at regular 4 ms
spacing. A **36 ms integrated packet** is logged at **42.232 s** in both
`vehicle_imu` and `sensor_combined`. This is after the injected pause; it is not
a missing log row being mislabeled as a long integration interval.

![Separate source, logged raw and integrated streams](../output/gazebo/imu-delivery-analysis-2026-11-29/plot/controlled-pause.png)

A read-only `px4-sensors status` query after the pause records **one acceleration
generation gap and one gyro generation gap** in the actual `VehicleIMU`
subscriber. This establishes that an internal subscriber experienced a gap
during that run, rather than relying only on absent raw log rows. The counters
are cumulative, were queried only after the pause, and do not timestamp the gap;
there is no pre-pause counter snapshot or baseline counter capture. They support
the queue/consumption hypothesis but do not alone locate the gap at 42.232 s.

There are seven skipped raw measurements across internal logged gaps in the
baseline and fourteen in the pause trial. These counts describe the logger's
observed stream, **not the number of IMU samples lost by the estimator**. A
logger subscription and the integrating subscriber can miss different updates.
Zero ULog dropout notifications does not rule out individual-topic omissions.

## Preserved artifacts and reproduction

All paths below are relative to the repository. Existing output directories
must be preserved; the helpers refuse to overwrite their output destinations.

* `output/gazebo/imu-delivery-2026-11-29/`: both original ULogs, Gazebo topic
  recordings, startup logs, custom topic lists, capture metadata and saved
  read-only sensor status.
* `output/gazebo/imu-delivery-analysis-2026-11-29/`: exact-match raw CSVs,
  integrated packet CSVs, anomalous rows, capture hashes, summaries, plot and
  source/integrity archive.
* `output/gazebo/native-imu-probe-2026-11-29/`: preserved build attempts,
  successful native executable/build metadata, and all passing result CSVs.

From Ubuntu in the repository root, use fresh output names:

```sh
python3 gazebo/build_native_imu_probe.py --output output/gazebo/NEW-native-build
python3 gazebo/check_native_imu_probe.py output/gazebo/NEW-native-build/native-imu-probe --output output/gazebo/NEW-native-results
python3 gazebo/capture_imu_delivery.py --models output/gazebo/lidar-east-wall-second-view-2026-11-24/models --output output/gazebo/NEW-unarmed-delivery
python3 gazebo/analyze_imu_delivery.py output/gazebo/NEW-unarmed-delivery --output output/gazebo/NEW-delivery-analysis
```

The native probe's thirty assertion checks and the capture analyzer's unique
matching, source-time ordering, sequence extraction, completed-run, unarmed,
landed and stream-window checks passed. The plot was rendered and visually
checked. The 32 production files still match the rejected flight's preflight
hashes; the existing 144-test production result is retained, not claimed as a
new rerun. No production module, PX4 installation, classification threshold,
coverage denominator, route envelope or acceptance check changed. Old recordings,
source archives and the handoff prompt retain their hashes.

## Decision and next step

Do not promote a coverage policy or start another coverage flight on this
evidence. The immediate next step is an isolated simulation variant that records
IMU subscriber generations and sample timestamps around a controlled pause,
including counter snapshots before and after it. Compare an ordered-delivery
candidate against the unchanged eight-entry queue baseline, while retaining
measurement times, accumulated motion and the existing estimator time bounds.
Changing receipt timestamps alone would not have changed the uniquely matched
raw records observed here.

Any mitigation must be checked with changing acceleration and rotation as well
as level hover; uniform splitting of a constant packet is insufficient. After
unarmed timing behavior is validated, use a focused simulated hold/motion probe
with independent geometry scoring to demonstrate at least **0.150 m actual
extra airframe clearance** in both conditions. Preserve the existing path-error
limit and freshness/estimator checks. Only then resume coverage experiments and
evaluate remaining map conflicts under the unchanged evidence rules.
