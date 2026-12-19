# Native pose reception, publication and ULog evidence — 3 December 2026

Independent native diagnostics now distinguish **a packet reaching PX4 and being
published** from that packet appearing in ULog. In the new restart trial, all
**259/259 transmitted LiDAR poses** are decoded and successfully published; the
first publication is missing from ULog. Five IMU timestamps missing from the
shutdown tail are independently recorded at native estimator input. The original
strict score still **fails**; the earlier two failed restart scores are unchanged.
This diagnoses an evidence-path limitation, without qualifying airborne operation
or proving the cause of every earlier missing record.

## Separate build

`pose_receiver_instrumentation.py` records native ODOMETRY decoding and the result
of the real visual-odometry publication. Records include monotonic host time,
process session, remote timestamp, position, converted acquisition time and
publication time/success. Decode also records MAVLink sequence and sender IDs.
This uses actual packets without synthetic coordinates or live ground truth.

The isolated normal CMake build retains the previous clock-confirmation
candidate's nine sources **byte for byte**. Only
`src/modules/mavlink/mavlink_receiver.cpp` adds observations. Removing its helper
and two trace blocks restores the installed receiver exactly. Pose/frame/covariance
calculations, clock filtering, voter freshness and admission decisions are unchanged
by the added trace. Installed PX4 and its binary remain unchanged.

Build: `output/gazebo/pose-receiver-trace-build-2026-12-03-v2`, executable SHA-256
`54971dee0095c23b90aed2248ad8f16b7a8be8f1c182a64c0ff7fb064c2c3696`.
The first build failed because the added local variable needed a C++ switch-case
scope; its build, patch, log and instrumentation source are preserved in the
unsuffixed build folder. No trial used that incomplete binary. All **110 focused
tests pass**, including exact diagnostic removal and rejection of missing, failed
or ambiguous native publication evidence.

## Every attempt retained

| Unarmed case | Wire / decode / publication / ULog poses | Max ULog time error | Strict result |
| --- | ---: | ---: | --- |
| First clean | 475 / 475 / 475 / 475 | 188 µs | **Fail: freshness interruption** |
| Clean repeat, identical code | 509 / 509 / 509 / 509 | 115 µs | Pass |
| Actual owned PX4 restart | 259 / 259 / 259 / 258 | 27 µs | **Fail: incomplete ULog evidence** |

The first clean has no injected fault. Native clock emission-to-observer delay
reaches **427.280 wall ms**, and IMU diagnostic delivery reaches **428.900 ms**.
Clock silence latches first, then IMU silence/staleness. LAND API completes after
0.138 ms and is acknowledged after 20.656 ms. After pose feeding stops, estimator
resets and lost external-position fusion remain in the score. The raw/integrated
IMU ULog audit nevertheless passes: offline completeness cannot establish live
freshness. The cause within native stdout, scheduling and observer processing is
not isolated. Instrumentation can affect timing; no matched comparison proves
whether it caused this interruption. The unchanged repeat is a separate passing
baseline, not a repair of the failed attempt or a repeatability claim.

The passing clean repeat preserves all **5,001** source IMU samples through the
raw, integration and estimator-input ULog audit. Maximum native acquisition age
is 60.112 simulation ms; verified static pose error is 2.024 mm against the
existing 150 mm limit. Its 1,771 zero-position setpoint writes exercise unarmed
transmission, not coverage cells or a flown route. Maximum send-to-decode time
is 9.078 wall ms; active-window clock emission-to-observer delay is at most
22.613 ms. GPS stays disabled/unfused and external position stays fused.

## Restart: publication is independently observed

The owned PID changes from 406 to 926. Both processes exit normally, and the new
PX4 attaches to the existing model. Two ULogs and separate console streams are
retained; four replacement heartbeats establish that the new process is alive.
Native clock EOF latches `native_clock_transport_closed`. No pose or mission
write occurs after inhibition; route attempts remain rejected after recovery.
LAND API dispatch takes **0.215 ms**, with no ACK during native shutdown. The
protocol predeclares no ACK requirement for this restart case, but an API call
does not prove acceptance or physical landing. A new converged session is not
established or claimed.

The absent ULog pose is the **first real transmitted measurement**, acquired at
7.736000 s. Decode records the same remote time and coordinates; publication
succeeds with sample time **7.736003 s** and publication time **7.776000 s**.
This run therefore has a logging omission, not a missing decode or failed
publication for that packet. Publication does not prove that specific pose was
fused. The other 258 poses match all stages. All 259 native publications retain
the acquisition-time and measurement-age bounds.

The declared pre-injection raw-value audit finds 750/755 IMU source samples per
sensor in ULog. The five absent timestamps are **24.992, 24.996, 25.000, 25.004
and 25.008 s**. All appear in native `SUPERVISOR,P`, emitted when the estimator
actually reads `sensor_combined`. These timestamped reads occurred despite ULog
absence. This trace lacks full raw vectors and cannot replace missing exact-value
raw evidence. Maximum active-window estimator-trace emission gap is 22.601 wall
ms and clock emission-to-observer delay is 10.981 ms.

Installed `src/modules/logger/logger.cpp` provides a consistent explanation:
`Logger::copy_if_updated` periodically subscribes to newly advertised topics and
copies the current sample; the logger later exits its sampling loop and closes
the file. Zero ULog dropouts do not guarantee initial subscription or final topic
draining. These mechanisms plausibly explain boundary omissions. Logger
subscription/drain events themselves are not traced, so their exact causal role
and the causes of historical gaps remain unproven.

The original complete ULog matching, complete pose verification and complete
raw/integrated IMU checks remain failed. The separate
`every_wire_pose_has_valid_native_publication` diagnosis is true. It does not
replace the flight score or qualify stopping, clearance or candidate promotion.

## Files and reproduction

All folders are under `output/gazebo/`:

* `pose-receiver-clean-2026-12-03`, `pose-receiver-clean-strict-2026-12-03` and
  `pose-receiver-clean-diagnosis-2026-12-03`: failed first clean.
* The same clean names ending in `-v2`: passing unchanged repeat.
* `pose-receiver-native-restart-2026-12-03`, its `*-strict-*` and `*-diagnosis-*`
  folders: failed strict restart and independent native-stage diagnosis.
* `pose-receiver-trace-preflight-2026-12-03/tests.log`: 110 tests.
* `pose-receiver-trace-build-2026-12-03-v2`: build, sources, generated queue
  headers, binary, runtime and metadata; unsuffixed folder preserves build failure.

Use the existing unarmed `capture_measured_lidar_clock.py` with this build,
retained models and a fresh output. First score with
`analyze_measured_lidar_clock.py`; then run:

```sh
python3 gazebo/analyze_pose_receiver_trace.py RUN \
  --original-analysis STRICT_ANALYSIS --output NEW_DIAGNOSIS
```

Do not edit capture sources or run heavy analysis during captures. Preserve
strict outputs/analyzer snapshots; diagnoses retain distinct names and input
hashes. `check_pose_receiver_trace.py` validates preservation and the requested
handoff refresh into `pose-receiver-trace-evidence-2026-12-03`. Integrity acceptance
is separate from experimental qualification. The source ZIP and manifest do not
replace large raw recording bytes: preserve the entire project including output.

## Next work

Isolate live diagnostic delay and establish logger-subscription readiness and
shutdown-drain evidence. Native decode/publication/input traces must account for
bootstrap and shutdown without trimming discovered gaps. If evidence acceptance
needs a new protocol, declare it before captures, retain exact raw-value checks
where claimed, test negative controls and preserve all original failures.

Then qualify the measured clock-aware airborne lifecycle and repeat the original
translating diagnostic-loss test with healthy navigation, unchanged 1.5 s stop
deadline and all clearance/tracking limits. Integrate one opt-in mission lifecycle
only after those checks pass, then replay mapping/planning regressions before a
new coverage flight. The refreshed handoff specifies that integration sequence.

No airborne or coverage flight occurred. Best historical passing coverage remains
**1,785/1,788 (99.83%)**, without recertifying historical flights under the new clock
contract. Denominator, evidence rules, flight/descent envelopes and budgets remain.
