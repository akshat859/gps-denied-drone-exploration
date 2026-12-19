# Measured LiDAR command admission

The previous clean attempt B failed the original strict score when one audit
row paired a send timestamp with a native clock view observed after that send
had begun. Its [original result](pose-bootstrap-results-2026-12-04.md) stands.
The new opt-in transport records the native and simulator clock views that the
single I/O owner checks at final admission. It separately records send API
entry and completion. The native PX4 build, LiDAR source, clock limits and
original scorer are reused. See the [predeclared ground protocol](lidar-admission-protocol-2026-12-04.md).

The independent audit joins each recorded native clock timestamp with the
actual clock observer stream. It checks admission and API-entry freshness,
transport counts, measurement age and inhibition order. A deterministic test
advances the native clock inside the send call and verifies that the audit
retains the earlier, checked view. Additional tests reject stale, future and
missing proof. All 280 tests passed before capture.

## Clean repetitions

| Result | Attempt A | Attempt B |
| --- | ---: | ---: |
| Strict score, first-pose audit and admission audit | Pass | Pass |
| Native and ULog poses matched to transmitted poses | 512/512 | 510/510 |
| Setpoints with verified final admission | 1,726 | 1,740 |
| Raw and integrated source IMU samples | 5,001/5,001 | 5,001/5,001 |
| Maximum pose timestamp conversion error | 90 µs | 72 µs |
| Maximum native pose age | 60.049 simulation ms | 60.025 simulation ms |
| Maximum IMU diagnostic delivery delay | 25.967 wall ms | 29.864 wall ms |

Both clean runs kept the gate open through study close and retained the exact
first native pose in ULog. All 4,488 guarded sends have a checked clock view
with a matching native observation and valid timing at admission and API entry.
The captured timestamps are for calls to the send API. Native decode and ULog
pairing provide independent evidence for pose delivery.

## Clock-guard rewind

The original strict score, startup check and admission audit all passed. All
256 transmitted poses decoded, published and matched ULog. All 258 pre-fault
setpoints have complete admission proof. The single rewound guard observation
latched the adapter. It remained inhibited as subsequent observations returned
to normal, with zero pose or mission writes after inhibition. The unarmed LAND
API call completed **1.218 wall ms** after detection and PX4 acknowledged it
**22.056 wall ms** after API completion. The world clock continued forward.

## Return to coverage flight

1. Finish the ground shutdown evidence. An earlier intentional process restart
   still has a final datagram with no native decode evidence. Planned stop also
   left some native IMU reads outside ULog. Keep planned shutdown and unexpected
   process loss separate in the protocols and qualification records.
2. Run the clock-aware airborne simulator hover and landing lifecycle. Verify
   real LiDAR pose, reset baseline, command admission and normal and fault landings.
3. Qualify the bounded translating fault test. Require sustained actual stop
   within **1.5 simulation s** and retain the tracking and clearance rules.
4. Replay the fixed coverage and route regressions. Then run a **new map-driven
   coverage flight** using the qualified transport and the same flight's live
   LiDAR and estimated pose. Keep the 24-section budget, full swept 0.65 m mapped
   envelope and confirmed descent column. Independently require at least 0.150 m
   extra clearance and at most 0.150 m path and pose error. Score against all
   **1,788** modeled free cells with **1,771** current confirmed cells as the
   99% qualification floor. Continue seeking useful coverage within the budget.

The two clean repetitions and rewind qualify the new ground admission evidence.
Airborne and coverage results are pending.

## Reproduction

Use `gazebo/capture_admitted_lidar.py` with the preserved
`pose-bootstrap-build-2026-12-04` binary, the same models and a fresh output
directory. Use `--case clean` or `--case clock_rewind`. Run the original
measured-LiDAR scorer, receiver and logger-boundary diagnostics, and first-pose
check. Run `python3 -m gazebo.analyze_lidar_admission RUN --output NEW_JSON` for
independent admission verification. Captures, strict scores and diagnostic
reports are under `output/gazebo/lidar-admission-*`.
