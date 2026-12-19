# Clock-aware moving fault response

This continuation repeats the previously tested 0.5 m map-authorized simulator
segment with native clock synchronization, exact LiDAR acquisition timestamps,
and matching reset counters at arming. The 12-second smoothstep, 0.0625 m/s
peak setpoint speed and isolated horizontal velocity gain of 3.6 are the same
as in the previous slow moving test. The original [2.020 s failed result](supervised-motion-2026-12-01.md)
and [controller-response evidence](landing-response-diagnosis-2026-12-01.md) are retained.
The [new protocol](clocked-motion-protocol-2026-12-04.md) keeps the original
1.5-second stopping limit and all other safety thresholds.

## Clean reference

The clean flight passed both the original motion score and the independent
clock and pose score. Its same-flight map confirmed both the swept volume and
descent column before movement. Actual horizontal displacement was 0.499899 m
with 0.005508 m maximum distance to the proposed segment and 0.070015 m maximum
time-aligned setpoint error. Minimum extra clearance across the initial hover,
map wait and movement was 0.679728 m. All 942 native LiDAR pose publications
matched ULog. The planned logger stop followed confirmed disarm.

## First planned fault run aborted during map handoff

The initial hover completed. A 1.560 wall-second gap in pose sends and a
1.460 wall-second gap in setpoint sends followed at map handoff. The map worker
returned no usable snapshot and the controller took its normal landing path.
The estimator subsequently changed its reset counter from 9 to 11. The
supervisor latched and issued a second LAND command during the landing. The
vehicle disarmed. The interruption scheduled for the middle of the segment
was never injected, so the original scorer has no moving-stop measurement
for this recording. All 600 pose publications matched ULog.

The gaps are directly measured. The capture did not time the file write,
worker startup or host scheduling separately. Preserve the original failed
score and use the [native-storage repeat protocol](clocked-motion-staged-protocol-2026-12-04.md)
to test whether the symptom recurs in a different storage configuration.

## Native Linux storage repeat

The same runner, model, binary and flight settings passed the clean reference
with the live capture directory staged on Ubuntu storage. The diagnostic-fault
run reached the moving segment and received the planned interruption while
physically translating. Neither staged run reproduced the earlier long send
gap. The longest pose and setpoint gaps around handoff were 179 and 48 ms in
the staged clean and 243 and 55 ms in the staged fault. In the first aborted
run, the native clock observer's longest gap in that interval was 48.5 ms even
while controller sends paused. The comparison does not isolate a specific
file operation or establish that staging eliminates future stalls.

| Result | Staged clean | Staged moving fault |
| --- | ---: | ---: |
| Original motion score | Pass | Fail, stopping deadline |
| Independent clock, pose and landing score | Pass | Pass |
| LiDAR poses matched to ULog | 958/958 | 762/762 |
| Minimum initial-hover, mapping and moving extra clearance | 0.679 m | 0.681 m |
| Maximum time-aligned motion tracking error | 0.071 m | 0.066 m |
| Actual horizontal speed at native LAND | Normal landing | 0.05975 m/s |
| Maximum horizontal displacement after native LAND | Normal landing | 0.03426 m |
| Actual sustained stop after native LAND | Normal landing | **1.884 simulation s** |

The sole failed motion check is the original **1.5 simulation-second** sustained
stop requirement. Fault-to-LAND API dispatch took 0.270 wall ms, and PX4
entered AUTO_LAND 0.016 simulation s after receiving LAND. The aircraft stayed
inhibited through landing and disarm. Healthy navigation and 84 checked LiDAR
publications continued after mission inhibition. The flight's own map confirmed
the complete swept and descent envelopes and had zero false-free cells.

## Independent stopping diagnosis

The native feedforward velocity, reconstructed position-loop request and PX4
estimated XY velocity satisfied the diagnostic dwell at 0.912, 0.872 and
1.072 simulation s, respectively. Those signals still differ from the 1.884 s
actual stop. First ground contact followed at 2.752 s. From 1.0 to 1.5 s after
LAND, the actual north velocity averaged -0.03098 m/s while PX4 estimated
-0.02505 m/s. The reconstructed request was -0.01659 m/s. The velocity estimate
still understated the return motion across the 0.03 m/s stop threshold. The
reconstructed request is diagnostic and omits unlogged controller state.

This flight stopped 0.136 simulation s sooner than the previous slow run and
missed the deadline by 0.384 s. The recordings differ in clock integration,
diagnostics and storage, so the comparison does not attribute that difference
to time synchronization alone. The remaining gate is actual horizontal braking
during the LAND transition. Coverage remains pending. All 303 tests passed.

## Reproduction

`gazebo/capture_clocked_motion.py` uses the retained
`crash-imu-evidence-build-2026-12-04`, the unchanged model files and fresh output
directories. Run `--case clean` and independently score it first. Then run
`--case diagnostic_silence` with the `--qualified-clean` capture. Run
`gazebo/analyze_supervised_motion.py`, `gazebo/analyze_clocked_hover.py` and the
logger-boundary audit. The staged pair wrote each live capture directory under
private Ubuntu temporary storage and copied completed files to the workspace.
Its shell transcript remained in the workspace audit directory. The original
and staged files, sources and scores are under `output/gazebo/clocked-motion-*`.
The handoff-gap comparison, native stop trace and historical signal comparison
are under `output/gazebo/clocked-motion-staged-audit-2026-12-04`.
