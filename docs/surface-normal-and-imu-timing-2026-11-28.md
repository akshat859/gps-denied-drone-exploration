# Surface association and IMU timing — 28 November 2026

This follows the [measured-channel predictor audit](blind-channels-2026-11-28.md).
It tests separate surface-association corrections, explains the recorded
near-limit altitude transient, measures an execution-speed mitigation with the
simulated aircraft **unarmed**, and performs focused GPS-free flight probes.
The subsequent full flight passed its existing flight checks but finished at
**1,776/1,788 (99.33%)**, below the best **1,785/1,788 (99.83%)**. Its full result,
remaining gaps and measured fragile verification view are in the
[completed coverage report](history-half-speed-2026-11-28.md). The denominator is
unchanged: 1,788 modeled-free 0.5 m voxels, totaling 223.5 m³.

## A measured cause of the estimator transient

The earlier investigation sampled acceleration values but did not examine the
integration intervals closely enough. At sensor time **848.332 s**, the IMU
packet integrates **40 ms**, while surrounding packets integrate **4 ms**.
This is present in the packet's integration-duration fields; it is not just a
missing line in the logger output.

The installed PX4 source is commit
`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`. `EKF2.cpp` converts the measured
acceleration and integration duration into a delta velocity. The downsampler
combines a preceding 4 ms packet with the 40 ms packet. In
`EKF/estimator_interface.cpp`, the accumulated duration is clamped to twice
`EKF2_PREDICT_US`, while its accumulated delta velocity is retained. With the
recorded 10 ms prediction period, **44 ms of measured acceleration is paired
with only 20 ms of gravity compensation** in `Ekf::predictState`.

The level-hover gravity calculation predicts a false NED vertical-velocity
change of **−0.235360 m/s**. The recorded internal EKF state changes by
**−0.234574 m/s**, a difference of **0.000785 m/s**. Including the measured body-z
acceleration gives a level approximation of −0.234960 m/s with the clipped
duration, compared with +0.000400 m/s using the full measured duration. This
source-based calculation strongly supports the timing-clamp mechanism. It is
an analytic hover comparison, not a complete estimator replay or a controller fix.

The delayed estimator publishes that state **140 ms after the oversized packet**.
The previously reconstructed thrust reduction, physical descent, and 0.149470 m
tracking excursion follow. The exact upstream reason for the oversized packet
has not been isolated between simulator delivery, sensor scheduling and host
contention. No PX4 source, timing bound, estimator parameter, controller gain,
or tracking limit was changed. The existing bound must not simply be removed
to make a test pass.

![IMU interval and delayed velocity response](../output/gazebo/imu-clamp-reproduction-2026-11-28/imu-timing-step.png)

`output/gazebo/imu-clamp-reproduction-2026-11-28/` preserves the two raw packets,
source hashes, exact PX4 commit, calculation, PNG/SVG, and the five relevant
installed source files in `px4-timing-source.zip`.

## The problem also appears in earlier recordings

The three-flight timing audit finds oversized raw packets in all three captures:

| Recording | Oversized raw packets while airborne | Maximum airborne integration interval |
| --- | ---: | ---: |
| Best surface-seam flight | 17 | 32 ms |
| Local-verification flight | 15 | 36 ms |
| 24 November second-view flight | 11 | 40 ms |

The original flight scores and maps remain untouched. Those scores passed their
defined checks; this audit reveals an additional input-timing concern. Packet
counts are not a count of tracking-limit violations. PX4's
[sampling-regularity guidance](https://github.com/PX4/PX4-user_guide/blob/main/en/log/flight_review.md)
also recommends inspecting integration timing and estimator timeslip alongside
logger gaps. Here, the packet durations themselves and the delayed state jump
provide the decisive evidence.

Full audit: `output/gazebo/imu-timing-audit-2026-11-28/`.

## Unarmed timing comparison

Two fresh simulator captures use the same preserved inspection sensor model and
room, with `PX4_SIM_SPEED_FACTOR` set to 1.0 and 0.5. This is a supported
[PX4 Gazebo execution-speed setting](https://docs.px4.io/main/en/sim_gazebo_gz/#change-simulation-speed).
It changes execution relative to wall time; both captures retain the **4 ms
physics step**, room geometry, sensor settings and EKF timing bounds. Logging is
enabled from boot until shutdown for this diagnostic only.

No arming or motion command is sent. Each capture covers 120 simulation seconds
from the first attitude telemetry, with a fixed 20-second startup warm-up excluded
from the comparison. The ULogs contain no armed state, and the landed flag stays
set throughout both analyzed windows. All owned processes exit normally.

| After startup | Requested normal speed | Requested half speed |
| --- | ---: | ---: |
| Analyzed simulation time | 100 s | 100 s |
| Logged IMU packets | 24,917 | 24,992 |
| Maximum recorded integration interval | 28 ms | 4 ms |
| Packets exceeding the 20 ms EKF upper bound | 1 | 0 |
| Largest gap between logged IMU timestamps | 28 ms | 8 ms |
| Measured simulation seconds per wall second | 0.6506 | 0.4965 |

This is preliminary evidence for slower execution as a mitigation, not proof
that the delivery defect is eliminated. Offline replay workers were active
during both captures; their restart occurred during the half-speed capture, so
the comparison is not an isolated causal experiment with constant host load.
The unarmed result also does not establish airborne tracking quality. Repeat
with controlled load and then score a focused flight across both hover and
motion before another coverage trial.

A second pair reverses the order, without a manual replay restart during the
pair. Both additional analyzed windows have zero oversized packets. The
half-speed repeat has a maximum 16 ms integration interval; the normal-speed
repeat has a maximum 12 ms interval. Across the two pairs, half speed has zero
oversized packets in 200 analyzed simulation seconds, while normal speed has one
in 200.06 seconds. This is limited operational evidence, not a statistically
conclusive demonstration that slower execution eliminates the defect. The
reversed recordings and analysis are in `imu-ground-reversed-2026-11-28/` and
`imu-ground-reversed-analysis-2026-11-28/` under `output/gazebo/`.

Raw ULogs, simulator statistics, parameter/work-directory metadata, and logs are
in `output/gazebo/imu-ground-timing-2026-11-28/`. The current analysis is
`output/gazebo/imu-ground-analysis-v2-2026-11-28/`; the first analysis remains
preserved. The second labels the landed-state check precisely and adds the
logger timestamp-gap bound.

## Surface-normal consistency correction

The previous trace found nine returns whose supported horizontal normal was
overridden by a historical vertical patch. The candidate now runs the original
association algorithm first, with its existing support requirements and ambiguity
rejection. It then **vetoes an already-selected patch if its axis contradicts the
current scan's supported normal**. It does not choose an alternative patch after
the veto. Unknown current normals retain the original behavior.

The rejected patch is retained in the beam CSV's `rejected_surface_patch` field;
the original return and current normal remain available. The ordinary hit/free
evidence calculation still runs with its original uncertainty margin, normal,
and depth-edge limit. A veto does not delete a hit or declare a voxel free. All
scan-count, recency, viewpoint-separation and ten-to-one confirmation thresholds
remain unchanged, as do flight/descent envelopes and route budgets.

The first version filtered matching faces before ambiguity resolution. That
could turn an ambiguous set into a supported match using the lower direct-match
support threshold. It was stopped before any flight; its partial replays,
source archive and explanation remain in
`output/gazebo/surface-normal-checks-2026-11-28/rejected.json`. The revised rule
preserves that ambiguity rejection and only vetoes a previously selected patch.

All **134 tests pass**. The added tests use the actual saved return and verify
that its occupied cell below the top is retained, the disputed cell above it is
not assigned a contradictory historical patch, free evidence stays outside the
solid, and two competing historical faces cannot become a match merely because
one agrees with the current normal.

A separate checkpoint-eight reconstruction reproduces all 97 original focus
rays' recorded coordinates to the 1e-9 m comparison tolerance. This checks
software replay, not physical sensor accuracy. All nine focus vetoes have direct
three-point normal support, rather than relying on nearby propagated normals.
That batch also contains 1,273 vetoes outside the focus set, so success on those
nine returns is insufficient to establish a net mapping benefit. The complete
direct/propagated provenance is in
`output/gazebo/normal-veto-provenance-2026-11-28/vetoes.json`.

The chronological six-capture audit is preserved in
`output/gazebo/surface-normal-veto-checks-2026-11-28/`. It compares against the
validated measured-channel replay, asserts zero ever-false-free cells, retains
the beam-cell regression `(3,10,4)`, and audits every proposed route's mapped
clearance/descent, independent geometry clearance, section length and remaining
budget. An AST/source comparison also verifies that the classifier, constants,
and evidence rules outside registration remain unchanged.

The veto-only audit completed **126 checkpoints and 116 proposed routes** with
zero ever-false-free cells and no failed route audits. Minimum proposed
independent clearance remains 0.244140 m beyond the airframe. However, it reduces
the final confirmed count in all six recordings:

| Capture | Predictor-only baseline | Normal-veto replay | Change |
| --- | ---: | ---: | ---: |
| Stopped balanced-goal capture | 1,568 | 1,565 | −3 |
| Balanced depth guard | 1,783 | 1,777 | −6 |
| Confirmation rate | 1,779 | 1,777 | −2 |
| Best surface-seam flight | 1,785 | 1,780 | −5 |
| Local verification | 1,781 | 1,777 | −4 |
| 24 November second view | 1,782 | 1,777 | −5 |

The latest replay gains `(7,5,2)` but loses six other cells. The broad veto is
therefore **not promoted**. It remains an explicit opt-in experiment, disabled
by default. `not-promoted.json` and `production-source.zip` preserve the decision
and its frozen source/tests; ZIP SHA-256 is
`44a7267e9912fd6ea52d646f63d1cc9d71e42ced1a41b11bc8c7a4740a2d9ad3`.
These are fixed-observation reclassifications and route predictions, not flights.

## Narrower persistent free-history experiment

The existing registration excludes currently confirmed free cells from occupied
surface support. Once such a cell becomes disputed, it can become eligible to
support a surface again. The next candidate keeps **all previously confirmed
free cells** excluded from that support, including those now disputed. It uses
the union of `ever_free` and current `free` from the preceding snapshot; it does
not use reference geometry or raw observations that never met confirmation rules.

This is a static-room experiment. It does not demonstrate dynamic occupancy
handling. A new direct hit is still retained: excluding historical surface
support does not classify the cell free or erase its occupied evidence. The
new integration test verifies that distinction, and all **135 tests pass**.

Both experimental policies default to off. The working predictor's default map
reproduces all five recorded classification/evidence fields at checkpoint
seventeen exactly in `output/gazebo/default-map-regression-2026-11-28.json`.
The persistent-history candidate was replayed separately in
`output/gazebo/surface-history-checks-2026-11-28/`, using `--policy ever-free`.
It passed **126 checkpoints and 121 route audits**, with zero ever-false-free
cells, no final cells lost in any recording, and minimum independently scored
proposed clearance 0.244140 m beyond the airframe. The latest recording's final
replay gains `(7,3,2)` and `(7,5,2)`: **1,784/1,788**, compared with its original
1,782. The other five final counts are unchanged, including the best at 1,785.
This is a 0.25 m³ fixed-observation replay gain, not a new flown result.

The validated source and tests are preserved in that audit directory. An explicit
`REGISTERED_EVER_FREE_SURFACES=1` live-run flag now passes the policy through each
handoff request; it remains off by default. All 135 tests pass after this wiring.
An AST comparison verifies that flight control, existing CLI guards, classifier
thresholds and evidence algorithms are unchanged beyond the configuration plumbing.
Past-free history affects support eligibility only; it is not unioned into the
current confirmed-coverage numerator.

## Hover-window metric and focused flight probes

A first constant-setpoint audit included arrival settling and reported a 0.546 m
distance to the newly fixed climb target. That is arrival-response lag along the
climb, not a measured settled-hover violation. The corrected audit uses recorded
settling events and leaves arrival-only windows separate. It does not change the
existing moving-segment criterion or remove those flight records.

For the 24 November flight it scores **25 settled windows totaling 424.284 s**,
with a maximum target deviation of **0.058769 m**, below the unchanged 0.150 m
limit. Nineteen arrival-only windows are not relabeled as steady hover. The
initial raw audit and its source remain in `constant-hovers-second-view-2026-11-28/`;
the corrected audit is in `settled-hovers-second-view-2026-11-28/`.

The first half-speed probe, `lidar-turn-half-speed-2026-11-28`, flies the existing
0.75 m north / 0.50 m east / 0.45 m climb and the 135° out-and-back turn. It lands
and disarms. Measured leg path deviation is 0.060004 m, endpoint error 0.012053 m,
minimum clearance beyond the airframe 0.687829 m, and the 12.016 s settled turn
window stays within 0.018006 m of its target. GPS is not fused. The raw IMU
maximum is 12 ms, with zero oversized packets.

The original turn score nevertheless remains **false**: this particular test
requires at least 0.400 s of wall-match loss to qualify the recovery exercise;
the measured maximum is only 0.336 s. The tracking/clearance bounds pass, but the
intended loss/recovery condition was not sufficiently exercised. That gate is
unchanged and the result is preserved. A fresh `lidar-3d-half-speed-2026-11-28`
run uses the established 3D-leg test to answer the tracking question directly.

That fresh 3D-leg run **passes its original full score**. It records 0.061436 m
maximum path deviation, 0.011991 m endpoint error, 0.685565 m minimum clearance
beyond the airframe, 0.015013 m maximum LiDAR error, and 0.019316 m maximum PX4
position error. GPS remains unfused, position validity and external fusion hold
throughout the scored leg, and the aircraft lands and disarms. It has zero
oversized IMU packets and a maximum recorded integration interval of 12 ms.
Both flight probes preserve fixed 31-file production archives and source
verification in their `probe-validation.json` files. The failed turn qualification
is not overwritten or promoted to a pass.

These diagnostic modes retain their established 91-bearing sensor configuration;
the coverage mission's 121-bearing configuration is unchanged. Slower execution
also changes wall-clock controller processing relative to simulated time, so any
tracking difference cannot be attributed solely to reduced IMU timing gaps.

## Fresh coverage flight

`output/gazebo/lidar-east-wall-history-half-speed-2026-11-28/` is the fresh coverage
trial using the measured-channel predictor and validated free-history exclusion
at the supported half-speed execution setting. It retains 24 route sections,
the 121-bearing inspection sensor, estimator noise, evidence thresholds, 0.650 m
mapped envelope, 0.150 m tracking reserve and the fixed 1,788-cell denominator.
The rejected normal-veto policy is disabled. Its source and exact configuration
are frozen before scored planner-selected motion.

Read-only live map audits are appended to
`output/gazebo/history-half-speed-live-audit-2026-11-28.jsonl`. These independently
check current/ever-free labels, route and descent clearance, remaining budget,
policy configuration and source stability. Reference geometry is used only by
this audit and scoring, not by live goal selection. The flight completed normally,
passed its original full score, and landed and disarmed. Final confirmed coverage
is **1,776/1,788 (99.33%)**, with 12 blocked cells, zero unknown cells and zero
ever-false-free cells. All 24 route proposals passed independent audit. Maximum
path deviation is 0.081888 m; minimum sampled clearance beyond the airframe is
0.177626 m. All 31 source hashes and original archive checks pass.

The full-flight timing audit still finds four oversized airborne IMU packets,
one 28 ms and three 24 ms: slower execution did **not** eliminate the defect.
The corrected settled-hover audit passes 25 windows totaling 367.544 s, with
0.056762 m maximum target deviation. Three reached verification visits confirm
all their predicted targets; the final visit confirms only one of two. The
missed target's available ray usually hits the platform first. A 1 cm position
change can remove the nominal predicted view. See the
[full flight diagnosis](history-half-speed-2026-11-28.md) for exact evidence,
the twelve-cell table, source validation and reproduction command.

## Reproduction and next step

```bash
python3 -m unittest discover -s tests
python3 gazebo/check_surface_normals.py --policy normal-veto --baseline output/gazebo/blind-channel-checks-2026-11-28 --output output/gazebo/NEW-NORMAL-CHECKS
python3 gazebo/check_surface_normals.py --policy ever-free --baseline output/gazebo/blind-channel-checks-2026-11-28 --output output/gazebo/NEW-HISTORY-CHECKS
python3 gazebo/audit_imu_timing.py output/gazebo/lidar-east-wall-surface-seams output/gazebo/lidar-east-wall-local-verification output/gazebo/lidar-east-wall-second-view-2026-11-24 --output output/gazebo/NEW-IMU-AUDIT
python3 gazebo/reproduce_imu_clamp.py output/gazebo/tracking-estimator-2026-11-28 output/gazebo/imu-timing-audit-2026-11-28/lidar-east-wall-second-view-2026-11-24.json --output output/gazebo/NEW-CLAMP-REPRODUCTION
python3 gazebo/check_imu_ground.py --output output/gazebo/NEW-GROUND-CAPTURE --models output/gazebo/lidar-east-wall-second-view-2026-11-24/models --duration-s 120
python3 gazebo/analyze_imu_ground.py output/gazebo/NEW-GROUND-CAPTURE --output output/gazebo/NEW-GROUND-ANALYSIS
```

Use fresh output directories. Preserve the rejected experiment and all prior
captures. The fully validated predictor-only production modules are additionally
preserved in `output/gazebo/blind-channel-checks-2026-11-28/production-source.zip`
(24 files; SHA-256
`55e7f62a3382703ca160e81eb5aebe1304fa5e32e275987b99a1286d082ad707`).
The handoff prompt remains unchanged.

Next, prototype and replay a measured-map verification-view stability check,
starting with the fragile view identified in the completed coverage flight.
Evaluate pose/attitude sensitivity and useful alternative poses before selecting
an uncertainty allowance. Preserve the same coverage and safety requirements.
Continue the timing investigation under controlled load: the complete flight
demonstrates that the short ground/probe captures did not establish elimination
of oversized IMU deliveries.
