# Measured LiDAR channels and recorded tracking audit — 28 November 2026

This continuation corrects an offline view-prediction error and investigates the
24 November recording. **No new flight has been started and no coverage gain has
been demonstrated.** The best passing single flight remains **1,785/1,788
(99.83%)**, while the latest completed flight remains **1,782/1,788 (99.66%)**.
The fixed denominator remains 223.5 m³ in 1,788 modeled-free 0.5 m voxels.

## View-prediction correction

The failed follow-up at `(9.25,1.75,1.75)` m relied on two rays at elevation −15°
and body bearings 165°/168°. The preceding diagnostic found aircraft self-returns
in both channels in all 47 accepted scans near that goal. The existing mapper
correctly removed them; the predictor incorrectly treated them as available.

`recent_ray_channels` now reads the same projected beam CSV that feeds heading
correction and mapping, after aircraft-return and cubemap-seam filtering. It
collects channels present in **any of the last three accepted scans**. A channel
missing throughout those three scans cannot support a predicted view. Keeping
the union allows intermittently usable channels; older and unaccepted scans
cannot restore a channel. Fewer than three accepted scans retain the previous
prediction behavior rather than inferring an availability mask from insufficient
data. The availability set is saved in each global-planner snapshot.

This restricts both exploration and verification predictions. It does not restore
discarded rays, produce free-space evidence, change the classifier, or inject
reference geometry. Pixel calibration, depth-edge checks, occupied-surface rules,
confirmation thresholds, route budgets, descent envelopes, and flight guards
remain in place. Recent availability is a prediction at the current heading and
level-hover approximation, not a guarantee of future observations at another pose.

The exact saved checkpoint seventeen reproduces all five classification/evidence
fields unchanged. At its recorded heading, **0.7398563454621948 rad**, the old
model predicts visibility of `(13,0,2)` from the failed goal; the measured-channel
model predicts none. Both blocked channels are absent from the 1,170 retained
channels. The new proposal ends at `(8.75,1.75,2.25)` m, retaining the same intended
target with one expected confirmation. Its mapped flight/descent envelope and
remaining budget pass; independent scoring clearance is 0.250 m beyond the
airframe. **That new climb has not been flown.**

Evidence: `output/gazebo/blind-channel-diagnostic-2026-11-28.json`.

## Offline regression validation

All **132 Python tests passed**, including accepted-scan selection, intermittent
channel availability, wrapped azimuth indices, the exact recorded blind-view
regression, and preservation of a usable forward view.

The chronological validation is saved under
`output/gazebo/blind-channel-checks-2026-11-28/`. It replays six preserved captures,
including the stopped beam-edge trial, the best passing flight, and both later
verification-policy flights. Every map update is checked against the unchanged
1,788-cell reference; proposals are audited for mapped clearance and descent,
independent geometry clearance, three-metre section limits, remaining route
budget, and bounded detour/follow-up behavior. The best and two latest captures
also require exact equality of free, blocked, ever-free, scan-history, and
reconfirmation fields against the original recordings.

All six replays passed: **126 checkpoints and 121 proposed routes**, zero
false-free cells at any scan update, and no failed route audits. Minimum
independently scored proposed clearance was **0.244140 m beyond the airframe**.
Three chronological checkpoints proposed bounded detours with valid onward
routes. No chronological follow-up was proposed; the separate exact-checkpoint
diagnostic above tests that branch with the original preceding goal state.
Production source remained fixed throughout validation, and both preserved ZIPs
pass hash and CRC checks. `completion-validation.json` records these checks.

| Capture | Checkpoints | Proposals | Final confirmed cells |
| --- | ---: | ---: | ---: |
| Stopped balanced-goal / beam-edge recording | 5 | 5 | 1,568 |
| Balanced depth guard | 21 | 20 | 1,783 |
| Confirmation rate | 25 | 24 | 1,779 |
| Best surface-seam flight | 25 | 24 | 1,785 |
| Local verification | 25 | 24 | 1,781 |
| 24 November second-view flight | 25 | 24 | 1,782 |

Prediction comparisons on the three most recent captures cover 16 original
verification checkpoints: measured availability removes at least one nominal
target view at 11 checkpoints, including three that lose all nominal target
views. None gains target visibility in this comparison. These are checkpoints,
not independent goals or measured successful observations. The comparisons are
saved as `best-view-comparison.json`, `local-verification-view-comparison.json`,
and `second-view-comparison.json` in the audit directory.

Replaying fixed observations tests predictions and guards; it does not simulate
taking the new routes or establish new same-flight coverage.

## Near-limit tracking investigation

`analyze_tracking_window.py` reconstructs handoff twenty-two, segment one using
the original ULog and simulator poses. Its independently reproduced peak is
**0.149470465 m**, at **1.200 s after departure**, matching the recorded score.
The margin below the unchanged 0.150 m limit is **0.000529535 m**.

The command was a 0.0212 m connector. At departure, simulator height relative to
the launch origin was 1.24753 m, the PX4 estimate was 1.27113 m, and received
LiDAR height was 1.25142 m. PX4 reported vertical velocity −0.06045 m/s in NED,
an upward estimate. The original position/agreement/freshness settling condition
has no velocity criterion and could accept this state.

The estimator transient begins before the connector's changing command: local
vertical velocity changes from +0.00073 m/s at −0.192 s to −0.01094 m/s at
−0.184 s. The delayed internal vertical-velocity state also departs from hover;
the controller's thrust magnitude then falls from approximately 0.805 to 0.776.
At the peak, true height is 1.10068 m, the PX4 estimate is 1.16429 m, and received
LiDAR height is 1.10361 m. The commanded height has returned to 1.250 m.

Position/velocity reset counters do not change in the exported window; the
estimator information-event count remains unchanged around onset. External
height fusion remains active, and the captured height-aid observations near
onset stay close to hover. The sampled IMU and bias traces, aid-source residuals,
delayed states, output-predictor errors, setpoints, thrust and motor commands are
preserved. The window retains both barometric and external height aiding; the
record does not justify attributing this event solely to either source.

These findings locate a tracking/estimator transient, but **do not yet establish
its initiating cause or demonstrate a correction**. No controller gains,
estimator parameters, settling thresholds or tracking limits were changed.
Adding a velocity condition alone might delay departure and move an excursion
into a hover interval; that would not prove improved physical tracking. Check
continuous hover as well as movement before using another coverage flight as
evidence of a resolved tracking margin.

The complete CSV exports and JSON audit are in
`output/gazebo/tracking-estimator-2026-11-28/`. Earlier narrower exports are
preserved in `tracking-window-2026-11-28/` and `tracking-sensors-2026-11-28/`.

![Recorded altitude and tracking error](../output/gazebo/tracking-estimator-2026-11-28/tracking-window.png)

## Platform-edge attribution evidence

Reconstructing checkpoint eight reproduces recorded classifications and evidence
exactly and traces **97 rays** assigned to the two high-hit free cells. All hit
heights lie within approximately 1 mm of the platform's nominal 1 m top in the
scoring model. Reference geometry is used here only for interpretation.

| Disputed voxel | Rays / distinct scans | Endpoint x range | Endpoint z range | Attribution |
| --- | ---: | ---: | ---: | --- |
| `(7,3,2)` | 39 / 39 | 3.5003–3.5096 m | 0.9990–1.0009 m | All carry vertical normal axis 0 and patch `0/7/3/2` |
| `(7,5,2)` | 58 / 58 | 3.5049–3.5457 m | 0.9993–1.0006 m | All carry vertical patch `0/7/5/2`; 9 have current normal axis 2, 49 have no assigned current normal |

For nine rays, the historical vertical patch overrides a conflicting current
horizontal normal. This is a concrete attribution inconsistency to investigate;
endpoint proximity and a normal conflict do not alone authorize retiring the
hits or declaring a cell free. No map evidence was altered in this continuation.
Keep the other 88 rays and their provenance when testing any consistency rule.

The trace, original projected return fields, and summary are in
`output/gazebo/platform-hit-trace-08-2026-11-28/`. The latest final counts remain
799 free / 137 hit scans for `(7,3,2)` and 821 / 89 for `(7,5,2)`; both fail the
unchanged ten-to-one ratio despite abundant recent and separated views.

## Reproduction and next work

```bash
python3 -m unittest discover -s tests
python3 gazebo/check_blind_view.py output/gazebo/lidar-east-wall-second-view-2026-11-24 17 --output output/gazebo/NEW-BLIND-DIAGNOSTIC.json
python3 gazebo/check_verification_detours.py --output output/gazebo/NEW-CHANNEL-CHECKS
python3 gazebo/validate_blind_channel_results.py output/gazebo/NEW-CHANNEL-CHECKS
python3 gazebo/analyze_tracking_window.py output/gazebo/lidar-east-wall-second-view-2026-11-24 --handoff 22 --segment 1 --output output/gazebo/NEW-TRACKING-AUDIT
python3 gazebo/plot_tracking_window.py output/gazebo/NEW-TRACKING-AUDIT/tracking-window.json
python3 gazebo/trace_registered_conflicts.py output/gazebo/lidar-east-wall-second-view-2026-11-24 8 --cells output/gazebo/platform-hit-targets-2026-11-28.json --output output/gazebo/NEW-PLATFORM-TRACE
python3 gazebo/summarize_conflict_trace.py output/gazebo/NEW-PLATFORM-TRACE/rays.json --output output/gazebo/NEW-PLATFORM-TRACE/summary.json
```

Before another coverage flight, isolate the estimator transient and validate a
tracking response across continuous hover and movement. Independently test
historical-patch/current-normal consistency on saved rays and chronological maps,
including the failed beam-edge regression, without weakening any evidence rule
or adding free observations behind uncertain surfaces. Then use a fresh recording
directory and unchanged mission budget to measure the corrected view predictor.

The original handoff prompt and all prior recordings remain unchanged. Both
preserved archive SHA-256 hashes still match their recorded values: original
source/chat ZIP `08e2de419c8fb0decf072a4ae8b6767be50b36be28e1284430e957a815d746ab`
and 24 November flown-production ZIP
`8634166f7fe095b6118396cdc15a0b7e0e211e3bb15bfdfcbe3c3f0302c04541`.
Stage 3 remains in progress; hardware and cooperative aircraft tracking remain
future work.
