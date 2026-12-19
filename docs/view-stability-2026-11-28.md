# Verification-view stability — 28 November 2026

The offline prototype rejects the platform view that failed in the
[latest flight](history-half-speed-2026-11-28.md), while preserving all six
targets from its first three successful verification visits. Seven preserved map
sequences pass **151 checkpoint checks and 145 candidate-route audits**, with no
route lost and no safety failure. A useful earlier viewing opportunity also
exists for the missed cell: a **0.504 m** move at checkpoint ten.

The experiment also catches a limitation: independent position/attitude samples
can miss a failure caused by their combination. The prototype therefore remains
**offline and unpromoted**. No new flight was run and no current coverage gain
is claimed. The latest flight remains **1,776/1,788 (99.33%)**; the best remains
**1,785/1,788 (99.83%)**. Stage 3 is still in progress.

Results are preserved in `output/gazebo/view-stability-2026-11-28/`.

## What was built

`gazebo/verification_stability.py` wraps the existing calibrated-ray predictor.
It intersects its nominal verification view with six independent position
changes and six independent roll, pitch and yaw changes. Tilt rotates both the
calibrated ray and the sensor's physical offset. Every returned target must also
pass the original nominal predictor and its adjacent-ray depth-edge check.
Measured blind-channel filtering is retained.

This thirteen-pose screen is a finite sensitivity test. It does not establish
visibility for every continuous pose or simultaneous change. It affects predicted
views only. The production planner, map replay, classifier, sensor configuration,
surface rules, PX4 controls, clearance guards and denominator are unchanged.
Nothing was enabled in live planning.

Four added tests check calibrated-vector rotation against the mapper's
quaternion projection, zero-change equivalence, retained blind-channel filtering,
a usable clear view, and invalid parameter rejection. The complete suite passes
**139 tests**.

## Measurements used to choose the test scales

An audit uses estimated poses in the latest flight's handoff requests after
recorded settling events. It reads no reference geometry or truth pose. The
1,478 available samples give:

| Measure | Result |
| --- | ---: |
| Median / 95th percentile estimated distance from commanded goal | 0.00827 / 0.02483 m |
| Maximum estimated distance / maximum absolute coordinate error | 0.04230 / 0.04193 m |
| Maximum absolute roll / pitch | 0.21057 / 0.23142° |
| Maximum yaw change relative to the window's last estimate | 0.04439° |

The main screen uses **±0.05 m independently along each position axis** and
**±0.25° independently about each attitude axis**. A further comparison uses
±0.06 m and ±0.5°. These are experimental scales informed by this capture,
not certified bounds on truth error or future flight performance. Request
windows end before their own map-processing hold, so the audit does not cover
every planning-hold sample. The flight's separate truth-based settled-hover
maximum was 0.05676 m. The **0.150 m flight tracking limit and reserve remain
unchanged**; the view screen does not replace them.

## Seven-sequence proposal checks

For the six older recordings, inputs are the previously validated free-history
replay maps. The latest recording uses its original flight maps. Each proposal
uses the actual previous survey state and request from that sequence. A
zero-perturbation control first reproduces the recorded baseline's full candidate
route and relevant survey metadata exactly. The candidate then changes only the
verification predictor.

| Source sequence | Maps | Candidate routes | Changed proposals |
| --- | ---: | ---: | ---: |
| Stopped balanced goals / beam-edge regression | 5 | 5 | 0 |
| Balanced depth guard | 21 | 20 | 1 |
| Confirmation rate | 25 | 24 | 0 |
| Best surface seams | 25 | 24 | 0 |
| Local verification | 25 | 24 | 0 |
| 24 November second view | 25 | 24 | 0 |
| Latest history/half-speed flight | 25 | 24 | 3 |
| **Total** | **151** | **145** | **4** |

All candidate routes pass the unchanged mapped flight/descent envelope,
independent room-geometry clearance, section length, goal-distance budget and
applicable suspended-goal checks. Minimum proposed clearance beyond the airframe
is **0.244140 m**. Every input map and request retains its hash. This is a set of
independent proposals from fixed observations and actual prior survey states;
it is not a counterfactual flight or a new incremental mapping replay.

In the latest flight, the screen leaves checkpoint 15's three-target visit,
checkpoint 18's two-target visit and checkpoint 21's one-target visit unchanged.
Their six targets were actually confirmed in the recorded flight. At checkpoint
22 it rejects both targets at the fragile original goal and instead proposes
`(5.25, 5.75, 1.75)` m for `(11,7,1)`. That unflown replacement also passes all
729 combined samples described below. The screen does not recover a useful late
route to `(8,2,1)` within the remaining budget, even when the position allowance
is reduced to 1 cm.

## The earlier opportunity and its actual limits

At checkpoint nine, `(8,2,1)` was confirmed free. At checkpoint ten it is newly
disputed while the aircraft is still on the west side of the platform. An
isolated target query finds a route to **`(2.75, 2.25, 2.25)` m**, only
**0.503706 m** away. The unchanged evidence model estimates one confirmation,
eight additional free scans and a four-second hold.

The local route passes the mapped flight/descent check and independent clearance
audit, with **0.248976 m** extra clearance beyond the airframe. After reserving a
whole 3 m section, a **12.5 m** onward route to the original exploration goal
`(8.25, 3.25, 1.25)` still fits the **34.503706 m** remaining allowance. Its
independent clearance is **0.25 m**. The local-plus-onward route adds **1.0 m**
to the original commanded distance. Both routes use the same measured map;
reference geometry is only the independent evaluator.

A denser visibility check combines every position component in
`{-0.05, 0, +0.05}` m with every roll/pitch/yaw component in
`{-0.25, 0, +0.25}` degrees: **729 poses**. This short earlier view retains the
target in all 729 samples. It also passes all 729 at the larger ±0.06 m / ±0.5°
scale. A second earlier view at checkpoint eleven and the late replacement for
`(11,7,1)` pass their respective 729-sample checks too.

These remain unflown predictions. The isolated query specifically asks about
the later missed target and does not demonstrate that an online planner would
prioritize it. No synthetic observation was inserted into any map.

## A combined-sample failure that prevents promotion

A separate generic diagnostic considers **all newly disputed, formerly free
cells** while an exploration goal is retained. It finds eight independent
one-section opportunities in the latest recording, each with a safe onward
route after a whole-section reservation. It does not hardcode target cells or
use reference geometry to choose them.

At checkpoint ten, this generic query prefers `(2.25, 2.25, 1.75)` m, a
1.503706 m route predicting three confirmations. Two targets pass all 729
combined samples; `(8,2,1)` passes **728/729**. The failing combination is
position `(-0.05, +0.05, -0.05)` m with roll/pitch/yaw
`(+0.25, +0.25, -0.25)` degrees. It passed the thirteen independent samples.
The combined position corner is 0.0866 m from nominal, larger than the 0.05 m
axial displacement; this distinction is retained rather than relabeling the
case as a pass.

The generic query is also not a stateful flight policy. Taking all eight
independent opportunities could spend sections needed elsewhere. The existing
live detour rule applies to retained **verification** goals; it does not handle
this retained **exploration** goal. Production source is therefore unchanged.

## Preserved evidence and reproduction

Important artifacts under `output/gazebo/view-stability-2026-11-28/`:

- `settled-estimate-variation.json`: measured test scales and window limits.
- `seven-capture-05cm-025deg/`: all 151 baseline/candidate comparisons, input
  hashes and frozen source archive.
- `latest-conflicts-06cm-05deg/`: larger-allowance comparison.
- `earlier-opportunities-05cm-025deg/`: isolated earlier target queries.
- `short-view-onward-check.json`: full original-goal route after reserving a
  whole section for the short local view.
- `early-exploration-opportunities.json`: generic opportunities and onward routes.
- `combined-*.json`: denser checks, including the preserved 728/729 failure.

Reproduce in fresh destinations:

```bash
python3 -m unittest discover -q
python3 gazebo/batch_view_stability.py --output output/gazebo/NEW-STABILITY-CHECKS
python3 gazebo/check_view_stability.py output/gazebo/lidar-east-wall-history-half-speed-2026-11-28 --checkpoint 10 --target-cell 8 2 1 --output output/gazebo/NEW-EARLY-QUERY
python3 gazebo/audit_combined_view_samples.py output/gazebo/lidar-east-wall-history-half-speed-2026-11-28 10 --goal 2.75 2.25 2.25 --cell 8 2 1 --output output/gazebo/NEW-COMBINED-CHECK.json
```

The fixed reference remains 1,788 cells. The handoff prompt, original archives,
production flight source and all recordings remain preserved.

## Next justified implementation

Use a combined-sample check when scoring the shortlisted verification poses so
the independent-sample failure cannot be counted as a completed prediction.
Then prototype a bounded early verification opportunity during retained
exploration: preserve and revalidate the original goal, reserve a whole section,
cap detours per exploration goal, prohibit nesting, and resume exploration even
if the verification hold fails to confirm its target. Validate those state and
fairness rules across stored handoffs and targeted regressions before enabling
the policy or flying another coverage experiment. The unresolved IMU timing
delivery issue remains a separate open item.
