# Bounded second-view verification — 24 November 2026

The preceding completed flight is `lidar-east-wall-local-verification`: it passed
at 1,781/1,788 currently confirmed cells (99.61%), below the best passing result of
1,785/1,788 (99.83%). The denominator remains 1,788 modeled-free cells / 223.5 m³.
All original recordings and the handoff archive are preserved.

## Change and evidence

At handoff fifteen of that flight, the southeast-corner verification waypoint was
reached while its target remained disputed. Fresh hits had reset the separated-view
evidence. The normal exploration/verification alternation then selected a distant
west-side exploration goal.

The planner now permits one local follow-up after reaching an incomplete
verification goal, using only that goal's still-disputed targets. It must fit one
bounded route section and the remaining mission-distance allowance, pass the
existing flight/descent and calibrated verification-view checks, and predict at
least one completed confirmation within the existing observation-hold limits.

`survey_followup` identifies this second-view goal. It is retained only while it
remains viewable, achievable, and reachable in one section. It cannot spawn another
follow-up or an opportunistic detour; after it is reached or cancelled, exploration
receives its normal priority. Exploration can still fall back to verification when
no useful exploration route exists. The overall section budget is unchanged.

Only `drone_inspection/frontier_3d.py` changed among the preceding flight's
production files. Mapping, hit/free classification, separated-view thresholds,
surface attribution, depth-edge protection, GPS-free estimation, airframe and
tracking reserve, freshness checks, and flight control remain unchanged.

The targeted reconstruction in
`output/gazebo/second-view-analysis-2026-11-24/probe-policy.json` reproduces the
recorded free/blocked/ever-free sets, scan history, and reconfirmation evidence
exactly. The new policy selects a 0.518 m descent to `(8.25,1.75,1.25)` m, predicts
one confirmation from a four-second hold, and passes mapped flight/descent checks
and independent geometry clearance at 0.747 m beyond the airframe. These are
unflown predictions, not additional coverage or a guarantee against later resets.

## Validation

All 129 unit/regression tests pass. The new regression checks local follow-up
selection and retention, return to exploration after one follow-up, rejection of
unachievable confirmations or previously visited goals, blocked descent, zero
remaining budget, and cancellation if the follow-up becomes too far away.

Five chronological replays passed in
`output/gazebo/second-view-checks-2026-11-24/`: **101 checkpoints and 97 route
proposals**, including the stopped beam-edge capture and four successful flights.
There were zero occupied/outside cells classified free at any accepted scan
update. All proposals passed mapped flight/descent, independent clearance, and
remaining-budget checks. Minimum independently scored clearance was 0.245 m beyond
the airframe. Five second-view proposals passed the one-section and positive
predicted-confirmation checks. Both recent recordings reproduced all classification
and evidence fields exactly at their 25 checkpoints each.

## Completed flight

`output/gazebo/lidar-east-wall-second-view-2026-11-24/` passed the complete flight
and map audits. It gained one confirmed cell over the immediately preceding
flight but remained three cells below the best passing flight. **100% current
confirmed coverage is unresolved; the best remains 1,785/1,788 (99.83%).**

| Measure | Result |
| --- | ---: |
| Final currently confirmed modeled-free cells | **1,782/1,788 — 99.66%** |
| Confirmed / fixed reference volume | **222.75 / 223.5 m³** |
| Remaining | Six blocked cells, zero unknown |
| Change from preceding / best flight | +1 / −3 cells |
| Cells with free observations / ever confirmed | 1,788 / 1,787 |
| Occupied or outside cells ever marked free | **0** |
| Independently unsafe proposals | **0** |
| Completed sections / moving segments | 24 / 66 |
| Selected viewing goals reached | 9/9: six exploration, three verification |
| Bounded follow-ups actually flown | **1** |
| Accepted mapping scans | 4,598 |
| GPS / LiDAR fusion | GPS not fused; continuous LiDAR fusion in scored windows |
| Final status | Passed, landed and disarmed |
| Minimum sampled clearance beyond airframe | 0.182 m |
| Maximum path deviation | **0.149470 m**, below the unchanged 0.150 m limit |
| Maximum scored LiDAR / PX4 position error | 0.0368 / 0.1025 m |
| Registered commanded distance | 48.873 m |
| Map-and-plan wall time, min / median / max | 11.84 / 18.42 / 23.51 s |
| Observation holds | All completed; two over four seconds, maximum requested 5.6 s |

The same 24-section budget, estimator parameters, sensor configuration, battery
model, classification thresholds, and safety limits were used. All replay source
hashes matched at launch. `source-validation.json` confirms production source
remained fixed through flight. Source hashes and configuration are saved in the
run folder. The route and observations differ from earlier flights, so the net
one-cell gain is not an isolated measurement of the follow-up rule's benefit.
Map-and-plan timing is host wall time, separate from command-to-motion delay and
hardware performance.

The final update confirmed `(0,0,4)` through separated-view evidence without losing
any cells. The original partition-side gap `(13,0,1)` is confirmed with 410 free
observations and zero remaining hits. The narrow platform gap `(11,3,0)` and upper
southeast corner `(19,0,5)` remain disputed; four other cells complete the final
six-cell gap of 0.75 m³.

| Remaining cell | Free / hit scans | Recent free scans | Separated recent views |
| --- | ---: | ---: | --- |
| `(7,3,2)` | 799 / 137 | 362 | Yes |
| `(7,5,2)` | 821 / 89 | 301 | Yes |
| `(11,3,0)` | 8 / 2 | 1 | No |
| `(11,3,1)` | 38 / 5 | 18 | Yes |
| `(11,4,1)` | 168 / 4 | 27 | Yes |
| `(19,0,5)` | 871 / 3 | 2 | No |

Four fail the ten-to-one ratio, four lack thirty recent free scans, and two lack
separated recent views; the groups overlap. The two high-hit cells near the
platform already have hundreds of recent observations and separated views.
Longer holds alone are not an adequate explanation or fix for all six gaps.

## What the flown follow-up actually measured

Handoff sixteen selected `(8.75,1.75,1.75)` m to verify cell `(13,0,2)`. It predicted
one confirmation after collecting the remaining 26 free observations in a 5.6 s
hold. The arrival map added **zero** free observations of that cell.

At handoff seventeen, the new rule selected the second view at
`(9.25,1.75,1.75)` m, again predicting one confirmation from a 5.6 s hold. The quad
reached it and completed the hold, but its arrival map again added **zero** free
observations of the intended cell. Exploration priority then resumed, demonstrating
the bounded behavior rather than an unlimited verification loop.

The next map added eighteen free observations with separated viewpoints, and the
cell was confirmed later. Reconstructing that batch locates all eighteen at
positions more than two metres from the follow-up goal during subsequent movement;
none were near the follow-up goal. It would be incorrect to credit these as
observations collected during the requested second-view hold.

`verification-outcomes.json` reports each verification goal's prediction, actual
arrival evidence, next-map evidence, and final classification. Its measurement
interval includes transit and holds, not hover-only scans.
`followup-observation-locations.json` preserves the individual observation times
and estimated positions and asserts unchanged recorded classifications/evidence.

## Confirmed prediction error: aircraft-occluded rays

The nominal verification model predicted useful rays at elevation −15° and
body-relative bearings **165° and 168°**. Reconstructing handoff eighteen finds
**47 accepted scans near the follow-up goal**. In all 47, both channels returned
from the aircraft itself and were correctly discarded by the established
self-return filter:

| Predicted channel | Measured ranges | Self-return scans | Rays retained for mapping |
| --- | ---: | ---: | ---: |
| −15° elevation, 165° bearing | 0.196–0.202 m | 47/47 | 0 |
| −15° elevation, 168° bearing | 0.120–0.124 m | 47/47 | 0 |

The predictor accounts for pixel calibration and cubemap seam omissions, but it
does not model measured aircraft-occluded channel availability. This explains why
this predicted view could not supply its intended observations. The mapper's
filter was correct; the classifier and its evidence thresholds must remain intact.
`verification-ray-diagnostic.json` records the channel evidence and exact map
reproduction. The diagnostic source is retained under
`output/gazebo/second-view-analysis-2026-11-24/`.

Next, test a generic view predictor that excludes consistently self-returning
channels using the same flight's measured sensor evidence, rather than treating
them as available viewing rays. Evaluate predicted versus actually measured target
observations on saved captures and preserve visibility from usable channels.
Do not hard-code the target cell, feed reference geometry into live selection, or
relax the actual free-space or conflict-confirmation requirements. Independently
trace the high-hit platform cells against measured occupied surfaces as a separate
mapping-evidence question. No predictor correction was made during this flight.

## Tracking margin that needs investigation

The flight passed its defined tracking check, but its worst error was only
**0.000530 m (0.53 mm) below the 0.150 m limit**. This is not a comfortable tracking
margin or evidence of readiness for higher-speed or hardware flight.

The worst interval was handoff twenty-two, segment one: a 0.0212 m connector near
`(4.25,5.25,1.25)` m. The scorer recorded a 0.173 m altitude range, 0.239 m minimum
sampled clearance beyond the airframe, 0.1025 m maximum PX4 position error, and
0.0158 m maximum LiDAR position error within that interval. The endpoint error
was 0.0221 m and LiDAR fusion stayed continuous. These measurements identify a
vertical tracking/estimation interval to inspect; they do not by themselves prove
its cause. `near-limit-tracking.json` preserves the complete segment and threshold
margin. Review its ULog before another flight and keep all settling, freshness,
tracking, and landing guards unchanged.

## Reproduction and retained records

```bash
python3 -m unittest discover -q
python3 gazebo/check_verification_detours.py --output output/gazebo/NEW-CHECKS
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=24 REGISTERED_FULL_ROUTE=1 \
  REGISTERED_NEIGHBORING_TILES=1 REGISTERED_REPAIR_GRAZING=1 \
  REGISTERED_REPAIR_WALLS=1 REGISTERED_RECONFIRM_CONFLICTS=1 \
  REGISTERED_GLOBAL_VIEWS=1 bash gazebo/run_route.sh \
  output/gazebo/NEW-FLIGHT partitioned_inspection multi-elevation \
  lidar-survey-east-wall-planned
python3 gazebo/analyze_registered_flight.py output/gazebo/NEW-FLIGHT \
  --baseline output/gazebo/lidar-east-wall-surface-seams
python3 gazebo/verification_outcomes.py output/gazebo/NEW-FLIGHT
```

The completed run preserves all 25 map/coverage checkpoints, original LiDAR and
pose streams, complete ULog, controller/simulator logs, flight summary, route audit,
remaining-cell evidence/history, final-update comparison, goal outcome diagnostics,
source hashes, and configuration. The original handoff prompt and archive were
left unchanged. No simulation remains running. Stage 3 remains in progress.

`production-source.zip` contains the exact 31 hashed production files used in the
flight; its CRC and every file hash were verified. `completion-validation.json`
records that verification and the final checks so later source edits cannot
silently redefine this recorded experiment.
