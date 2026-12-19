# Local verification experiment — 20 November 2026

The starting best is the fully passing `lidar-east-wall-surface-seams` flight:
1,785/1,788 currently confirmed modeled-free cells (99.83%). Three disputed cells
represent 0.375 m³. The denominator remains 1,788 cells / 223.5 m³.

## Evidence behind the change

`output/gazebo/remaining-surface-audit/candidates.json` compares the saved rays
against same-side surface tiles from the preceding map, excluding previously
confirmed free cells from support. This is a diagnostic of prior support, not a
replacement for scan-by-scan attribution within each batch.

- `(11,3,0)`: the candidate tiles next to the shallow platform-edge returns lack
  support in the preceding map. Seven free scans and three hits do not meet the
  existing free/hit ratio or recent/separated-view requirements.
- `(13,0,1)`: the measured x normal does not establish a supported occupied tile.
  The preceding map has only two observations of the directly relevant tile.
  Some later grazing rays also fail the existing incidence gate. The normal alone
  does not justify retiring these hits.
- `(19,0,5)`: both south-wall and ceiling patches have repeated support, so the
  return remains ambiguous. Additional free evidence from another safe position
  is preferable to selecting a surface by assumption.

No mapping thresholds or surface gates were changed. `gps_free_map.py`, the
depth-edge guard, the airframe and tracking reserve, flight controller, freshness
checks, sensor configuration, and reference denominator retain their passing
baseline implementations.

`verification-options.json` in that audit folder identifies a missed opportunity
at handoff fifteen: a 0.5 m descent predicts a separated view of `(19,0,5)` and one
confirmation after an estimated 5.4 s hold. The original planner continues toward
a retained west-side verification goal. These are predictions from the measured
map and calibrated sensor model; they are not additional observations.

## Planner rule

While retaining a verification goal, consider cells that were confirmed free at
the preceding handoff and are now disputed. A local verification detour is allowed
only when it fits one bounded section and has a positive estimated confirmation
rate greater than the retained goal's rate. It uses the existing adjacent-ray,
view-separation, mapped-flight-envelope, and descent checks.

The original goal is saved in `survey_resume`. The route onward from the detour
must fit after reserving a whole section from the current mission-distance
allowance. At every later handoff, recheck both the one-section detour and that
onward route. If the detour becomes unviewable, blocked, or unaffordable, reassess
the saved goal. Once the detour is reached or its targets are confirmed, resume
the saved goal using the current map and remaining budget. Nested detours are not
allowed. Actual scan evidence remains the only basis for classification.

## Validation status

All 128 unit/regression tests pass, including local verification and goal
resumption, rejection without newly disputed cells, blocked descent, insufficient
remaining distance, and cancellation when the remaining budget shrinks.

The first replay attempt was rejected at the latest recording's handoff nineteen:
its audit caught a suspended goal that no longer fit after continuing a detour.
No live flight was started. `local-verification-checks/rejected.json` preserves
that result. The added per-handoff feasibility check addresses this failure.

Fresh chronological validation passed in
`output/gazebo/local-verification-checks-v2/`: 76 checkpoints and 73 route proposals
across the stopped beam-edge recording and three successful captures. There were
zero false-free cells at any scan update. Minimum independent proposed clearance
was 0.245 m beyond the airframe. Suspended onward routes also passed. The latest
capture reproduced its free, blocked, ever-free, scan-history, and reconfirmation
evidence exactly at all 25 checkpoints and retained its 1,785-cell final map.
Changed proposals are not newly flown observations or additional coverage.

## Completed flight

`output/gazebo/lidar-east-wall-local-verification/` passed its full flight score,
but did not improve coverage. The best passing flight remains
`lidar-east-wall-surface-seams` at 1,785/1,788 (99.83%).

| Measure | New flight |
| --- | ---: |
| Final currently confirmed free cells | **1,781/1,788 — 99.61%** |
| Final confirmed / fixed reference volume | **222.625 / 223.5 m³** |
| Remaining | Seven blocked cells; zero unknown |
| Change from best / peak during this flight | −4 cells / 1,782 cells |
| Cells with free observations / ever confirmed | 1,788 / 1,787 |
| Occupied or outside cells ever marked free | **0** |
| Unsafe route proposals | **0** |
| Sections / moving segments | 24 / 65 |
| Selected goals reached | 11/11: seven exploration, four verification |
| Opportunistic detours actually selected | **0** |
| Accepted mapping scans | 4,566 |
| GPS / LiDAR fusion | GPS not fused; continuous LiDAR fusion in scored windows |
| Flight outcome | Passed, landed and disarmed |
| Minimum sampled clearance beyond airframe | 0.174 m |
| Maximum path deviation | 0.083 m, below the unchanged 0.150 m limit |
| Maximum scored LiDAR / PX4 position error | 0.029 / 0.044 m |
| Registered commanded distance | 47.430 m |
| Map-and-plan wall time, minimum / median / maximum | 22.27 / 31.19 / 39.01 s |
| Requested observation holds | All completed; three exceeded four seconds, maximum 6.4 s |

The same 24-section budget, estimator parameters, battery model, and safety limits
were used. `source-validation.json` confirms production source stayed fixed.
The flown route differs from the previous best. The detour mechanism was exercised
in recorded-map proposals, but **not selected on this live trajectory**; this flight
does not demonstrate a flown detour or establish a coverage benefit from it.
Map-and-plan wall time is a host processing measure, separate from command-to-motion
delay and from hardware performance.

The previous partition-side gap `(13,0,1)` is confirmed in the new final map, with
327 free observations, one remaining hit, and 32 later confirmations. The original
narrow platform gap `(11,3,0)` and upper southeast corner `(19,0,5)` remain blocked.
Five other cells became final gaps, giving the net four-cell loss relative to the
best flight. Resolving one old gap is not a net coverage improvement.

| Final blocked cell | Free / hit scans | Recent free scans | Separated recent views |
| --- | ---: | ---: | --- |
| `(0,15,2)` | 362 / 9 | 3 | No |
| `(11,3,0)` | 8 / 2 | 0 | No |
| `(11,3,1)` | 113 / 20 | 1 | No |
| `(11,4,1)` | 72 / 5 | 21 | No |
| `(11,5,1)` | 261 / 27 | 163 | Yes |
| `(13,2,0)` | 382 / 2 | 16 | Yes |
| `(19,0,5)` | 383 / 11 | 3 | No |

Three cells fail the ten-to-one ratio, six lack thirty recent clear scans, and
five lack separated recent views; these groups overlap. The current gap is
0.875 m³. All modeled-free cells being observed, and 1,787 being confirmed at some
time, do not replace the simultaneous final-map measure.

The final update lost `(0,15,2)` without gaining any cells. Its hit count rose from
zero to nine. A separate reconstruction in
`output/gazebo/local-verification-final-reset-trace/` reproduces the original free,
blocked, ever-free, scan-history, and reconfirmation evidence exactly. Its nine
registered endpoints are near the northwest wall corner: x = 0.016–0.066 m,
y = 7.962–7.977 m, z = 1.084–1.123 m. No surface axis or patch was assigned; two
rays were provisional grazing candidates. These coordinates do not by themselves
justify retiring the hits.

After landing, the runner waited on an unresponsive Gazebo process despite
SIGTERM and SIGINT. Captures were already archived and PX4 had closed its ULog.
Terminating that simulator PID allowed normal ULog copying and scoring to finish.
`shutdown-recovery.json` records this postflight cleanup. No simulator is left
running, and no flight safety check was disabled.

## Next justified experiment

The upper southeast corner was selected for verification at handoff fourteen.
At handoff fifteen it still lacked separated recent views after additional hits,
but completing the waypoint switched priority back to exploration and selected a
distant west-side goal. The new detour condition does not cover this transition:
it acts while retaining a verification goal, not after that goal has been reached.

`gazebo/check_local_followup.py` evaluates only the preceding goal's unresolved
targets using the current measured map, evidence, heading, visited goals, and
existing verification model. On the actual handoff-fifteen map, a 0.518 m route
ending at `(8.25,1.75,1.25)` m predicts one confirmation from a separated view with
a four-second hold. Its mapped flight/descent envelope passes, with 0.747 m of
independent clearance beyond the airframe. This is an **unflown proposal**, not a
confirmation or proof that later hits would not block the corner again.

Next, test a bounded second-view verification task before releasing an unfinished
verification target to a distant exploration goal. Preserve exploration fairness,
active-goal feasibility, the remaining-distance budget, actual scan thresholds,
and all safety guards. Validate that policy on the failed beam-edge recording and
successful captures before another flight. Also inspect the nine final-update
corner rays against independently occupied surface support. Do not extend the
mission or relax classification to make this result read as 100%.

## Reproduction and evidence

```bash
python3 -m unittest discover -q
python3 gazebo/check_verification_detours.py --output output/gazebo/NEW-VALIDATION
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=24 REGISTERED_FULL_ROUTE=1 \
  REGISTERED_NEIGHBORING_TILES=1 REGISTERED_REPAIR_GRAZING=1 \
  REGISTERED_REPAIR_WALLS=1 REGISTERED_RECONFIRM_CONFLICTS=1 \
  REGISTERED_GLOBAL_VIEWS=1 bash gazebo/run_route.sh \
  output/gazebo/NEW-FLIGHT partitioned_inspection multi-elevation \
  lidar-survey-east-wall-planned
python3 gazebo/analyze_registered_flight.py output/gazebo/NEW-FLIGHT \
  --baseline output/gazebo/lidar-east-wall-surface-seams
```

The completed run contains `flight-summary.json`, `leg_report.json`,
`remaining-conflicts.json`, `remaining-history.json`, `baseline-gap-comparison.json`,
`final-update-comparison.json`, `map-route-audit.json`, `survey-holds.json`,
`local-followup-proposal-15.json`, all 25 map/coverage checkpoints, production hashes,
and the original LiDAR, pose, ULog, and simulator/controller recordings.

Stage 3 remains in progress. General SLAM, arbitrary-layout robustness, onboard
compute, hardware flight, and cooperative-aircraft tracking remain unproven or
future work as described in the main handoff.
