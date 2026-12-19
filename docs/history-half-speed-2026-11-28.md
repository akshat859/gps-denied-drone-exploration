# Coverage trial and view sensitivity — 28 November 2026

The fresh GPS-free PX4/Gazebo flight passed its existing flight checks, landed,
and disarmed. It finished at **1,776/1,788 currently confirmed cells (99.33%)**,
or **222.0/223.5 m³**. This is six cells below the 24 November flight and nine
below the best passing flight, which remains **1,785/1,788 (99.83%)**.
**100% current coverage has not been achieved; Stage 3 remains in progress.**

The trial is preserved in
`output/gazebo/lidar-east-wall-history-half-speed-2026-11-28/`.
This report supersedes the pending-flight status in the preceding diagnostic
report, without rewriting the original handoff or old experiment results.

## What changed and what was held fixed

This flight combines three changes documented in the
[predictor audit](blind-channels-2026-11-28.md) and
[surface/timing investigation](surface-normal-and-imu-timing-2026-11-28.md):

- View prediction uses channels retained in the three most recent accepted
  scans, excluding channels consistently filtered as aircraft self-returns.
- An explicitly enabled static-room policy excludes previously confirmed free
  cells from occupied-surface support, including cells subsequently disputed.
  It retains direct hits and the original confirmation requirements. Historical
  free cells are **not** added to the current coverage numerator.
- Native `PX4_SIM_SPEED_FACTOR=0.5` slows simulator execution relative to wall
  time, retaining the 4 ms physics step and the existing PX4 timing bounds.

The broad surface-normal veto was rejected after it reduced coverage in all six
historical replays. It remains disabled in this flight. The narrower history
policy passed 126 chronological map checkpoints and 121 route audits: no final
coverage losses across six captures, a two-cell gain on the fixed 24 November
observations, zero ever-false-free cells, and no unsafe proposals. These replay
results remain separate from the new flight's worse coverage result.

The flight retains the 121-bearing, eleven-elevation inspection sensor, 24 route
sections, 3 m section limit, 0.50 m airframe sphere, 0.15 m tracking reserve,
0.65 m mapped envelope, clear-descent requirement, estimator noise, classification
thresholds, depth-edge guard, and fixed **1,788-cell** reference denominator.
The planner uses measured LiDAR and PX4 estimates from this flight; reference
geometry is used only for independent evaluation.

## Flight and map measurements

| Measure | Result |
| --- | ---: |
| Final confirmed coverage | **1,776/1,788 — 99.33%** |
| Remaining modeled-free cells | 12 blocked, 0 unknown |
| Peak checkpoint | 1,777/1,788 |
| Reference cells with free observations / ever confirmed | 1,788 / 1,787 |
| Occupied/outside cells ever classified free | **0** |
| Independently unsafe route proposals | **0** |
| Completed route sections / moving segments | 24 / 68 |
| Selected viewing goals / goals reached | 12 / 11 |
| Selected exploration / verification goals | 7 / 5 |
| Local detours / bounded verification follow-ups selected | 0 / 0 |
| Accepted mapping scans | 4,244 |
| Registered commanded distance | 45.868 m |
| Maximum path deviation | **0.081888 m**, limit 0.150 m |
| Minimum sampled clearance beyond airframe | **0.177626 m** |
| Minimum independent proposed-route clearance beyond airframe | 0.248137 m |
| Maximum scored LiDAR / PX4 position error | 0.035327 / 0.048130 m |
| Map-and-plan wall time, minimum / median / maximum | 9.904 / 18.223 / 21.429 s |
| Requested observation holds | All completed; maximum 5.2 s |
| GPS / LiDAR fusion | GPS not fused; continuous LiDAR fusion in scored windows |
| Original full flight score | **Passed; landed and disarmed** |

A viewing goal is a position selected to inspect space, rather than a separate
project milestone. Several bounded route sections can be needed to reach it.
One verification goal was replaced during transit; 12 selected goals therefore
do not imply 12 completed visits. The aircraft completed all 24 authorized
sections. No extra sections were added after seeing the coverage result.

The 4,244 accepted scans are fewer than the previous flight's 4,598. Execution
speed changes the simulated observation time accumulated during wall-clock
processing. The trajectory, channel prediction, history policy and execution
speed also differ, so this flight does not isolate which change caused the net
coverage loss. Lower map-and-plan wall times are a measured result of this run,
not proof of an algorithmic speedup or a command-to-motion latency measurement.

## Tracking improved in this run; the timing problem persists

Maximum path deviation was 0.081888 m, compared with 0.149470 m in the previous
flight. A separate audit of logged constant position targets, restricted to the
portions after recorded settling events, passes **25 windows totaling 367.544 s**
with maximum target deviation **0.056762 m**. Fourteen arrival-only windows are
kept separate. These logged windows are not a complete live-command trace and
do not change the original moving-segment score.

The full-flight IMU audit still finds **four airborne oversized raw packets**:
one 28 ms and three 24 ms intervals, exceeding the unchanged 20 ms EKF integration
upper bound. Associated internal vertical-velocity steps remain visible. Thus
half-speed execution **did not eliminate the timing defect**. Raw-packet
screening also does not certify every internal downsampled integration interval.
The upstream scheduling/delivery cause remains unresolved; no PX4 source,
controller gain or timing clamp was changed.

Evidence is preserved in `imu-history-half-speed-audit-2026-11-28/` and
`settled-hovers-history-half-speed-2026-11-28/` under `output/gazebo/`.

## What the verification visits actually accomplished

The interval below runs from a selection map to the first map at its goal. It
includes transit and holds, so added observations cannot all be attributed to
the goal hover.

| Selection map | Viewing goal, metres | Predicted / measured targets confirmed at arrival |
| --- | --- | ---: |
| 15 | `(8.25, 2.75, 1.25)` | 3 / 3 |
| 18 | `(9.25, 0.75, 0.75)` | 2 / 2 |
| 20 | `(7.75, 3.25, 1.25)` | Replaced before arrival |
| 21 | `(7.75, 3.25, 1.75)` | 1 / 1 |
| 22 | `(5.25, 5.25, 1.75)` | 2 / 1 |

The first three reached verification visits confirmed all six predicted targets.
Those six remain confirmed in the final map. The last visit confirmed `(11,7,1)`
but left `(8,2,1)` at **27 recent free scans**, below the unchanged requirement
of 30. Its free-to-hit ratio and separated-view condition already pass.

### A measured fragile view

Across 503 accepted scans between selection and arrival, `(8,2,1)` gains only
four free observations. Reconstructing the last handoff reproduces all five
saved classification/evidence fields exactly. The predicted channel is row −1,
column 11: **−15° elevation, −147° bearing**, at planning heading
0.745087 rad. It is present in **all 121 accepted scans** of that final handoff.
This failure therefore differs from the earlier aircraft-self-return problem.

Of those 121 channel rays, **109 end near the independently modeled platform
top** and are associated with its supported top patches. Twelve reach the south
wall. Only four supply useful free evidence to the target. The four already
cross its interior before the depth-edge guard; that guard removes none of them.
There are no grazing-candidate suppressions on this channel. A longer hold is
not established as a reliable solution to this geometry.

A read-only sensitivity audit of the original predictor makes the weak margin
concrete: moving the nominal view **1 cm in +Y**, **1 cm downward**, or changing
yaw **−0.25°** separately removes the predicted target view. These are examples
on the saved measured map, not validated uncertainty bounds or a complete
counterfactual flight. The evidence supports investigating stability of predicted
views under pose variation before claiming a completed confirmation.

The exact trace, channel-ray CSV and sensitivity report are preserved in
`output/gazebo/history-half-speed-missed-view-2026-11-28/`.

## Remaining cells and the last reset

| Cell | Free / hit scans | Recent free scans | Separated recent views |
| --- | ---: | ---: | --- |
| `(0,0,0)` | 297 / 1 | 0 | No |
| `(0,0,4)` | 376 / 31 | 0 | No |
| `(0,1,0)` | 41 / 2 | 0 | No |
| `(0,15,3)` | 1,161 / 37 | 8 | No |
| `(4,8,5)` | 674 / 6 | 4 | No |
| `(7,2,0)` | 242 / 2 | 14 | Yes |
| `(8,2,1)` | 124 / 2 | 27 | Yes |
| `(8,9,0)` | 902 / 2 | 20 | No |
| `(11,3,0)` | 5 / 2 | 0 | No |
| `(11,3,1)` | 36 / 3 | 14 | No |
| `(11,4,1)` | 30 / 5 | 0 | No |
| `(11,5,1)` | 213 / 15 | 30 | No |

Of the best flight's original three gaps, `(13,0,1)` and `(19,0,5)` are confirmed
in this flight's final map; `(11,3,0)` remains blocked. Additional disputes
outweigh those gains. The final 12-cell gap is **1.5 m³**; the best flight's gap
remains **0.375 m³**.

The last update drops one cell without gaining another: `(8,9,0)` acquires its
second hit and falls from 144 to 20 recent clear scans, losing separated recent
views. An exact replay identifies one −60°/180° ray ending at
`(4.479874, 4.520250, 0.051404)` m. It has no attributed normal or supported
patch. The trace is preserved in
`output/gazebo/history-half-speed-final-reset-2026-11-28/`. Its position alone
does not justify deleting the hit or weakening the classification thresholds.

## Integrity and reproduction

All **135 tests passed** before flight. All 25 map audits preserve zero
ever-false-free cells, including the occupied beam-cell regression `(3,10,4)`;
all 24 proposed routes pass mapped flight/descent and independent geometry and
remaining-budget audits. The 31 production source files match their preflight
hashes and archived bytes. The production ZIP SHA-256 is
`e8d9ac38de83f49310b20507db0b8958f6d1024be67481541e0113e870c0918f`.
An AST comparison verifies the classifier and flight-control rules against the
predictor-only baseline, allowing only the documented configuration plumbing
and surface-registration changes. Source hashes, raw recording sizes/hashes and
archive CRC checks are recorded in the run's `source-validation.json`.

The handoff prompt, original source/chat archive, previous flight source archive
and predictor-only archive retain their recorded hashes. Raw scans, truth poses,
ULog, requests, maps and original scores remain preserved. PX4 closed its ULog;
normal runner cleanup completed and no flight simulator process remained at
validation.

For a future reproduction, choose a fresh output directory:

```bash
PX4_PARAM_EKF2_EVP_NOISE=0.03 PX4_SIM_SPEED_FACTOR=0.5 \
  REGISTERED_LEGS=24 REGISTERED_FULL_ROUTE=1 REGISTERED_NEIGHBORING_TILES=1 \
  REGISTERED_REPAIR_GRAZING=1 REGISTERED_REPAIR_WALLS=1 \
  REGISTERED_RECONFIRM_CONFLICTS=1 REGISTERED_GLOBAL_VIEWS=1 \
  REGISTERED_EVER_FREE_SURFACES=1 bash gazebo/run_route.sh \
  output/gazebo/CHOOSE-A-FRESH-NAME \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

Reusable postflight tools include `analyze_registered_flight.py`,
`verification_outcomes.py`, `audit_imu_timing.py`, `audit_constant_hovers.py`,
`trace_registered_conflicts.py`, `trace_verification_view.py` and
`audit_view_sensitivity.py` under `gazebo/`.

## Next experiment

Prototype a verification-view stability check using the measured map and
calibrated channels, evaluating small position/attitude changes and measured
ray-clearance margins. Start with the fragile `(8,2,1)` prediction and compare
alternative viewing poses; do not hardcode reference-room target coordinates
into the live planner. Assess the uncertainty allowance against recorded pose
and tracking variation before selecting it as a policy.

Replay any candidate across the stopped beam-edge capture and successful
recordings, measuring both gained/lost predictions and whether useful routes
remain within the same mission and clearance budgets. Retain every classifier
threshold and all actual evidence requirements. Separately investigate the
oversized IMU deliveries under controlled load, since half speed has only
mitigated their occurrence in these captures. Another full flight should test a
specific validated change rather than merely repeat the same fragile view.
