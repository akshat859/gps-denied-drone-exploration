# Combined verification and capped early detours — 28 November 2026

This continues the [view-stability experiment](view-stability-2026-11-28.md).
The candidate now removes the recorded combined-pose failure before ranking
verification routes, and can take one bounded verification detour while an
exploration goal is retained. It preserves that original goal, reserves a whole
route section for the detour, and remembers the per-goal cap after resuming.

The fresh flight is **rejected**: its original score failed the 0.150 m minimum
clearance requirement. Final coverage is **1,763/1,788 (98.60%)**, thirteen cells
below the preceding passing flight and twenty-two below the best. A separate
hover audit also finds inadequate clearance. All selected verification targets
were confirmed, but the overall coverage and flight acceptance requirements
were not met. The candidate is **not promoted** and remains off by default.

The best passing flight remains **1,785/1,788 (99.83%)**; the preceding passing
trial remains **1,776/1,788 (99.33%)**. The fixed denominator is 1,788 modeled-free
0.5 m cells, or 223.5 m³. Stage 3 remains in progress. The original handoff
prompt is unchanged. Resolve the timing/clearance problem before another flight.

## Candidate behavior

`drone_inspection/verification_views.py` retains the calibrated rays and measured
channel mask. The cheap thirteen-pose screen supplies an upper bound on useful
targets. A potential winning verification pose is then checked over all **729
combined samples**: 27 position combinations and 27 roll/pitch/yaw combinations.
The offsets remain ±0.05 m per position component and ±0.25° per attitude
component. Sensor tilt rotates both its ray and its physical mounting offset.
These are finite sample checks, not a guarantee over every continuous pose.

The planner recomputes the original confirmation-rate score using only the
surviving targets before accepting a candidate as its best view. It also applies
the full check when retaining a verification goal, selecting a detour or
follow-up, and preparing the final target list. The score used here is monotone
under adding targets: its original hold choices remain available and receive
at least as much confirmation/progress value. The shortlist optimization
requires that property and asserts that refinement never raises its upper
bound. Cached results are invalidated when the free map changes.

The optional early-detour policy considers newly disputed cells that were free
in the preceding map while an exploration goal is retained. It requires a
positive predicted confirmation rate, a complete local route within one
section, and a safe onward route after reserving a whole section. It stores the
original exploration goal and targets in `survey_resume` and records the
interrupted goal in `survey_exploration_detours`.

Only one early detour is allowed per exploration-goal coordinate. The history
survives resumption and no-route outcomes. Nested detours are prohibited.
Arrival resumes exploration even when no target was confirmed. Loss of a useful
view, blocked descent or insufficient onward budget also releases the detour
and rechecks the original goal. Reaching the original goal or changing evidence
still permits the normal planner to reassess what remains useful.

Mapping/classification evidence rules are unchanged: three-scan base
classification, thirty recent free scans for repeated conflicts, 0.5 m separated
views, ten-to-one free-to-hit ratio, provisional/firm histories, surface repair
and depth-edge protection. The 0.50 m airframe radius, 0.15 m tracking reserve,
0.65 m mapped envelope, descent requirement, 3 m section limit, 24-section mission
budget and existing PX4 tracking/freshness checks are retained.

## Focused results before full replay

All **144 tests pass**. The new tests cover the exact recorded combined-pose
failure, cache invalidation, shortlist selection against exhaustive refinement,
failed-hold resumption, cap persistence, no-route outcomes, cancellation,
positive confirmation requirements and whole-section reservation. Existing
planner and mapping regressions continue to pass.

At latest-flight checkpoint ten, the combined policy changes the failed generic
three-target view to an unflown **`(2.75, 1.25, 1.75)` m** view. Its complete
**2.003706 m** local route fits one section and retains all three targets:
`(0,0,5)`, `(7,2,0)` and `(8,2,1)`. The unchanged evidence model estimates sixteen
additional free scans and a four-second hold. Independent local clearance is
**0.248976 m** beyond the airframe; the suspended exploration goal has an onward
route with **0.25 m** clearance after a whole-section reservation. All three
predicted targets pass the full combined check. No observation was added to
the recording, and no measured coverage gain is established by this proposal.

At checkpoint 22, the fragile late goal is replaced with the previously checked
`(5.25, 5.75, 1.75)` m view for `(11,7,1)`. The fixed-map state checks show the
early detour resumes exploration without inventing confirmations, preserves its
per-goal cap, and releases an unviewable detour.

## Configuration and validation

The feature is **off by default**. The opt-in runner setting is
`REGISTERED_STABLE_VERIFICATION=1`; it requires full-route global view planning
and conflict reconfirmation. Invalid combinations are rejected before connecting
to MAVLink. Replay overrides require a separate output map directory.

The seven-capture validator checks both independent proposals from the actual
prior survey state and a chronological replay retaining the candidate's own
survey state over fixed recorded observations. It compares `free`, `blocked`,
`ever_free`, `scan_history` and `reconfirmation` exactly with each validated
baseline map; audits every proposed route; independently rechecks the selected
target's 729 poses; and checks the exploration-detour cap. These replay routes
are proposals over old observations, not counterfactual flown trajectories.

An AST comparison permits only configuration plumbing in the flight controller
and planning changes in the mapper's route-selection function. Classifier,
registration, constants and other production modules match the last flight's
archive. Old recordings, source ZIPs and chat archive remain in place.

The complete replay in
`output/gazebo/combined-verification-2026-11-28/seven-capture-replay/` passed
**151 checkpoints and 144 candidate routes** in each of the independent and
chronological checks, with zero ever-false-free cells and no unsafe routes.
All five classification/evidence fields match every baseline map exactly.
Minimum independent proposed clearance is **0.244140 m** beyond the airframe.
All source hashes remain fixed through validation.

The candidate rejects one previously proposed last-section route at checkpoint
24 of the latest recording, leaving 144 routes versus 145 baseline proposals.
It reports `no_frontier_within_budget` under the stronger view requirement.
The original visit did not confirm its intended `(8,2,1)` target. This rejection
is retained rather than filling the section with a fragile predicted view.
The existing full-flight score still requires all requested sections to complete
and is not relaxed for this policy.

## Fresh flight

`output/gazebo/lidar-east-wall-combined-verification-2026-11-28/` is the fresh
same-flight mapping/planning trial. It retains native half-speed execution,
the validated free-history surface exclusion, and the 24-section mission budget,
and explicitly enables `REGISTERED_STABLE_VERIFICATION=1`. The rejected broad
surface-normal veto stays disabled. The 32 production files and exact
configuration were archived before the first map and planner-selected movement.
Production ZIP SHA-256:
`78d0f67808cc0dc6def0370f447dcf0c3849c9402ebfdd5195aa7e9e36cfa461`.

Independent checks of complete live maps, combined target views, detour caps,
route/descent safety and budgets are preserved in
`output/gazebo/combined-verification-live-audit-2026-11-28.jsonl`. All 25 maps
and 24 proposed routes pass these independent proposal checks. This does not
establish adequate clearance along the aircraft's actual motion: the separate
recorded-flight score below fails. PX4 landed and disarmed, closed its ULog,
and the runner completed cleanup before returning its failed score.

## Completed flight measurements

| Measure | Result |
| --- | ---: |
| Original full flight score / accepted trial | **Failed / rejected** |
| Final currently confirmed cells | **1,763/1,788 — 98.60%** |
| Confirmed / reference volume | 220.375 / 223.5 m³ |
| Remaining modeled-free cells | 25 blocked, 0 unknown |
| Peak checkpoint | 1,763 |
| Cells with free observations / ever confirmed | 1,788 / 1,783 |
| Occupied/outside cells ever classified free | **0** |
| Independently unsafe route proposals | **0** |
| Completed sections / moving segments | 24 / 68 |
| Viewing goals reached | 11/11: six exploration, five verification |
| Early exploration detours | Three, each on a different retained goal |
| Accepted mapping scans | 4,301 |
| Registered commanded distance | 47.853 m |
| Maximum scored moving-segment path deviation | 0.102037 m, limit 0.150 m |
| Minimum scored moving-segment extra airframe clearance | **0.135242 m, required 0.150 m** |
| Minimum independent proposed-route extra clearance | 0.245050 m |
| Maximum scored LiDAR / PX4 position error | 0.034158 / 0.067998 m |
| Map-and-plan wall time, minimum / median / maximum | 12.397 / 18.156 / 21.101 s |
| Requested observation holds | All completed; maximum five seconds |
| GPS / external-position fusion | GPS not fused; continuous LiDAR fusion in scored windows |
| Final aircraft state | Landed and disarmed |

The final update gains four cells and loses none. The primary coverage metric
remains the final current map; 1,788 observed cells and the 1,783-cell temporal
union do not substitute for it. The final gap is **3.125 m³**. The best passing
flight's gap remains **0.375 m³**.

## Verification predictions and the full mission result

| Selection map | Early detour? | Predicted / confirmed targets at arrival |
| --- | --- | ---: |
| 3 | Yes | 1 / 1 |
| 8 | Yes | 1 / 1 |
| 15 | No | 2 / 2 |
| 17 | Yes | 2 / 2 |
| 24 | No | 3 / 3 |

All nine selected target instances were confirmed at arrival, representing eight
unique cells, and all eight remain free in the final map. Arrival intervals
include transit and holds, so the result is not attributed solely to hovering.
The third early detour rechecks `(19,0,5)`, already confirmed during the earlier
normal visit and subsequently reblocked. Each early detour resumes its original
exploration goal; no goal receives a second early detour.

The older missed target `(8,2,1)` is finally free in this flight. It was inspected
through the new exploration trajectory, rather than by flying the exact earlier
checkpoint-ten proposal from the preceding recording. The original best's
`(13,0,1)` and `(19,0,5)` gaps are also free; `(11,3,0)` remains blocked.

The final 25 gaps comprise twelve cells above the platform, eleven in the narrow
platform/partition region, and two near the partition's north/ceiling boundaries.
Several lack thirty recent free scans or separated recent views; some also lack
the ten-to-one free-to-hit ratio. `remaining-conflicts.json` and
`remaining-history.json` preserve their exact evidence, including firm and
provisional histories. Thresholds were not reduced.

The flight reaches its last exploration goal only near the end of the section
budget. Unknown reference cells first reach zero at map 24. Three early detours
consume sections and change later sensing and route choices. Their successful
target confirmations do not establish an overall mission benefit: current
coverage is worse than both preceding baselines. A single changed trajectory
cannot isolate the coverage loss among altered route choice, observation
exposure, late evidence resets and estimator disturbances.

## The failed motion segment and timing sequence

Only **handoff 21, segment 3** fails its original moving-segment score. This is
the nominally level, 1.5 m southward leg ending at `(2.75, 4.25, 0.75)` m.
The independently scored planned leg has 0.236852 m minimum extra clearance.
Actual extra clearance falls to **0.135242 m**, a **0.014758 m shortfall** from
the unchanged requirement. The simulated model center reaches world height
0.635242 m, leaving that clearance after the 0.50 m airframe sphere is applied.
Its maximum path deviation is 0.102037 m, so passing the path-deviation limit
does not imply the stricter clearance check passes at this low height.

At **776.236 s**, the IMU reports a **36 ms** integration interval. An internal
vertical-velocity step of **−0.146986 m/s** appears in the delayed estimator
publication **152 ms later**. The PX4 height estimate initially rises while
commanded height stays nearly constant; thrust magnitude then decreases and the
recorded aircraft descends. Minimum clearance occurs at **777.740 s**, 1.504 s
after the oversized packet. No estimator reset counter changes occur in the
reconstructed window.

This sequence is consistent with the previously source-audited integration-time
clamp mechanism. It is not a complete EKF replay or an isolated causal experiment;
fusion and control terms have not been separated here. The underlying oversized
IMU delivery/scheduling cause remains unresolved. No PX4 source, estimator gain,
timing clamp or safety threshold was changed.

![Actual clearance excursion and estimator response](../output/gazebo/tracking-combined-clearance-2026-11-28/clearance-failure.png)

The exact CSV topics, tracking and clearance plots, and compact failure facts
are in `output/gazebo/tracking-combined-clearance-2026-11-28/`. The original
tracking auditor runs against a temporary Linux-local ULog copy for efficient
reading; recording bytes remain unchanged.

## Additional hover-clearance finding

The raw-packet audit finds **six oversized airborne intervals**, with maximum
36 ms. Half-speed execution therefore continues to show the timing defect.

The constant-target position audit scores 26 settled windows totaling 370.872 s.
Maximum settled target deviation is **0.130857 m**, below its 0.150 m position
limit. A separate geometry audit of those same windows finds one failing hover
clearance window: **0.105997 m** minimum extra clearance at **678.164 s**, while
holding near `(7.25, 4.25, 0.75)` m. Another 36 ms packet at 676.668 s precedes
that minimum by 1.496 s. These are additional independent findings; the original
flight score remains the recorded failure from the moving segment.

The hover position result is not presented as a clearance pass. The audit is
limited to identified logged constant-target windows after recorded settling;
it does not certify every instant of the full mission. Results are preserved in
`settled-hovers-combined-verification-2026-11-28/constant-hovers.json` and
`clearance.json`, and `imu-combined-verification-audit-2026-11-28/`, under
`output/gazebo/`.

## Integrity, decision and next task

`completion-validation.json` in the new run separates **passed integrity checks**
from the **failed original flight score**. All 32 production files match their
preflight hashes and ZIP bytes; archived source passes CRC validation. Original
recordings, ULog, maps, scores, older source archives and private chat archive
remain preserved. The handoff prompt retains its original hash. No flight
simulator processes remain after normal cleanup.

The combined predictor and capped detour implementation remain available behind
the explicit default-off experiment flag. They are **not promoted as an improved
coverage policy**, and this rejected flight cannot replace the best passing
record. The next task is a controlled timing/clearance investigation using the
two captured 36 ms cases, followed by an unarmed or isolated estimator replay
test. Demonstrate adequate clearance during both holds and motion before another
coverage flight. Do not remove the integration-time clamp, lower the clearance
requirement, enlarge the mission budget, or relax classification to turn this
result into a pass. Remaining mapping and route-efficiency work follows that
clearance issue.
