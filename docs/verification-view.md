# Equal-distance verification viewpoints

The optional planner changed four decisions in chronological replay.
It left all eight eligible detours unchanged on two fresh PX4/Gazebo
flights. One flight qualified. Neither establishes a coverage gain
from changing a verification viewpoint. Keep this option disabled by
default and preserve the [reference series](reference-series-01.md) at 4/10.

## Decision rule

The [previous analysis](verification-access.md) found little benefit
in adding separate verification and observation stops. Instead, the
planner tests alternatives when a scheduled verification stop has a
saved exploration goal to resume. It keeps the original proposal unless
the new endpoint meets every condition below.

- Reach it in the same section with equal approach distance, including
  the connector. Keep the original verification targets so the hold
  estimator receives the same inputs.
- Preserve every stable conflict view at the old endpoint, including
  incidental views. Use the existing quick screen and full refinement.
- Retain every predicted nonnegative frontier cell visible at the old
  endpoint and add at least one. Use the current calibrated LiDAR model.
- Preserve the saved goal and reach it with no increase in route
  distance after reserving a section. Require swept clearance and
  confirmed descent along both routes. Exclude previously visited goals.

Among valid alternatives, choose the most additional frontier cells,
breaking ties by total travel. Predictions never change map evidence.
An equal distance does not guarantee equal elapsed time or identical
observations. The planner records the replaced goal, original distance,
both onward distances and predicted extra cells on each substitution.

## Replay

All 513 checkpoints passed the existing map and proposal checks across
23 recordings. These cover 91 historical, 230 reference and 192
RAM-backed checkpoints. Of 495 proposed routes, none violated the
clearance or budget checks. Minimum extra clearance was 0.245 m. No
false-free cells were recorded. Both legs of each replacement were
independently reconstructed and checked against the reference geometry.

| Recording | Checkpoint | Extra predicted cells | Of those, reference-free | Onward distance before / after |
|---|---:|---:|---:|---:|
| Control 4103 | 13 | 3 | 3 | 12.50 / 12.50 m |
| Review 4107 | 10 | 1 | 1 | 4.50 / 3.50 m |
| Reference 4108 | 3 | 4 | 4 | 4.50 / 3.50 m |
| Reference 4110 | 4 | 12 | 11 | 1.50 / 0.50 m |

On control 4103, the proposal moved from (1.75, 2.75, 1.75) m to
(2.75, 1.75, 1.75) m. Both approaches were 1.50 m with a 6.4 s
hold for (0, 0, 5). Two of the additional predicted cells, (8, 2, 0)
and (11, 0, 0), remained unknown on the recorded route. Replay used
the original scans and cannot establish what a different route would
have confirmed.

## Fresh flights

These single attempts used the same RAM-backed setup, above-floor
planning and buffered mapping. Verification view was enabled and late
review disabled. Both completed 24 sections, landed and disarmed with
GPS unfused, and passed lifecycle, clock and pose, and descent checks.
Both had continuous LiDAR, zero false-free cells and zero unsafe proposals.

| Metric | 4103 | 4110 |
|---|---:|---:|
| Qualification | Failed coverage | Passed all five checks |
| Current confirmed / 1,788 | 1,718 (96.09%) | 1,772 (99.11%) |
| Blocked / unknown | 36 / 34 | 15 / 1 |
| Minimum extra clearance | 0.228 m | 0.236 m |
| Maximum path error | 0.032 m | 0.017 m |
| Matched pose sends | 11,490 / 11,490 | 10,380 / 10,380 |
| Commanded distance | 45.83 m | 38.34 m |
| Median mapping and planning pause | 7.66 s | 6.96 s |
| Scheduled verification detours | 3 | 5 |
| Equal-length alternatives | 37 | 34 |
| Preserved all stable conflict views | 1 | 3 |
| Also retained and expanded frontier views | 0 | 0 |

The new 4103 flight finished 53 cells short of the threshold. At
checkpoint 8 a 13.50 m route predicted 12 frontiers. A one-section
search on the same map found ten at 2.50 m. At checkpoint 23 a 5.00 m
exploration route predicted ten cells, five still unknown at landing.
The planner selected a three-target verification and then a follow-up.
The late alternative alone cannot account for the shortfall.

The next comparison should test earlier exploration choices across
both passing and failing flights. Compare the best one-section view
with a distant goal using predicted gain, travel and sections needed
to resume. Keep reference cells out of the selection rule.

## Reproduction

Local evidence is under `output/gazebo/verification-view-audit/`.
The replay is in `full/` and the two attempts in `ram-4103/` and
`ram-4110/`. Use an unused directory when regenerating. In WSL run

```bash
python3 -m gazebo.check_floor_junction --above-floor --buffered --verification-view \
  NEW_REPLAY_DIRECTORY \
  output/gazebo/fast-mapping-audit-2026-12-09/_fast_mapping_geometry.cpython-312-x86_64-linux-gnu.so
```

Use the same flags with `python3 -m gazebo.capture_floor_junction`,
the usual qualified motion and mapping inputs, and
`--junction-replays NEW_REPLAY_DIRECTORY`. The option requires
`--above-floor` and cannot be combined with `--late-review`. The
replay checker changed, so earlier source manifests remain historical.
Regenerate a matching replay for other configurations before new flights.
