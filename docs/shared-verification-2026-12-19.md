# Completing 24 sections with clock supervision

The December 19 PX4/Gazebo flight completed all 24 sections and landed
with 1,757 of 1,788 reference cells confirmed free (98.27%). The final
coverage requirement was the only failed qualification check. The earlier
22-section flight remains the best result under current clock checks with
1,765 cells (98.71%).

## What changed

The optional planner looks for a second viewpoint when the existing
planner proposes a short local verification stop. A replacement must
retain every original target, add at least one more and improve estimated
confirmations per second, including travel. All targets must fit the
same four-second hold. The route must fit one section, leave a clear
descent and preserve a feasible return to any suspended goal.

Predicted visibility only affects route selection. Map classification
still requires measured evidence. The historical planner stays available
unchanged. The simulation used the same PX4 binary staged in Linux shared
memory as the 22-section flight. Neither run establishes that staging the
binary resolved the [earlier timing issue](dual-supervisor-coverage-2026-12-19.md).

## Evidence

The candidate passed 339 tests. Six recorded flights supplied 114 map
checkpoints and 111 route proposals. Five proposals combined targets.
All proposals passed the envelope and budget checks, with minimum extra
clearance of 0.245 m. Replays use previously captured scans and cannot
measure coverage on a changed route.

The clean and injected diagnostic-loss motion trials both passed the
motion, clock, landing brake and heading checks before the coverage flight.

| Coverage flight measurement | Result |
|---|---:|
| Sections / movement segments | 24 / 62 |
| Registered travel | 47.83 m |
| LiDAR scans | 3,880 |
| Matched pose updates | 12,210 of 12,210 |
| IMU samples through estimator input | 199,754 of 199,754 |
| False-free cells / unsafe proposals | 0 / 0 |
| Minimum extra clearance / descent clearance | 0.236 m / 0.252 m |
| Maximum path error | 0.023 m |
| Median mapping and planning pause | 12.50 wall seconds |
| Remaining blocked / unknown reference cells | 19 / 12 |

At checkpoints 2 and 15 the planner selected two targets instead of one.
Both pairs were confirmed on the next map and remained confirmed at
landing. The vehicle landed and disarmed with GPS unfused. Median planning
time was 1.92 seconds longer than on the 22-section run.

## Reproduction and next experiment

Use `--shared-verification` with `gazebo.check_rear_seam` and the standard
five replay recordings. Run the December 19 22-section recording as a
supplementary replay. The coverage preflight requires exactly the standard
91 checkpoints and the matching source manifest. Pass
`--rear-seam --shared-verification` to `gazebo/capture_clocked_coverage.py`
with the replay, native mapper and qualified motion evidence. The run
used dual supervision, the native clock reader, raw logger polling and
deferred full collection. Generated recordings are excluded from Git.

The planner spent sections 20–24 reaching a single exploration goal
12.5 m away. The map gained 34 confirmed cells over those sections.
Across the flight 1,770 distinct cells were confirmed at some point.
Thirteen lost confirmation by landing. Even retaining all of them
would leave one more cell to find. The next replay should compare
earlier visits to the last exploration area and opportunities to
recheck disputed cells before leaving them behind.
