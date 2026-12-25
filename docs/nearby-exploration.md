# Nearby waypoints before distant exploration goals

The optional planner changed nine proposals in 563 replay checkpoints.
Neither fresh flight used a substitute waypoint. Keep the option off
by default. Both attempts remain separate from the frozen [4/10
reference series](reference-series-01.md).

## When the first waypoint changes

An initial comparison across 20 recordings found 92 decisions that
started a new exploration goal beyond the current section. A nearby
view can look attractive in isolation, especially when the direct
route already passes through the same area. The planner therefore
compares **distinct frontier cells across the whole proposed trip**.

For a new exploration goal requiring more than two conservative
sections, the planner finds the highest-gain unvisited viewpoint
reachable in one section. It excludes negative-height rewards and
requires at least half the predicted visibility of the final goal.
The first section includes the connector to the grid. A separate
search checks the onward route using the remaining budget. Both legs
require a confirmed swept envelope and descent column.

The forecast uses the recorded LiDAR model at the first endpoint and
subsequent section endpoints, reserving a grid step per future section.
It counts each predicted cell once and divides by a cost estimate of
six seconds per meter plus four seconds per section. This estimate
excludes mapping pauses and future map changes. The alternative must
increase both the distinct cell count and the estimated rate. It may
add at most one section per decision and must fit the original mission
budget. The distant goal stays active and is revalidated on the next
map. Retained goals and verification stops are excluded.

## Replay results

All 563 snapshots from 25 recordings passed the existing replay checks.
The set includes 91 historical, 230 frozen reference and 242 RAM-backed
snapshots. There were 543 proposed routes, minimum extra clearance
0.245 m and zero false-free cells. The separate audit reconstructed the
two paths for each changed decision, checked their clearance and
recomputed the visibility and section counts.

| Recording | Decision | Direct predicted cells | Via nearby waypoint |
|---|---:|---:|---:|
| Buffered 4104 | 9 | 10 | 17 |
| Control 4103 | 12 | 10 | 13 |
| Control 4107 | 8 | 16 | 19 |
| Reference 4102 | 1 | 37 | 38 |
| Reference 4103 | 12 | 11 | 22 |
| Reference 4105 | 1 | 36 | 37 |
| Reference 4105 | 8 | 15 | 22 |
| Reference 4106 | 10 | 17 | 18 |
| Verification view 4103 | 8 | 14 | 24 |

Summing independent comparisons gives 44 additional predicted
observations, 10 m more travel and five more sections. Restricting the
forecasts to reference-free cells after selection gives a net increase
of 37 observations. These are neither measured confirmations nor a
single mission's gain. On verification view 4103 at decision 8, the
route length increased from 13.50 to 17.50 m and the conservative
section count from six to seven. Only the original scans are available.

## Fresh PX4/Gazebo attempts

Both flights used above-floor planning, buffered mapping and temporary
logs in RAM. Only the nearby waypoint experiment was enabled. Both
landed and disarmed with GPS unfused, continuous LiDAR, no false-free
cells and no unsafe proposals. Neither qualified.

| Metric | 4103 | 4105 |
|---|---:|---:|
| Completed sections | 24 | 22 |
| Current confirmed / 1,788 | 1,770 (98.99%) | 1,758 (98.32%) |
| Blocked / unknown | 13 / 5 | 26 / 4 |
| Minimum extra clearance | 0.234 m | 0.236 m |
| Maximum path error | 0.031 m | 0.021 m |
| Matched pose sends | 12,091 / 12,091 | 10,680 / 10,680 |
| Median mapping and planning pause | 7.60 s | 7.22 s |
| Commanded distance | 50.83 m | 39.83 m |

Seed 4103 passed every check except the 1,771-cell floor. At decision
9 the nearby forecast increased from 35 to 40 cells, but travel
increased from 6.50 to 8.50 m and estimated gain fell from 0.686 to
0.597 cells per second. At decision 13 the local view predicted four
cells against twelve at the endpoint and would add two sections.

Seed 4105 at decision 13 predicted three local cells against eleven at
the endpoint. It failed the half-gain screen even though the full
route forecast improved from 12 to 16. A useful next replay is to
isolate that screen's effect while keeping travel, rate, section,
clearance and timing checks fixed.

The 4105 controller rejected entry to section 23 when its native
confirmation was 100.233 wall ms old against a 100 ms limit. The clock
transport returned to warmup later, at a receipt age of 139.741 ms.
The LAND API completed 44.102 ms after rejection. The encompassing
native receipt gap was 145.317 ms. Gazebo advanced 15 ticks over
137.754 wall ms, with a longest tick of 17.166 ms. This rules out a
single long Gazebo tick in that interval but does not identify the
cause. The independent clock and pose report failed its prerequisite
for a qualified lifecycle. All pose sends matched. Preserve the timing
limit and investigate the confirmation gap separately.

## Reproduction

Local evidence is under `output/gazebo/local-exploration-audit/`.
Use an unused replay directory. From the repository root in WSL run

```bash
python3 -m gazebo.check_floor_junction --above-floor --buffered --nearby \
  NEW_REPLAY_DIRECTORY \
  output/gazebo/fast-mapping-audit-2026-12-09/_fast_mapping_geometry.cpython-312-x86_64-linux-gnu.so
python3 -m gazebo.audit_nearby_exploration NEW_REPLAY_DIRECTORY
python3 -m gazebo.inspect_clock_gap output/gazebo/local-exploration-audit/ram-4105/flight
```

The audit prints one JSON record per substitution. It also accepts a
captured flight directory. For a new simulation use the same flags and
`--junction-replays NEW_REPLAY_DIRECTORY` with the qualified motion,
heading, simulator and map inputs to `gazebo.capture_floor_junction`.
The experimental flags are mutually exclusive. Regenerate matching
replays for earlier options because the replay checker changed.
