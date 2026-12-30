# Stage 4 reference-layout repeatability

**Four of ten flights qualified.** The configuration did not meet the
ten-of-ten requirement. Seven completed all 24 sections, five reached the
coverage floor, and four did both. The original qualifying flight is
excluded from these counts.

## Trial design

The runner declared seeds 4101 through 4110 before the first launch.
Each seed was passed once to the Gazebo server in ascending order. The
series used the [qualifying configuration](route-cost-2026-12-20.md),
the same reference layout and the same independently scored 1,788 cells.
The flight software, PX4 build and acceptance thresholds stayed fixed.
Changing the simulator seed does not control host scheduling.

A pass requires 24 completed sections, at least 1,771 confirmed free cells
and successful lifecycle, clock, pose and descent checks. No failed run was
replaced. These results describe one simulated layout and ten trials.
They do not establish a general mission reliability rate.

| Seed | Sections | Confirmed cells | Coverage | Median planning pause (s) | Outcome |
|---|---:|---:|---:|---:|---|
| 4101 | 24 | 1,771 | 99.05% | 27.08 | Pass |
| 4102 | 24 | 1,774 | 99.22% | 12.04 | Pass |
| 4103 | 24 | 1,734 | 96.98% | 11.45 | 37 cells short |
| 4104 | 23 | 1,773 | 99.16% | 10.34 | No reachable frontier within budget |
| 4105 | 9 | 1,600 | 89.49% | 10.60 | Start clearance lost |
| 4106 | 24 | 1,769 | 98.94% | 10.15 | 2 cells short |
| 4107 | 24 | 1,766 | 98.77% | 10.26 | 5 cells short |
| 4108 | 20 | 1,749 | 97.82% | 10.50 | Start clearance lost |
| 4109 | 24 | 1,773 | 99.16% | 10.30 | Pass |
| 4110 | 24 | 1,774 | 99.22% | 10.03 | Pass |

All ten flights passed the lifecycle, independent clock and pose, and
physical descent checks. All landed and disarmed with GPS unfused.
Across 220 completed sections, minimum extra clearance was 0.216 m
and maximum path error was 0.034 m. There were no false-free cells
or unsafe proposals.

## Reading the score

The denominator is the ten seeds in the original plan. A later success
on a seed leaves that seed's original result intact. There is no
ten-seed result for the latest planner. To measure it, freeze one
configuration and score a fresh series in a separate directory with
each planned seed counted once.

Run `python3 -m gazebo.report_repeatability` from the repository root
with the local archives present. The report checks each recorded launch
against the attempt seed, re-evaluates the qualification summary and
compares it with the saved result. Missing planned evidence stops the
report. The separate inventory includes scored attempts under
`output/gazebo/*-audit/` and can grow as new experiments are archived.

At the distant-first checkpoint that inventory contained 32 attempts
over seven distinct seeds. Seven qualified. Eight completed the route
but missed only the cell minimum. Seven ran out of reachable frontiers,
one lost starting clearance and nine had other failures. The attempts
used different planners, timing settings and sampling configurations,
and repeatedly targeted difficult seeds. Their combined count cannot
estimate the pass rate of any single configuration.

## Repeated clearance loss

At checkpoint 10 of seed 4105 and checkpoint 21 of seed 4108, the
vehicle was near (5.75, 5.75, 0.75) m. In both maps, voxel (12, 10, 0)
was the only blocked cell inside the required starting envelope. There
were no unknown cells in that envelope. The planner stopped correctly.

| Seed | Return count before and after | Free scans after | Confirmations after latest hit |
|---|---:|---:|---:|
| 4105 | 1 → 2 | 770 | 13 |
| 4108 | 0 → 1 | 909 | 1 |

The next investigation should replay the two transitions and trace the
individual returns to their scan times, sensor poses and neighboring beams.
The counts alone cannot distinguish a mapping artifact from a real obstacle.
Keep the clearance and confirmation rules intact. Use all ten recordings
for regression checks before testing any revised configuration on fresh runs.

## Local reproduction

Run `python3 -m gazebo.repeat_coverage` from the repository root in the
configured Ubuntu WSL environment. It requires the local baseline manifest,
approved motion evidence, replay files, simulator models and binaries described
in the qualifying report. These generated inputs are excluded from Git.

The runner writes the plan under `output/gazebo/reference-series-01/`.
Each seed directory contains the launch record, capture, independent score
and result. Completed slots are skipped on restart. An interrupted slot
without a result requires inspection before resuming. Keep the original
series intact and use a separate directory for subsequent experiments.
