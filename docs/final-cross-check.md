# Final verification from a second angle

The [4104 placement comparison](series-03-placement.md) reached 1,779
confirmed cells but ran out of useful routes after 23 sections. At
checkpoint 22 a distant conflict was 6.502 m away and needed 697 more
free scans. The local conflict needed three. By checkpoint 23 the distant
view was outside the remaining budget. The final 47.6 s hold resolved
the remaining reachable conflict at (13, 0, 3), which had 37 prior
return scans. A long hold can accumulate many observations from nearly
the same direction.

## Simulator option

`--cross-check` includes the calibrated corner mapper and retained
shortcut planner. It acts only with one section left and an ordinary
planner result of `no_frontier_within_budget`. The previous conflict
goal must have been reached, its verification plan must have required
at least 30 free scans, and the target must have moved from blocked
to free after at least two recorded return scans.

The candidate searches unvisited stops at least 0.5 m from the current
position with a change in sight angle of at least 30 degrees. The refined
LiDAR model must predict a view of the target. The planner excludes the
cells under review from the travel and descent envelope. It favors more
visible targets and then shorter travel. The prediction never changes
occupancy. If no qualifying view exists the original stop remains.

## Archived evidence

The replay covered 1,229 checkpoints from 55 recordings. All 1,188
proposals passed independent checks, with 0.234 m minimum extra
clearance and no false-free cells. The 950 prior checkpoints were
compared with the calibrated replay and the 279 additional checkpoints
with their original captures. Free, blocked and ever-free cells, scan
history and reconfirmation data matched throughout.

Only the 4104 placement comparison changed path. At checkpoint 24,
the extra route to (7.25, 1.75, 1.75) m measured 1.501 m including the
connector, changed the sight angle by 30.96 degrees and provided
0.250 m extra clearance. The recording ends before the proposed
flight section. It cannot establish the resulting map or a pass.

## New comparisons

Both used Gazebo CPUs 1 and 2, landed and disarmed with no GPS fusion,
false-free cells or unsafe proposals. Neither triggered the fallback.

| Seed | Sections | Confirmed | Outcome |
|---|---:|---:|---|
| 4104 | 3 | 1,485 | Clock transport returned to warmup |
| 4107 | 24 | 1,682 | 46 blocked reference cells and 60 unknown |

On 4104 a 130.60 ms clock receipt gap included a 104.20 ms Gazebo
step. CPU 1 counters remained unchanged for 94.08 ms. Excluding CPU 0
alone does not eliminate clock interruptions.

On 4107, checkpoint 14 selected a 14.002 m route toward 12 predicted
targets with 11 sections left. A stop at (1.25, 3.75, 2.25) m offered
nine predicted targets within 2.502 m. Eight were reference cells
still unknown at landing. The onward path on that map was 15.5 m.
Both legs passed the mapped envelope check with at least 0.249 m
extra geometric clearance. The combined distance fit the 27.502 m
budget but added 4 m of travel. Test this tradeoff against other
recordings before changing early exploration.

## Reproduction

Use a new output directory with the recorded inputs from the repository root.

```bash
root=output/gazebo
python3 -m gazebo.check_floor_junction --above-floor --buffered --cross-check \
  "$root/cross-check-replay-new" "$root"/fast-mapping-audit-2026-12-09/_fast_mapping_geometry.*.so
python3 -m gazebo.inspect_clock_gap "$root/cross-check-audit/coverage-4104/flight"
python3 -m gazebo.inspect_cpu_placement "$root/cross-check-audit/coverage-4104/flight"
python3 -m gazebo.report_repeatability "$root/reference-series-03"
```

For simulation use matching replay evidence with `--junction-replays`,
the same planner flags and the qualified motion inputs for the chosen
CPU placement. The checker source changed, so earlier replay hashes
remain tied to their original revision.
