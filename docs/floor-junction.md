# Wall–floor junction experiment

Two flights in [reference series 01](reference-series-01.md) stopped at
nearly the same location when voxel (12, 10, 0) became disputed. The
baseline mapper reproduced both original maps from archived scans and
pose estimates. Each transition involved one new return from the same
channel at −96° bearing and −45° elevation.

| Seed | Checkpoint | Scan time (s) | Distance to wall plane (mm) | Height above floor (mm) |
|---|---:|---:|---:|---:|
| 4105 | 10 | 323.536 | 13.0 | 14.6 |
| 4108 | 21 | 665.336 | 11.8 | 16.2 |

The endpoints were within the existing 30 mm tolerance of two faces.
The original mapper left the match unresolved. The candidate tests for
three continuous wall points on one side and floor support on the other
side and below. Both exact face tiles must have sufficient prior evidence
from the sensor side. Existing normals and successful associations take
precedence. A match assigns the return to the wall tile. The classifier
still decides which cells are free.

## Recorded evidence

Across ten reference flights and five historical regressions, all 321
checkpoints passed the offline checks. The 311 proposals had minimum
extra clearance of 0.245 m and no false-free cells appeared. Of the 230
reference checkpoints, 100 changed their blocked-cell lists. Only the
two stopped checkpoints changed their free sets and proposed paths.
Each recovered one free cell and proposed a route with about 0.25 m of
extra clearance. Neither recording contains observations after that stop.

## Fresh simulations

| Seed | Sections completed | Confirmed cells | Coverage | Stop |
|---|---:|---:|---:|---|
| 4105 | 21 | 1,760 | 98.43% | Odometry send rejected at 111.19 ms clock age |
| 4108 | 22 | 1,749 | 97.82% | No reachable frontier within budget |

Both landed and disarmed without false-free cells or unsafe proposals.
The nearest recorded mapping positions were 0.50 m and 1.00 m from
the original viewpoint. The new trajectories cannot establish whether
the correction would resolve the original stops in flight. Keep this
candidate opt-in and exclude both runs from the frozen series.

## Reproduction

With the archived flights and native geometry library available, run
`python3 -m gazebo.check_floor_junction OUTPUT LIBRARY` using a new
output directory. For the experimental simulator entry point use
`python3 -m gazebo.capture_floor_junction --junction-replays OUTPUT`
with the baseline coverage arguments, including the original 91-map
preflight, rear seam and shared verification options. The additional
preflight checks the candidate source hashes and the 321 replay rows.
Local evidence for these runs is under `output/gazebo/floor-audit/`.

## Excluding below-floor exploration targets

The nominal view model rewarded unknown cells below the registered
floor. In 62 recorded decisions to select a new unknown target, 28
included such cells. The experimental planner drops negative voxel
heights from exploration rewards. It retains useful ongoing goals
and caps alternative paths for mixed targets at the original path
length. If every target is below the floor, it searches again within
the existing mission budget. Mapping and clearance rules are unchanged.

Replanning those decisions independently removed 81 below-floor target
occurrences and changed five destinations. Proposed distances summed
to 383.04 m versus 385.04 m originally. These predictions overlap
across decisions and cannot establish a flight-time saving. The combined
candidate passed the 321 replay checks, including 311 clear paths.

| Fresh seed | Sections | Confirmed cells | Coverage | Shortfall | Median mapping and planning |
|---|---:|---:|---:|---:|---:|
| 4104 | 24/24 | 1,767 | 98.83% | 4 | 11.73 s |
| 4108 | 24/24 | 1,770 | 98.99% | 1 | 12.76 s |

Both simulations landed and disarmed with zero false-free cells and
zero unsafe proposals. Only the 1,771-cell minimum failed. The two
final maps shared ten blocked reference cells, nine at voxel index
x = 11. Reference cells are for scoring only.
Two runs with different trajectories cannot isolate the filter's effect.

To reproduce, add `--above-floor` to both commands above, using a
fresh replay directory for the current source hashes. Local evidence
is under `output/gazebo/above-floor-audit/`.

### What limited the final maps

Of the nine shared misses at x = 11, eight in seed 4104 and all nine
in 4108 still had a scan count deficit at the end. For example, cell
(11, 0, 0) in 4104 had 39 recent clear scans but lacked a separated
view. Cell (11, 7, 0) in 4108 already had separated views and 141
clear scans, but 27 returns meant it needed 129 more clear scans
under the 10-to-1 rule. Additional angles alone cannot fix both cases.

Across these two recordings and the ten baseline runs, six decisions
retained a conflict goal in transit without a pending exploration
resume. A local search within one section improved both predicted
confirmations and confirmations per second only at checkpoint 23 of
the new 4104 recording. The alternative predicted four confirmations
in a 5.8 s hold versus one in 4 s at the retained goal. Two of those
four cells were eventually confirmed on the recorded route. The other
two remain hypothetical gains. No planner change was made.

## Mapping time in offline replay

The experimental beam buffer keeps projected, heading-corrected and
registered LiDAR rows in memory between processing steps. All 50
snapshots from the two above-floor flights matched their archived JSON
after decoding, including routes and scan histories. Each replay used
the original prior snapshot. Seven checkpoints also ran the CSV path
again on the same host, alternating which implementation ran first.

| Seed | Checkpoint | CSV seconds | Buffered seconds |
|---|---:|---:|---:|
| 4104 | 3 | 18.373 | 13.576 |
| 4104 | 13 | 24.100 | 16.251 |
| 4104 | 20 | 22.127 | 14.377 |
| 4104 | 25 | 21.487 | 13.433 |
| 4108 | 1 | 36.644 | 17.093 |
| 4108 | 16 | 32.972 | 19.888 |
| 4108 | 24 | 18.739 | 11.581 |
| Total | | 174.442 | 106.199 |

The original buffer's 39.1% reduction measures time inside `build_snapshot`. Flight
pauses also include worker startup, output and simulator contention.
In a separate memory check at 4108 checkpoint 1, peak resident memory
grew from 98 MiB to 451 MiB in independent Linux processes. Both
snapshots matched the archive. The buffer temporarily changes module
bindings in a dedicated sequential process.
The CSV trace path is unchanged.

Run `python3 -m gazebo.check_beam_buffer LIBRARY FLIGHT` for either
archived above-floor flight. Append checkpoint numbers and `--paired`
to repeat both paths, for example `3 13 20 25 --paired` for seed 4104.

## Compact buffer and timed coverage flights

The worker now stores batches as private binary blocks and decodes a
batch at a time. Peak resident memory on the same 4108 checkpoint
fell to 185 MiB. The compact implementation matched all 50 decoded
snapshots and reproduced all 321 chronological replay snapshots byte
for byte. The timing table above applies to the original implementation.

| Seed 4108 | Sections | Confirmed cells | Median mapping and planning | Result |
|---|---:|---:|---:|---|
| Buffered attempt 1 | 4/24 | 1,436 | 17.15 s | Clock transport returned to warmup |
| Buffered attempt 2 | 24/24 | 1,772 | 7.38 s | Passed all checks |

At the first stop the native clock receipt was 100.34 ms old against
a 100 ms limit. The observed TIMESYNC receive gap was 114.81 ms.
The cause of the delay remains unresolved. Both flights landed and
disarmed with zero false-free cells and zero unsafe proposals.
The unchanged repeat finished at 99.11% with continuous LiDAR and
0.216 m minimum clearance. Its median was 42% lower than the earlier
completed 4108 flight using CSV. Host load and trajectories can vary
between runs, so this comparison cannot isolate the buffer's effect.

For this candidate add `--above-floor --buffered` to both the replay
and capture commands in the reproduction section. Use a new replay
directory for the compact buffer's source hashes. Local results are
under `output/gazebo/buffer-audit/{fresh-4108,repeat-4108}/score/`.
Neither attempt changes the frozen ten-trial series.

## Additional buffered flights

We ran seeds 4104, 4105 and 4106 once each in order with the same
buffered configuration at commit `26a20d0`. Each had failed a different
baseline check. This targeted sample cannot establish a pass rate for
the full reference series.

| Seed | Sections | Confirmed cells | Coverage | Median mapping and planning | Result |
|---|---:|---:|---:|---:|---|
| 4104 | 5/24 | 1,604 | 89.71% | 8.44 s | Clock interruption |
| 4105 | 24/24 | 1,764 | 98.66% | 7.42 s | Seven cells short |
| 4106 | 4/24 | 1,577 | 88.20% | 7.95 s | Clock interruption, then sensor fault |

All landed and disarmed with GPS unfused, zero false-free cells and
zero unsafe proposals. Seed 4105 passed every check except the cell
minimum. Its best checkpoint reached 1,767 cells. The final map had
23 blocked reference cells and one unknown. Across all five buffered
attempts so far, only the second 4108 attempt qualified.

### Timing evidence

The table compares consecutive native confirmation receipts spanning
the pre-landing clock interruption with Gazebo ticks over the same
simulation interval. One tick advances simulation time by 4 ms.

| Seed | Receipt age at interruption | Native receipt gap | Gazebo ticks | Longest tick in wall time |
|---|---:|---:|---:|---:|
| 4104 | 101.13 ms | 141.72 ms | 2 | 122.06 ms |
| 4106 | 101.31 ms | 160.69 ms | 19 | 11.96 ms |
| 4108 first attempt | 100.34 ms | 139.14 ms | 15 | 10.83 ms |

Only 4104 shows a single Gazebo step exceeding the 100 ms freshness
limit. For 4106 and 4108, Gazebo advanced throughout the confirmation
gap. On 4106, the supervisor reported invalid accelerometer and gyro
selection 46.65 ms after the first landing command completed. This
later fault cannot explain the earlier return to warmup. The underlying
cause of the confirmation delays remains open.

Run `python -m gazebo.inspect_clock_gap output/gazebo/buffer-audit/fresh-4106/flight`
to compare the events. The tool retains the original audit anchor and
reports the clock transition separately. Missing Gazebo ticks leave
the step comparison unavailable. No flight checks or limits changed.

### PX4 records and temporary storage

The diagnostic also brackets the interruption using emission timestamps
from the PX4 sensor voter and packet records in `px4.log`. The voter
gaps were 132.40 ms for 4104, 141.50 ms for 4106 and 116.16 ms for
4108. That places delays within the recorded PX4 activity as well as
the clock transport. The logs alone cannot identify the cause.

We repeated 4106 and 4104 in that order, once each. For the capture
subprocess only, set `TMPDIR` to a fresh private directory under
`/dev/shm` with more than 4 GiB available before each launch. This
places the temporary PX4 work directory and simulator capture logs
in RAM. Keep the final output separate and verify the work directory
in `capture-events.json`. The buffered mapper, two rendering threads,
CPU placement and acceptance criteria were unchanged.

| Seed | Sections | Confirmed cells | Coverage | Median mapping and planning | Result |
|---|---:|---:|---:|---:|---|
| 4106 | 23/24 | 1,777 | 99.38% | 6.81 s | No frontier within budget |
| 4104 | 24/24 | 1,776 | 99.33% | 6.53 s | Qualified |

Both flights passed clock, pose, lifecycle and descent checks, landed
and disarmed with GPS unfused, and had zero false-free cells or unsafe
proposals. Between the first armed heartbeat and first landing command,
neither returned to warmup. Maximum gaps between consecutive native
receipts within that window were 80.50 ms for 4106 and 94.31 ms for
4104. The latter is close to the 100 ms freshness limit. Two runs
cannot establish whether RAM storage prevented the earlier interruptions.

On 4106, all 11 remaining reference cells were blocked. At checkpoint
24 the recorded planner had 2.50 m available. In offline searches using
the same snapshot and increasing the budget in 0.50 m steps, the first
proposal required 9.50 m. Allowing previously visited goals at the
original budget yielded no route. Review earlier goal choices before
the last section. The actual flight budget remained unchanged.

Evidence is under `output/gazebo/buffer-audit/ram-{4106,4104}/`.
These targeted follow-ups remain separate from the frozen series.

## Late verification experiment

The optional `--late-review` planner can add one stop in the last eight
sections while following a retained exploration goal. It considers cells
blocked in consecutive maps that the next planned endpoint would miss.
The local leg is at most 1.5 m. The planner requires a predicted hold
of at most six seconds per target, a clearance-checked onward path,
a full section reserved for the local leg and at most 2 m added travel.
The original goal is saved for resumption. Mapping rules are unchanged.

Use `--late-review --above-floor --buffered` for both replay and capture.
The two RAM-backed recordings add 49 checkpoints to the original 321.
All 370 passed, with 358 proposed paths and a minimum replay clearance
of 0.245 m. At checkpoint 17 of the earlier 4106 recording the planner
proposed a 1.00 m local leg and 5.6 s hold for cell (2, 10, 5).
Recorded scans cannot show the outcome of that alternate flight.

The fresh 4106 flight completed 24 sections at 1,773/1,788 (99.16%),
with a 7.24 s median mapping and planning pause. It passed all five
checks, landed and disarmed with zero false-free cells or unsafe proposals.
No snapshot had `survey_review_used`. The different trajectory did
not exercise the extra stop, so its benefit remains unverified.
Local evidence is under `output/gazebo/review-audit/`.

### Follow-up flights and target retention

| Configuration | Seed | Sections | Confirmed | Coverage | Median pause | Result |
|---|---:|---:|---:|---:|---:|---|
| Late review | 4107 | 23 | 1,773 | 99.16% | 7.45 s | No reachable frontier |
| Late review | 4104 | 24 | 1,768 | 98.88% | 7.43 s | Three cells short |
| Buffered control | 4107 | 21 | 1,775 | 99.27% | 7.58 s | No reachable frontier |

All three passed lifecycle, clock, pose and descent checks. All landed
and disarmed without false-free cells or unsafe proposals. The 4104 run
never triggered late review. On 4107, checkpoint 18 selected a 0.51 m
leg and four-second hold to inspect (11, 7, 1). Checkpoint 19 confirmed
it free and resumed exploration. A sixth hit blocked it at checkpoint
20 and it remained blocked at landing.

Run `python3 -m gazebo.inspect_verification_retention output/gazebo/review-audit/ram-*`
in WSL to compare target status at arrival and at the final checkpoint.
Across three late-review flights, 33 of 36 target visits resulted in an
immediate free classification. Of those, 32 were free at the end.
The only extra review was the one that lost its initial gain. These
counts include ordinary verification stops and repeated visits. They
do not measure the causal effect of an extra stop.

The control used the same RAM setup with late review off, after 321
replays. Evidence is under `output/gazebo/control-audit/`. At checkpoint
21 the planner chose a 0.50 m check. A separate search for distant
conflicts found a 9.50 m route within the 10.00 m budget, but predicted
a 51.6 s hold for one cell. At checkpoint 22 this goal needed 10.00 m
against 7.50 m remaining. Compare useful targets that will become
unreachable against the added travel and hold cost before changing the
planner. Keep late review optional and the fixed mission budget intact.

## Late route budget comparison

Two further single attempts used the simpler RAM-backed configuration
with above-floor planning and buffering enabled and late review disabled.
Both used the unchanged 321-check replay manifest. Neither qualified.
The original series remains 4/10. Local records are under
`output/gazebo/control-audit/ram-4103` and `ram-4105`.

| Seed | Sections | Confirmed | Blocked | Unknown | Matched pose sends | Max path error |
|---|---:|---:|---:|---:|---:|---:|
| 4103 | 24 | 1,766 (98.77%) | 17 | 5 | 11,295/11,295 | 0.021 m |
| 4105 | 21 | 1,776 (99.33%) | 12 | 0 | 10,080/10,080 | 0.017 m |

Both passed lifecycle, independent clock and pose, and descent checks.
Both landed and disarmed with GPS unfused, zero false-free cells, zero
unsafe proposals and 0.236 m minimum extra clearance. The five unknown
cells on 4103 were all in the bottom layer and remained unknown from
checkpoint 19 through landing. The target (13, 6, 0) cleared after
checkpoint 22 and was blocked again by checkpoint 24. On 4105 the
planner reported no frontier within budget at checkpoint 22.

### Frozen-map comparison

Run from the repository root in WSL with a fresh output filename.

```bash
python3 -m gazebo.inspect_verification_budget --output output/gazebo/control-audit/seven.jsonl \
  output/gazebo/control-audit/ram-4107 output/gazebo/review-audit/ram-4107 \
  output/gazebo/buffer-audit/ram-4106 output/gazebo/buffer-audit/ram-4104 \
  output/gazebo/review-audit/ram-4106 output/gazebo/control-audit/ram-4103 \
  output/gazebo/control-audit/ram-4105
```

The diagnostic considers non-transit stops from checkpoint 17 onward
with a route of at most 1.51 m including the connector. It restores the
recorded scan history, viewpoint diversity, pending returns, sensor yaw
and available channels. It enumerates unvisited alternative verification
endpoints using the planner's swept and descent checks and 729-sample
visibility screen. It omits the selected endpoint and targets already
assigned to the local verification. Each alternative is checked again
from the local endpoint using one fewer section and the same map.
The same cell may have multiple views. Counts apply only to this set of
alternatives. No later map or evaluation geometry enters the comparison.

Across 20 decisions, 247 of 1,115 alternative viewpoints fell outside
the next budget. In all 11 cases where a verification stop lost at least
one alternative, its predicted confirmations per second exceeded those
of every lost alternative. The other stops either lost no alternatives
or targeted exploration, which has no comparable verification rate.
Even passing controls lost views. At checkpoint 23 on buffered 4104,
22 of 43 views fell outside budget but each affected cell still had
another listed view. The final section always consumes all remaining
budget, including on passing flights.

| Flight and checkpoint | Local rate | Best lost rate | Direct travel | Travel via stop | Onward needed / available | Local / alternative hold |
|---|---:|---:|---:|---:|---:|---:|
| Control 4107, 21 | 0.143 | 0.009 | 9.50 m | 10.50 m | 10.00 / 7.50 m | 4 / 51.6 s |
| Review 4107, 22 | 0.143 | 0.019 | 7.50 m | 7.50 m | 7.00 / 5.00 m | 4 / 6.4 s |
| Buffered 4106, 22 | Exploration | 0.020 | 7.50 m | 10.50 m | 9.00 / 5.00 m | 4 / 6.2 s |
| Control 4103, 20 | 0.142 | 0.049 | 12.50 m | 13.50 m | 13.00 / 10.00 m | 4 / 6 s |
| Control 4105, 21 | 0.143 | 0.018 | 8.00 m | 9.00 m | 8.50 / 7.50 m | 4 / 6.4 s |

Rates use the existing estimate of six seconds per meter plus the
endpoint hold. They omit intermediate mapping pauses and transit holds.
On 4105 both alternative views of (11, 6, 1) were reachable directly.
After the 0.50 m check of (19, 0, 5), the two onward routes still had
mapped clearance but required 8.50 and 9.50 m. The local target stayed
free through landing. Neither alternative was flown. These estimates
cannot establish how many cells would have stayed confirmed.

## Frontier access on 4103

All five persistent unknown cells had predicted views at checkpoints
13 and 14. None was selected as an exploration target. Two distinct
changes explain why the planner could no longer target them later.

| Floor cells | Last opportunity | What changed |
|---|---|---|
| (9, 2, 0) and (10, 2, 0) | Checkpoint 14, with 10 and 4 eligible viewpoints | At 15, cell (9, 2, 1) became blocked. Removing it alone from the old free set eliminated every predicted sight line to both cells. |
| (8, 2, 0), (10, 0, 0) and (11, 0, 0) | Checkpoint 20, with 3, 21 and 1 eligible viewpoints | At 21, the nearest unvisited viewpoints required 12.50, 11.00 and 12.00 m against 10.00 m remaining. |

The visibility test holds the earlier endpoints, heading and channel
mask fixed and removes one lost free cell at a time. It explains the
prediction change. It cannot establish whether a physical obstacle
occupied that cell. The flight followed a retained exploration goal at
14 and made a second verification attempt at 20.

### Shorter exploration goals

Across the same seven recordings as the late route comparison, the
offline search evaluated 164 decisions, including 46 new exploration
goals. At each new goal with at least two targets it compared the
shortest unvisited route predicting at least the recorded target count
minus one. Ties favor higher gain. The search used the full nonnegative
frontier and the recorded LiDAR model, with no reference geometry.

Twelve shorter alternatives met that rule. A separate scorer checked
the proposed route and an onward route to the original goal on the
same frozen map. All twelve pairs fit the remaining budget and passed
the swept, descent and independent geometry checks. Minimum extra
clearance was 0.250 m rounded. Eleven pairs required more conservative
route sections than going directly to the original goal.

At checkpoint 12 on 4103 the selected route was 13.50 m to eight
predicted targets. A 3.50 m route to (2.75, 1.75, 2.25) m predicted
seven different targets, including (8, 2, 0) and (9, 2, 0). Each
target set contained seven reference-free cells in retrospective
scoring. Continuing from the alternative to the original goal would
require another 13.00 m. The pair used eight of 13 available sections
in the conservative budget calculation, versus six directly.

On the passing buffered 4104 flight, checkpoint 9 offered a 0.50 m
alternative to a 14.00 m route. Only four of its seven predicted
targets were reference-free, compared with seven of eight for the
recorded goal. Shorter travel alone does not establish a coverage
benefit. No alternate route was flown. Keep the live planner unchanged.
The next comparison should test whether the current map can identify
views that depend on a single disputed or weakly supported cell before
the view is lost. Evaluate against passing controls and charge the
full travel and section cost of resuming exploration.

### Reproduction

From the repository root, use a fresh output path for each flight.
The first command uses only that decision's map and request. The
second scores stored choices. The third uses the following snapshot
only for retrospective diagnosis.

```bash
flight=output/gazebo/control-audit/ram-4103/flight
records=output/gazebo/control-audit/access-control-audit-ram-4103.jsonl
python3 -m gazebo.inspect_frontier_access "$flight" --output "$records"
python3 -m gazebo.score_frontier_access "$flight" "$records"
python3 -m gazebo.score_frontier_access "$flight" "$records" --lost-views
```
