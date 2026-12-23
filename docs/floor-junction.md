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
