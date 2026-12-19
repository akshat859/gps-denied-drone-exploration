# Stage 3 simulated coverage and PX4 scheduling

The full-budget attempt ended at map 12 after **11 of 24 routes** and
25 segments. It confirmed **1,707/1,788 cells (95.47%)**, leaving 45
blocked and 36 unknown. There were zero false-free cells and zero unsafe
proposals. The aircraft landed and disarmed. This is a failed qualification.
The [previous flight](udp-arrival-coverage-2026-12-15.md) remains the best
under these clock checks at 1,747 cells.

| Recorded measure | Value |
| --- | ---: |
| Accepted mapping scans | 2,073 |
| Map and planning wall seconds, min / median / max | 15.39 / 24.67 / 29.09 |
| Commanded route distance | 19.306 m |
| Minimum extra clearance / descent extra clearance | 0.2364 / 0.2437 m |
| Maximum path error | 0.0163 m |
| Matched pose sends / sends after inhibition | 6,855 of 6,855 / 0 |

## Why the flight ended

The current map had to confirm the descent column between the estimated
position and its grid center. Recomputing `landing_cells` at 0.65 m for the
map 12 connector found exactly one disputed cell, (0, 7, 0). Map 11 had
41 free scans and zero returns there. Map 12 recorded 80 free scans and
nine returns. The 22 recent clear scans fell short of 30, the free-to-hit
ratio was below 10 to 1 and the required 0.5 m separation was absent.
The planner declined further motion. Independently measured descent
clearance cannot substitute for map evidence. Waiting at the same point
alone cannot meet the viewpoint requirement.

Next, replay the new returns against the recorded pose and neighboring
beams to distinguish wall or floor attribution from genuine unresolved
evidence. Evaluate any change across all prior maps, including the beam
regression, before flight. Keep the descent check and evidence thresholds.

## Timing and evidence

The supervisor recorded no fault. The clock and pose audit passed every
individual check except the prerequisite lifecycle verdict. The two raw
IMU streams each lacked the same 42 of 110,424 expected timestamps. Eight
integrator timestamps lacked estimator counterparts and eight estimator
timestamps lacked integrator counterparts. The logger's accepted counts
agreed with the file. Where the missing rows were lost remains open.

The external sampler measured cumulative Linux runqueue wait for threads
of the owned PX4 child on the same qualified binary and model as the
previous attempt. The largest measured logger wait increment was 12.17 ms.
Sampling intervals reached 628.64 ms for the logger. Counter deltas cannot
locate individual scheduling events within those intervals or measure time
blocked on I/O. The previous clock expiry did not recur in this shorter run.

The audit directory preserves the flight sampler. The subsequent revision
reuses open schedstat files and checks process identity on refresh. All 322
tests passed after fixing an exit race. Sampling resolution under flight
load remains unverified. No flight thresholds or production files changed.

The capture is in `output/gazebo/lidar-east-wall-px4-schedule-2026-12-15`
with the adjacent `-score` directory. The external CSV, UDP comparison,
logger analysis, scheduling results and tests are in
`output/gazebo/px4-schedule-2026-12-15-audit`. Reproduce the scheduling
analysis with `python3 gazebo/analyze_px4_schedule.py RUN SCHEDULE_CSV LIFECYCLE_QUALIFICATION NEW_JSON`.
