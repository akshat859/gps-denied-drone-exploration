# First qualifying clock-aware coverage simulation

The December 20 PX4/Gazebo run completed 24 sections, landed and
disarmed with GPS unfused. The final map confirmed 1,774 of 1,788
reference free cells (99.22%). The other 14 were classified as blocked.
The independent scorer passed all five checks, including final coverage.

| Measurement | Result |
|---|---:|
| Scans / movement segments | 4,540 / 61 |
| Registered travel | 42.33 m |
| False-free cells / unsafe proposals | 0 / 0 |
| Minimum extra clearance / descent extra clearance | 0.236 m / 0.246 m |
| Maximum path error | 0.017 m |
| Matched pose sends | 14,265 of 14,265 |
| Raw IMU samples per stream | 234,101 with no missing samples |
| Mapping and planning pause, median | 26.71 wall seconds |
| Mapping and planning pause, range | 17.87–32.35 wall seconds |

## Planner and startup

The shared verification planner compares the clearance-checked distance
via a proposed verification stop with the direct route to the same
exploration goal. It skips a new exploration detour if the extra travel
exceeds one 3 m section. The check fired at checkpoint 4, avoiding 4 m
of projected backtracking. The map still requires actual scan evidence.

Two initial launches received a zero PX4 clock timestamp before arming.
A listener-based startup attempt also failed. The optional private startup
script now waits for a logged estimator input with a positive timestamp
and 4,000 microsecond gyro and accelerometer intervals before launching
MAVLink. It aborts after 150 unsuccessful checks spaced 0.1 seconds
apart. Clock freshness limits are unchanged.

Two subsequent motion pairs passed the clean test but lost clock
qualification before the scheduled diagnostic interruption. The next
pair passed clean and diagnostic-loss checks with the external scheduling
sampler off and the software rendering thread limit set to two. Several
conditions changed, so this experiment cannot isolate the effect of each.

## Repeat configuration

Use the shared verification planner with the rear seam worker, native
mapping geometry and native clock reader. Keep raw logger polling,
deferred full collection, UDP arrival measurements, dual supervision and
`--wait-for-simulated-imu`. The capture process used `LP_NUM_THREADS=2`.
The unchanged PX4 binary ran from Linux shared memory. Gazebo used CPUs
0–2, mapping used 4, PX4 used 5–6 and supervision used 3 and 7.

Seven recorded flights supplied 139 replay checkpoints and 135 proposals
with no false-free cells or unsafe routes. The standard five recordings
provided the required 91-checkpoint preflight. Both December 19 recordings
were additional checks. The local evidence manifest
`output/gazebo/route-cost-light-audit-2026-12-20/qualified-baseline.json`
records configuration, source hashes and evidence hashes. Generated
captures remain outside Git.

Compared with the [previous complete flight](shared-verification-2026-12-19.md),
travel fell from 47.83 to 42.33 m and final coverage gained 17 cells.
Median mapping time rose from 12.50 to 26.71 seconds. Keep this configuration
fixed for the repeatability study and benchmark latency changes separately.
