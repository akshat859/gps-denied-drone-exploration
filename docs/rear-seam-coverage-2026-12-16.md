# Rear LiDAR seam and Stage 3 coverage

The trial started on December 15 and finished on December 16. It reached
**1,763/1,788 currently confirmed cells (98.60%)**, eight short of the
1,771 floor. It failed qualification. The aircraft landed and disarmed.

| Measure | Flight result |
| --- | ---: |
| Routes completed / segments flown | 19 of 24 / 51 |
| Mapping scans / commanded route distance | 3,541 / 37.32 m |
| Disputed or blocked / unknown reference cells | 18 / 7 |
| False-free cells / unsafe proposals | 0 / 0 |
| Minimum extra clearance / maximum path error | 0.236 / 0.033 m |
| Map and plan wall seconds, min / median / max | 18.00 / 25.96 / 31.86 |
| Pose sends matched / after inhibition | 11,714 of 11,714 / 0 |

## Mapper experiment

The previous map 12 reproduced byte for byte. All nine hits in (0,7,0)
came from the rear column at −60° elevation. Floating-point rounding put
the duplicate ±180° columns on different depth pixels. In an offline range
comparison using recorded simulator poses and reference geometry, the
−180° direction was closer for both columns in all 1,729 distinguishable
cases at ±60° elevation. The earlier 18-route recording added 493 cases
at +60°. The comparison required at least 20 mm between predicted ranges.
The five median values in each calibration file are the absolute difference
between duplicate readings, then the two prediction errors for each reading
in negative, positive column order, all in millimeters.

The opt-in worker uses the same pixel for both columns at these elevations.
It checks duplicate agreement, continuity and alignment of three neighboring
beams before extending a wall normal across the seam. The live mapper
uses only observations and estimated poses. The correction is scoped to
the inspection simulator. Odometry and the pinned production mapper are unchanged.

All 328 tests and 67 chronological replay checks passed. The 12-map replay
restored a route with 0.249 m geometric extra clearance. The two 25-map
recordings ended at 1,777 and 1,763 confirmed. The five-map regression
ended at 1,568, compared with 1,594 on the original failed recording and
1,567 on its guarded replay. No replay ever classified the known false-free
cell (3,10,4) as free. Fixed observations test proposals only. The new
flight followed different viewpoints and cannot isolate the effect of the fix.

## Why the mission stopped

During handoff 20, the 784.104 s TIMESYNC request exceeded the 10 wall ms
observation wait at 12.48 ms. The next request arrived 67.21 wall ms later
at the owner, about 59.98 ms apart at the socket. PX4 rejected the response
at 16 simulation ms RTT. At host time 2321858005173 ns the previous accepted
confirmation was 100.011 wall ms old. The gate returned to warmup. It reopened
5.05 ms later, after the route work had been inhibited. LAND was requested
31.27 ms after the transition. The later post-LAND transition is separate.

Each raw IMU stream lacked 192 timestamps, with 193 distinct missing times
across the two streams. All 193 have source-clock observations. The revised
sampler recorded about 150,000 intervals per monitored thread. Its longest
logger interval was 110.49 ms. No sampled logger or interface-0 MAVLink
runqueue wait increment exceeded 20 ms. Blocking and host scheduling remain
unresolved. The next timing study should measure clock arrival to pending
reply dispatch and PX4 generation to socket arrival separately. Preserve
the observation, RTT and freshness limits. The raw logger loss still needs
independent investigation.

Replay evidence is in `output/gazebo/descent-replay-2026-12-15/`. The flight
is in `output/gazebo/lidar-east-wall-rear-seam-2026-12-15/` with the adjacent
`-score` directory and `output/gazebo/rear-seam-2026-12-15-audit/`.
