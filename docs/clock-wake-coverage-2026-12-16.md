# Clock wakeup, raw logging and the 23-route flight

The December 16 simulation completed **23/24 routes** and confirmed
**1,762/1,788 cells (98.55%)**. The aircraft landed and disarmed.
The lifecycle, independent clock and pose, and physical descent checks
passed. The mission failed on route completion and the 1,771-cell floor.

| Flight measurement | Result |
| --- | ---: |
| Remaining blocked or disputed / unknown | 25 / 1 |
| False-free cells / unsafe proposals | 0 / 0 |
| Registered segments / distance | 60 / 40.82 m |
| Scans / completed long holds | 3,556 / 4 |
| Mapping and planning wall seconds, min / median / max | 6.39 / 10.83 / 13.53 |
| Minimum extra clearance / descent extra clearance | 0.236 / 0.241 m |
| Maximum path error | 0.0203 m |
| Exact pose matches / sends after inhibition | 11,206 of 11,206 / 0 |
| IMU source samples / missing per raw stream | 183,126 / 0 |

## Changes tested

During the previous flight's handoff 20, the 784.104 s observation reached
the reader 7.30 wall ms after the request. The owner checked at 12.48 ms.
The reader now signals the owner when an observation covers a pending
request. The owner also checks pending replies between incoming messages.
Only the owner transmits, with the original 10 ms wait and all clock checks.

The first clean trial had all 11,946 raw, integrator and estimator samples in
the independent native trace. ULog lacked 14 per raw stream. The private
startup script then switched logger polling from ekf2_timestamps to sensor_accel.
This retained the full-rate topic list and left the installed runtime unchanged.
That trial passed the IMU audit but timed out on clock freshness.

CPU placement for the next motion trials matched coverage. Both passed.
The diagnostic-loss trial confirmed stopping after 1.452 simulation seconds
with 0.0265 m post-command displacement. The coverage flight saw one brief
pre-LAND clock interruption at 684 simulation seconds. The gate reopened
about 2.04 wall ms later. No clock interruption ended this mission.
The results establish one run with complete strict IMU evidence. They
cannot isolate the effect of each change or establish repeatability.
The 65,536-row native trace cap still limits independent full-duration
diagnosis. Mapping time improved from the prior 25.96 s median, but
host performance and work per map also vary.

## Map 24

The earlier mapper reproduced the last snapshot byte for byte. Cell
(13,3,0) gained a fourth hit at 739.136 simulation seconds. Only 25 clear
scans followed, with insufficient viewpoint separation. It remained disputed.
The two rear rays were 28.51 and 31.62 mm above the floor, on opposite
sides of the 30 mm test. The original test discarded wall support for
both. An offline candidate checks the height of each end independently
and requires both ends to agree with the same three-beam wall segment.
The recorded flight remains failed. Replay cannot establish actual motion.

The captures under `output/gazebo/` use prefixes `clock-wake`, `raw-poll`
and `raw-partition` with date 2026-12-16. The 23-route flight is
`lidar-east-wall-raw-partition-2026-12-16` and the strict score is adjacent.
The simulator options include `--raw-logger-poll --partition-simulator-cpus`
on both motion trials and the coverage flight, alongside the native clock
reader, deferred full collection and previous coverage-only mapping options.

## Per-endpoint replay and second flight

The revised worker passed 331 tests and 91 chronological checkpoints across
five recordings. It preserved the known blocked-cell regression and produced
no false-free cells. On the 23-route recording the revised final map confirmed
1,763 cells and proposed route 24. The minimum extra clearance across those
24 proposals was 0.24975 m. The fresh source pins and replay evidence are in
`output/gazebo/endpoint-audit-2026-12-16/full/`. Use its `map-replay.jsonl`
with the revised worker and the matching raw-partition motion pair.

The new flight completed four routes, producing five maps. It confirmed
1,407/1,788 cells (78.69%) with zero false-free cells and zero unsafe
proposals. Mapping took a median 13.82 wall seconds. All 2,999 pose sends
matched and both raw streams retained all 46,376 expected samples.
The early odometry rejection interrupted LiDAR continuity. The simulator
landed and disarmed, and the overall qualification failed.

At host time 3646819590360 ns, the last native confirmation was 108.98 ms
old. The owner saw a 110.27 ms TIMESYNC gap while estimated socket arrivals
were 19.42 ms apart. The packet for 201.896 simulation seconds waited
91.24 wall ms in the socket. The native Gazebo clock callback gap was
108.43 ms and the interpreter probe wake gap was 107.62 ms. No recorded
collection overlapped this gap. The PX4 interface continued to run. There
were 23 expired observation waits over the capture, versus one on the
23-route flight. These counts include startup and shutdown.

The clock reader inherits the supervisor's CPU 7 placement. Investigate
shared CPU starvation by recording per-thread runnable time on the reader
and owner, then testing a wider supervisor affinity on the matching motion
pair. The timing correlations alone do not prove the cause. Keep the
current freshness limits and raw IMU checks. The second capture uses
`lidar-east-wall-endpoint-flight-2026-12-16` and the adjacent score.
Its timing evidence is in `endpoint-flight-audit-2026-12-16`.
