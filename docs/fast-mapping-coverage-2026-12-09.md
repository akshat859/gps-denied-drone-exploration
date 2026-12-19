# Faster ray processing in the simulated mapping worker

The third map build of the preceding flight exceeded its 45-second
deadline. Profiling traced much of the time to ray traversal and testing
whether rays crossed the interior of a voxel. The experimental mapping
worker computes those same operations using native code and reduces
temporary allocations when finding supported surface patches. The worker
still uses the original scan selection, registration, map evidence,
planner and flight-envelope checks.

Verify the native operations against the Python versions using 12,000
deterministic rays, including stationary rays, negative coordinates,
grid-aligned endpoints and the margins used for mapping. Compare the
full map and route from the recorded timeout case and check archived
end-of-mission maps. Benchmark the timeout case on the same CPU with
the scans staged on Linux storage. The flight trial uses the same
45-second map deadline, 24-section budget, timing-qualified simulator
configuration and independent scoring.

## Offline equivalence and timing

The native implementation matched all 12,000 reference ray cases.
The surface-patch implementation matched the original code on 120
deterministic point grids. Three full map snapshots from the new worker
matched the original worker byte for byte. The cases were the recorded
timeout and the last checkpoint in each of the two historical flights.
Each comparison used identical recorded inputs and fresh worker
processes. All 318 regression tests passed.

The original timeout-case worker took 53.85 wall seconds. Native ray
geometry alone reduced this to 45.11 seconds. A later trial's wall
clock included an interruption that made its elapsed time unsuitable
for comparison. Its CPU time was 26.90 seconds with both optimizations,
compared with 52.10 seconds for the original worker.

A subsequent same-CPU benchmark bracketed the optimized worker with two
original-worker runs. The original took 56.10 and 58.87 wall seconds. The
optimized worker took 42.42 seconds, a reduction of 24–28%. All three
snapshots again matched exactly. A separate repeat took 15.54 seconds.
The spread across sessions shows that the deadline margin depends on
host conditions.

## Coverage flight

The new worker finished all 14 requested map builds in 6.84–14.41 wall
seconds, with an 11.77-second median. The simulated aircraft flew 13
complete routes and 38 completed moving segments. The fourteenth map
confirmed **1,729 of 1,788 cells (96.70%)**, with zero false-free cells,
32 remaining blocked cells and 27 unknown cells. It was 42 cells short of
the 99% benchmark. This is the best coverage recorded under the current
clock checks, ahead of the 92.67% nine-route run.

The aircraft landed and disarmed during route fourteen. The supervisor
first detected 307.26 ms of MAVLink odometry silence. The surrounding
odometry gap was 387.60 wall ms. Gazebo's source clock also recorded a
293.15 ms step near the interruption. Diagnostic emission-to-processing
took at most 17.06 ms near the first fault. The outage left the flight
unqualified. All 6,957 transmitted LiDAR poses matched ULog, with zero
pose sends after inhibition. Minimum scored extra clearance was 0.235 m
and maximum path error was 0.0171 m.

The complete flight score and timing audit are in
`output/gazebo/lidar-east-wall-fast-mapping-2026-12-09-score/` and
`output/gazebo/fast-mapping-audit-2026-12-09/`.

## December 15 repeat

The repeat used the same native mapper, collection settings and CPU
placement. A temporary Windows request kept the system awake during the
run, and two scheduler probes recorded host wake intervals. The opening
map confirmed 951 of 1,788 cells (53.19%) with zero false-free cells and
took 26.54 seconds to build. The aircraft flew three scored segments and
landed during the first route before completing it.

The last accepted PX4 confirmation was 105.39 wall ms old when pose
admission closed. PX4 had rejected the intervening 12 simulation ms
round trip against the 10 ms limit. The next valid confirmation reached
the observer 6.52 ms after the rejection. Gazebo's clock observation and
the request stream were still within their freshness limits. There were
zero armed Gazebo steps over 100 wall ms and no supervisor latch. This
run ended on a clock admissibility failure distinct from the earlier
odometry watchdog event.

The simulator landed and disarmed. All 1,543 transmitted LiDAR poses
matched ULog, with zero post-inhibition sends. The raw and integrated
IMU audit and the audit drain passed. All 318 regression tests passed.
The coverage mission remains unqualified. The complete score and
clock records are in
`output/gazebo/lidar-east-wall-continuous-host-2026-12-15-score/` and
`output/gazebo/continuous-host-coverage-audit-2026-12-15/`.
