# Kernel arrival timing during simulated coverage

The optional loopback probe records Linux receive timestamps for decoded
PX4 TIMESYNC and odometry frames in the simulator. It associates a
timestamp with a frame only when the complete frame appears in the
received datagram. The probe records the realtime and monotonic clocks
at the read so the analysis can estimate arrival in the flight audit
clock. The clock admission logic uses its existing observations and
freshness limits.

The flight completed 18 of 24 routes and 52 moving segments. The last
saved map confirmed **1,747 of 1,788 cells (97.71%)**, with zero false-free
cells, 21 blocked cells, and 20 unknown cells. It is 24 confirmed cells
short of the 99% threshold. Median map build time was 25.28 seconds.
Extra clearance was at least 0.235 m and maximum path error was
0.0274 m. All 11,159 transmitted LiDAR poses matched ULog with zero
post-inhibition sends. All 319 regression tests passed.

The controller landed and disarmed during map handoff 19 after the last
accepted native confirmation reached 110.98 wall ms old. The Gazebo
observation was 20.72 ms old. Around the interruption, two TIMESYNC
frames reached the Python owner 77.12 ms apart. Their estimated kernel
arrivals were 74.45 ms apart. Odometry had a 175.74 ms gap at the owner
and a 155.63 ms gap at the socket. The queues account for only part of
each interruption. There were zero armed source-clock steps of at
least 100 ms. The measurements leave PX4 scheduling and delivery before
kernel arrival unresolved.

The strict mission failed on the early controller return and the raw
IMU audit. The complete scores and timing are stored in
`output/gazebo/lidar-east-wall-udp-arrival-2026-12-15-score/` and
`output/gazebo/udp-arrival-audit-2026-12-15/`.
