# Horizontal LiDAR workload in the Gazebo coverage trial

The archived PX4 configuration subscribes to the 30 Hz horizontal sensor.
Its bridge averages ranges in five-degree sectors for the obstacle-distance
topic. The coverage mapper and odometry use the separate 15 Hz inspection
sensor. The flight's stored collision-prevention distance parameter was -1.

In a private model, change only the horizontal ray count from 1,080 to 270.
PX4's existing conversion still produces 54 sectors over 270 degrees, with
five rays per sector. Keep both sensors, their update rates, noise, placement,
range limits, and the inspection sensor's 121 by 11 rays. Retain the original
model and all flight gates. A coarser horizontal sensor can report different
sector averages at object boundaries.

Compare both stationary sensor streams against the original over simulation
seconds 5 through 12. Record the distribution of physics-step wall times,
the counts of scans and sectors, and differences in measured ranges. Require
complete timing and beam evidence, zero 100 ms steps, identical inspection
finite-beam classification and at most 0.015 m difference between the median
inspection ranges at each finite beam in this stationary check. This check
only covers the stationary viewpoint.

If those checks pass, run the clean and moving diagnostic-loss qualification
pair on this model, followed by the full map-selected flight on the same
configuration if both qualify. Retain every failed attempt independently.

The 270-ray candidate retained both scan counts and matched the stationary
inspection ranges within 0.65 mm. Its largest horizontal sector difference
was 0.092 m. Fourteen of 1,750 steps exceeded 100 wall ms, compared with 36
for the 1,080-ray baseline. This candidate failed its clock check.

## Inspection-sensor-only trial

Run the same motion qualification with a private model containing the full
inspection LiDAR and the original IMU and airframe. Omit the separate 2D
sensor, which supplied an auxiliary PX4 obstacle-distance topic. The archived
flight had PX4 collision prevention disabled. The active route and descent
guards use the inspection point cloud. The private model retains the original
GPS configuration and all motion, map, freshness and stop checks. Model hashes
must match across clean, fault and coverage trials. This result applies only
to the single-LiDAR configuration. Score every attempt and record any early
return.

The single-LiDAR clean motion trial passed with all 1,003 transmitted poses
matched in ULog. The diagnostic-loss trial reached native LAND at 0.06005 m/s
and confirmed sustained stop after 1.464 simulation seconds, with maximum
horizontal displacement of 0.02702 m. Both trials passed the independent
clock, heading and landing checks. The private model validation found that
removing the auxiliary sensor was the sole change to the sensor assembly.

## Coverage result and IMU evidence

The simulator flew five of 24 routes and 15 moving segments. The last
completed map confirmed **1,422 of 1,788 cells (79.53%)** from 1,038 scans.
There were zero false-free cells, 37 remaining blocked cells and 329 unknown
cells. Minimum extra clearance was 0.232 m and maximum path error was
0.0175 m. The simulator landed and disarmed during the sixth handoff.
The independent mission score failed.

No observed consecutive Gazebo physics step exceeded 100 wall ms while
armed. At the first latched fault the voter record took 117.32 wall ms from
native emission to processing. It reached the Python reader in 4.38 ms,
then waited 112.94 ms for processing. In that interval the voter continued
to emit. A subsequent packet waited 118.27 ms to reach the reader. The
supervisor closed on stale diagnostic delivery. This recording does not
identify which thread or host operation caused those delays.

All 4,331 transmitted LiDAR poses matched ULog. The command audit flagged
84 pose sends after mission inhibition. The native-to-reader-to-supervisor
timing and the handling of pose sends during a fault landing both remain
open for qualification.

All 68,401 expected 4 ms estimator packet timestamps appear in the diagnostic
recording, and ULog contains all integrator and estimator-input samples.
Three consecutive late packet diagnostics were rejected by the live age
check. The next accepted packet therefore appeared to skip 16 ms. The
original raw ULog check still failed. Each of its accelerometer and gyro
streams omitted 19 samples. The independent raw trace confirms 14 omissions
in each stream reached native publication. The other five are outside that
trace. Every recorded raw ULog sample in the study matched Gazebo exactly.

All three independent native trace files reached their 65,536-record cap
before the fault. Extending the trace to the mission duration would make a
future long flight auditable throughout. The recorded source, supervisor
timing, and scoped IMU comparisons are in
`output/gazebo/inspection-only-audit-2026-12-07/`. Both motion trials and
the coverage recording retain their original independent scores.
