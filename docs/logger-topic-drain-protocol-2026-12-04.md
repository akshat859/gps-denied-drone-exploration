# Planned shutdown with a final sensor queue drain

Declared 4 December 2026 before capture. Use the existing PX4 bootstrap build
configuration, models, world and half speed. Add only the bounded final drain
to isolated SITL logger source. Reuse the measured LiDAR controller and verified
admission transport. Fly no route. Keep arming disabled throughout.

In each of two clean attempts, run the original scoring window and telemetry
tail. Take the send-inhibition timestamp under the single I/O owner lock. Close
the transport, then request the explicit logger stop while the owned PX4 is
alive. Require all guarded send API completions at or before inhibition. Record
each topic's queue size at its snapshot, the number copied in generation order
and the ULog suffix. Audit instance zero of visual odometry, accelerometer,
gyroscope, combined IMU and integrated vehicle IMU. Loss, overflow, an unready
subscription or a rejected writer operation fails the queue check.

Retain every recorded estimator read from the tail. Require all reads already
recorded before the combined IMU snapshot to appear in ULog, and fail on any
unresolved read during the snapshot call. For exact values, independently extend
the existing IMU audit from the original study window through the last estimator
read already recorded before the earliest IMU topic snapshot. This uses native
read times to select the boundary. The file's last row cannot choose it. List
every unlogged estimator read after the combined IMU snapshot separately.
Verify that the original strict score and prior native pose, admission and
writer-boundary checks still pass in each attempt. Preserve failures.

The older planned and signal-driven results retain their original verdicts.
Sudden controller loss is a separate case. An explicit logger stop while PX4 is
alive cannot establish delivery after losing the PX4 process. The planned
shutdown audit advances one gate toward airborne and coverage simulation.
