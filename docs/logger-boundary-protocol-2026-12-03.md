# Unarmed PX4 logger boundary experiment

Declared 3 December 2026 before the new captures. The experiment observes when
PX4 first adds each selected subscription to the full ULog, how many records it
accepts into the writer buffer, and when the sampling loop exits and the writer
thread finishes. Use the previous receiver-trace configuration plus the isolated
SITL-only logger observations. Use the same real LiDAR, room, model, parameters,
half-speed simulation and `capture_measured_lidar_clock.py` runner. Keep the
controller unarmed. Save each build, capture and analysis in a fresh directory.

Run `clean` and score it independently before running `native_restart` with
the identical build and configuration. Preserve and score any aborted attempts.
The clean study exits normally. The restart case requests termination of the
owned PX4 process and then launches a replacement; report this as a controlled
process restart. Abrupt process death and a world-clock reset are separate cases.

Run the existing strict ULog and IMU scorer without changes. Also run the receiver
lineage diagnosis and the independent logger-boundary audit. A diagnostic can
explain an omission while the strict verdict still fails. Retain every captured
wire pose and every raw IMU row in the original declared scoring window. Keep
measurement age, conversion, freshness, silence, reset, no-write-after-latch and
command-dispatch requirements at their existing settings.

For instance zero of `vehicle_visual_odometry`, `sensor_accel`, `sensor_gyro` and
`sensor_combined`, compare the logger's accepted count and first/last topic
publication timestamps to the corresponding closed ULog for each process.
Require explicit sampling exit and writer stop, an accepted registration for
each file's populated topic, and zero observed writer enqueue rejections. Compare
the first real pose publication with its subscription-ready observation and check
every successful native pose publication for an exact ULog publication/sample
timestamp pair. A matching count and endpoints establishes the file boundary
check only. Full sample/value matching remains the existing strict audit.

Use the oldest retained failed clean capture, its unchanged passing repeat and
the old restart to measure emission-to-reader and reader-to-worker delays.
Measure both stages for IMU and the existing aggregate for clock diagnostics.
Report emission and delivery gaps around any fault. The archived timestamps
cannot split the upstream interval between native logging, pipe delivery, older
lines and reader scheduling. The additional logger records may perturb timing.
Negative controls must reject missing registration or stop evidence, rejected
writes and missing file rows, distinguish a late read from a late worker, and
reject failed native pose publication via the existing receiver-lineage checks.
