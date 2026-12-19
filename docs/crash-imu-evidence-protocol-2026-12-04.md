# Exact IMU evidence through sudden controller loss

Declared 4 December 2026 before capture. Reuse the prior isolated simulator
configuration, models, half speed and existing safety thresholds. Add separate
binary records for the raw Gazebo-bridge accel and gyro publication results,
the primary vehicle IMU integrator publication and the EKF's actual combined
IMU reads. The records contain the values seen at those native call sites.
Write fixed-size records to kernel-backed files in the private capture using
the PX4 process ID. Preserve the old and replacement files separately. The
experiment concerns sudden loss of a process on a running host.

Use a planned-stop clean baseline and two fresh abrupt-loss repeats. Require a
passing clean baseline before fault runs. Keep the original scorer and active
windows. Verify contiguous evidence records for all three native streams,
including successful publication status, exact float32 raw FRD values and
timestamps against Gazebo, and 4 ms native integrated intervals and estimator
reads. Reject gaps, duplicates, truncated records, mismatched values and any
pre-loss window record observed at or after the loss request. For overlapping
ULog samples compare the raw, integrator and estimator values independently.
List any original ULog omissions. Require the existing planned-shutdown or
abrupt-loss check and admission audit as appropriate. The original strict
score and all previous failures stay separate. For an abrupt-loss exact-value
verdict, only the original IMU ULog completeness check may differ.

All tests and captures are unarmed. A qualified crash record is evidence about
the raw and integrated sensor paths on the simulator. Continue with the
clock-aware simulated hover/landing and moving-stop tests before coverage.
