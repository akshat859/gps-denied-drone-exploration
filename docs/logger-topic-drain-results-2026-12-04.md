# Planned shutdown and the final logger queue

Earlier planned stops proved that PX4 flushed its writer buffer. Several IMU
reads still occurred before the logger's sampling exit without corresponding
ULog rows. The [earlier scores and evidence](pose-bootstrap-results-2026-12-04.md)
are preserved.

This continuation adds a bounded final copy of five full-rate uORB queues to a
separate SITL build. The logger records the number awaiting a copy at each
snapshot and stops after that many generations. It reports any missing
generation or rejected writer operation. The host closes admission under the
same lock as the single I/O owner before closing the transport and asking PX4
to stop the logger. The [predeclared protocol](logger-topic-drain-protocol-2026-12-04.md)
preserves the original strict window and checks later IMU evidence separately.

The final build differs from the prior bootstrap build only in
`src/modules/logger/logger.cpp`. Its executable SHA-256 is
`d0a5fac3ac1557fdfa464e58dd4a8f10b435cce69338961fc78b2b68de0fe189`.
The first four-topic build is retained and was superseded before capture so
the final experiment also includes the native `vehicle_imu` integrator queue.
All 285 tests passed before capture, including missing-generation, timestamp
and post-inhibition controls.

## Two clean unarmed runs

| Result | Attempt A | Attempt B |
| --- | ---: | ---: |
| Original strict score and planned boundary audit | Pass | Pass |
| All transmitted LiDAR poses matched | 510/510 | 511/511 |
| Setpoints with verified clock admission | 1,721 | 1,727 |
| Original strict source IMU samples | 5,001/5,001 | 5,001/5,001 |
| Additional source IMU samples with complete raw and integrated evidence | 281/281 | 289/289 |
| Final rows copied from each of the four IMU topics | 5/5 | 3/3 |
| Guarded sends after the planned inhibition timestamp | 0 | 0 |
| Missing observed estimator reads before or during the combined IMU snapshot | 0 | 0 |
| Observed estimator reads after the snapshot and absent from ULog | 7 | 3 |

Visual odometry had zero rows pending in both final snapshots. The independent
startup audit matched the first pose and every later native publication to the
closed file. All five final queue counts and ULog suffixes matched. The existing
four-topic writer summaries also agreed with both files.

The exact-value tail audit ended at 43.008 and 43.248 simulation seconds,
respectively, selected from native estimator reads before the first IMU
snapshot. The seven and three later observed reads are enumerated in the audit
JSON. The simulator continued publishing during logger shutdown. These rows
fall after the combined IMU snapshot and remain outside the file. The original
strict window and its verdict stayed separate.

## Return to coverage flight

The planned shutdown gate now has two passing unarmed captures. The earlier
restart still has a send with no native decode record during controller loss.
The next ground check is to account for the pre-loss sends and the terminal
interval independently while verifying that the adapter stays inhibited. Then
follow the [recorded flight gates](lidar-admission-results-2026-12-04.md#return-to-coverage-flight)
through clock-aware hover and landing, the 1.5-second moving stop check, and a
fresh flight driven by its own LiDAR map. Coverage performance is still pending.

## Reproduction

Add `--logger-final-topic-drain` to the bootstrap build flags. The retained
build is `output/gazebo/logger-topic-drain-build-2026-12-04-v2`. Run
`gazebo/capture_quiesced_lidar_drain.py --case clean` with the same model files,
this build and a fresh output directory. Run the original measured-LiDAR
scorer, receiver diagnosis, logger-boundary audit, startup audit and admission
audit. Then run `python3 -m gazebo.analyze_final_topic_drain RUN --strict
STRICT_JSON --logger LOGGER_JSON --output NEW_DIRECTORY`. It retains the
exact-value IMU audit in a separate tail directory and preserves the original
verdict. Capture and analysis directories start with `output/gazebo/logger-topic-drain-`.
