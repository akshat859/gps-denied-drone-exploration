# PX4 stdout timings and startup evidence

Two unarmed attempts used the same PX4 binary, half-speed world, LiDAR, model,
parameters and live checks. The new host-only tap recorded when the existing
reader requested and returned each line. A sampler measured unread kernel pipe
bytes without consuming them. All **269 tests passed**. See the [predeclared
protocol](diagnostic-pipe-protocol-2026-12-04.md).

| Measurement | Attempt A | Attempt B |
| --- | ---: | ---: |
| Strict score | Fail, 509/510 poses | Pass, 511/511 poses |
| IMU emissions matched to the host trace during the active window | 5,000 | 5,000 |
| Clock emissions matched to the host trace during the active window | 1,888 | 1,902 |
| Maximum IMU emission to line return | 36.000 ms | 27.409 ms |
| Maximum IMU line return to observer receipt | 0.404 ms | 0.184 ms |
| Maximum IMU observer receipt to worker processing | 24.656 ms | 18.565 ms |
| Maximum IMU emission to worker processing | 36.206 ms | 27.563 ms |
| Maximum clock emission to observer entry | 19.432 ms | 23.270 ms |
| Peak sampled unread bytes in a 65,536-byte pipe | 629 | 677 |
| Pipe samples during the active window | 7,441 | 7,400 |

All timings in the table are wall time. Clock observer entry precedes some of
the clock handler's work, so its metric ends at entry. Both runs retained
**5,001/5,001** source IMU samples in the original strict scoring window. The
diagnostic row counts use the host emission window. Neither run latched a
freshness fault. The pipe never appeared full at a sample. Each run had one
line request exceeding 50 ms, at 67.844 and 59.330 ms respectively. All 13 and
11 occupancy samples within those waits showed an empty kernel pipe. The
longest intervals between occupancy samples were 32.103 and 30.458 ms. The
tap does not measure native write duration or bytes already in the text
reader's buffer, and shorter pipe events can fall between samples.

The earlier 435.351 ms reader gap did not recur. On that earlier recording the
independent Gazebo clock reader received 54 frames during the gap, spanning
212 simulation ms with a maximum frame-receipt interval of 12.674 wall ms.
That confirms the simulator and its separate observer continued progressing.
The old run has no pipe occupancy trace, so the cause within PX4's stdout
delivery and its host reader remains open.

## Startup evidence

Every transmitted pose in both new attempts was decoded and successfully
published with valid native lineage. In A, the missing ULog pose was the first
measurement, acquired at **8.000000 simulation s**. Publication succeeded at
8.048000 s with sample timestamp 8.000154 s. The logger added the topic
**147.208 wall ms later**. The strict pose completeness and full pose error
checks therefore failed, even though the maximum error for the matched subset
was **1.147 mm**. In B the logger added the topic 30.998 wall ms after first
publication and ULog retained all 511 poses. Both were ordinary signal-driven
teardowns and lack explicit sampling-exit and writer-stop events.

The resulting next ground check is deterministic capture of the first real
published pose and a repeat of the shutdown boundary audit. A listener's late
subscription and a native packet loss require separate evidence. The prior
[logger and restart diagnoses](logger-boundary-investigation-2026-12-03.md)
remain the record for those cases. These runs were unarmed and establish no
airborne result.

## Reproduction

Use `gazebo/capture_diagnostic_pipe.py` with the preserved
`logger-boundary-build-2026-12-03-v2` binary and runtime, the same models and a
fresh output directory. Run the original `analyze_measured_lidar_clock.py`
scorer, then `python3 -m gazebo.analyze_diagnostic_pipe RUN --output NEW_JSON`.
Run the existing receiver and logger-boundary diagnoses to locate pose gaps.
The two captures, strict and receiver outputs, and the separate audit folder
are under `output/gazebo/diagnostic-pipe-*`. Each audit records the inputs it
used and the capture preserves the sources at run time.
