# Clock-aware simulated hover and landing

After the combined ground gate passed, the first clock-aware simulator sortie
armed, climbed, held a steady hover, landed and disarmed. The existing hover
controller used the same live LiDAR measurements. The single I/O owner checked
the native and simulator clocks on every guarded send. It also checked that
the independent estimator reset counters agreed and were fresh at the arm call.
The controller and telemetry were confined to the owned local simulator.

## First clean flight

| Check | Result |
| --- | ---: |
| Original supervised lifecycle score | Pass |
| Independent clock and pose score | Pass |
| Settled hover duration | 8.000 simulation s |
| Minimum settled-hover extra clearance | 0.683 m |
| Maximum settled-hover target error | 0.066 m |
| Native pose publications matched to ULog | 687/687 |
| Maximum LiDAR position error over the flight | 4.420 mm |
| Guarded mission sends with verified admission | 1,918 |
| Raw and integrated IMU samples | 7,517/7,517 |
| Native and independent MAVLink reset counters | 9 and 9 |
| LAND API completion to accepted ACK | 16.168 wall ms |
| Native LAND to AUTO_LAND | 0.016 simulation s |
| LAND API completion to disarm | 13.113 wall s |

All arm and mode commands have matching final admission records. GPS remained
disabled and unfused. The planned logger stop completed after disarm. The
clearance number applies to the settled hover window. Floor contact is recorded
separately in the landing path assessment. No survey or coverage route ran.

The [first clean protocol](clocked-hover-protocol-2026-12-04.md) and
[matched fault protocol](clocked-hover-fault-protocol-2026-12-04.md) retain the
original safety limits.

## Matched clean and diagnostic-fault flights

| Check | Matched clean | Diagnostic interruption |
| --- | ---: | ---: |
| Original lifecycle and independent clocked-pose scores | Pass | Pass |
| Settled hover duration | 8.000 simulation s | 4.000 simulation s |
| Minimum settled-hover extra clearance | 0.684 m | 0.684 m |
| Maximum settled-hover target error | 0.065 m | 0.064 m |
| LiDAR poses matched from actual native publication to ULog | 657/657 | 597/597 |
| Raw and integrated IMU samples | 7,376/7,376 | 6,391/6,391 |
| LAND API completion to accepted ACK | 16.774 wall ms | 17.307 wall ms |
| Native LAND to AUTO_LAND | 0.016 simulation s | 0.020 simulation s |
| LAND API completion to disarm | 12.898 wall s | 13.107 wall s |

The declared observer-only diagnostic interruption triggered `input_silence`.
LAND API dispatch completed 0.402 wall ms after detection. The latch blocked
all further setpoints and mission commands. The estimator kept fusing external
position and reported valid local position through touchdown. The adapter sent
95 independently checked LiDAR poses after mission inhibition to support the
landing. The original IMU input and clock streams remained active throughout.
The planned logger stop passed after confirmed disarm in all three flights.

All 301 unit tests passed. The commanded survey route and coverage benchmark
were outside these stationary trials. The next simulator gate is the bounded
moving fault test under the same clocks, estimator and controller. It must
show an actual sustained stop within the original 1.5 simulation-second limit
before the fresh [map-driven coverage flight](lidar-admission-results-2026-12-04.md#return-to-coverage-flight).

## Reproduction

Use the retained `crash-imu-evidence-build-2026-12-04` and original model files.
The first clean uses `gazebo/capture_clocked_hover.py --case clean`. The matched
pair uses `gazebo/capture_clocked_hover_fault.py` with `--case clean` followed
by `--case diagnostic_silence` and the independently scored `--qualified-clean`
capture. Use fresh output directories. Evaluate with
`gazebo/analyze_supervised_lifecycle.py` and
`python3 -m gazebo.analyze_clocked_hover RUN --lifecycle SCORE_JSON --output NEW_JSON`.
Native logger boundary checks and all capture files are under
`output/gazebo/clocked-hover-*`.
