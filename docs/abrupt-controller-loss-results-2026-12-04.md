# Abrupt controller loss in unarmed simulation

The [planned shutdown study](logger-topic-drain-results-2026-12-04.md) qualified
an explicit stop while PX4 could respond. This experiment uses the same isolated
binary and clocks. It cuts only the owned, verified-unarmed PX4 process while
the adapter is active, waits for the adapter's own stop attempt, and starts a
replacement on the original Gazebo model. See the [predeclared loss protocol](abrupt-controller-loss-protocol-2026-12-04.md).

Each send is matched to the final admission proof. The separate loss audit
uses the recorder's process-loss request and latch times to distinguish sends
completed before loss, sends in the terminal interval and any sends after the
latch. The original scorer still requires full ULog evidence. All 289 tests
passed, including simulated gaps before and during loss and the final IMU
sample at the original pre-injection boundary.

## Two simulator runs

| Result | Attempt A | Attempt B |
| --- | ---: | ---: |
| Independent loss-response verdict | Pass | Pass |
| Original strict ULog score | Pass | Fail, final IMU sample absent |
| Pre-loss poses decoded, published and logged | 257/257 | 256/256 |
| Setpoints with verified admission | 262/262 | 262/262 |
| Native estimator reads in the pre-injection IMU window | 755/755 | 755/755 |
| Raw-value and integrated IMU rows in ULog | 755/755 | 754/755 |
| Loss request to native transport fault | 0.958 wall ms | 0.977 wall ms |
| Fault detection to LAND API completion | 0.170 wall ms | 0.250 wall ms |
| Replacement heartbeats while inhibited | 4 | 4 |

The adapter latched before the replacement started in both runs. The sends
all completed before loss was requested. There were zero pose and setpoint
sends during the terminal interval and after the latch. The replacement
decoded and published zero LiDAR poses. No LAND acknowledgement was recorded
after either process loss. Both PX4 instances were unarmed.

In attempt B the final sample of the original pre-injection window,
**25.408 simulation s**, is absent from ULog in all four IMU topics. The native
estimator recorded reading it **36.809 wall ms before** the loss request with
4 ms integration intervals. Exact raw values for the missing row remain
unverified. The original strict failure is retained. The independent verdict
also retains every received timestamp, both original ULogs and the empty
terminal send lists. These trials demonstrate the observed fail-closed ground
response. The exact-value crash-boundary evidence is still incomplete in B.

## Remaining gate before airborne qualification

Keep the planned logger drain and the abrupt-loss test separate. Add evidence
that survives sudden process loss for the actual raw PX4 accel and gyro
publications at the crash boundary. The existing native estimator trace
already supplies the integration timing. Audit that new evidence against
Gazebo values and the declared pre-loss window in fresh captures, alongside
the original scorer. The old strict verdicts remain in the record.

Once that ground evidence is complete, the next simulation is clock-aware
hover and landing, followed by the moving stop check and the fresh
[map-driven coverage flight](lidar-admission-results-2026-12-04.md#return-to-coverage-flight).

## Reproduction

Run `gazebo/capture_abrupt_lidar_loss.py --case native_restart` with the same
`logger-topic-drain-build-2026-12-04-v2` binary, models and a fresh output
directory. Run the original strict scorer and receiver diagnosis plus the
admission audit. Then run `python3 -m gazebo.analyze_abrupt_lidar_loss RUN
--strict STRICT_DIRECTORY --admission ADMISSION_JSON --output NEW_JSON`.
The captures, strict verdicts and separate loss audits are retained under
`output/gazebo/abrupt-controller-loss-*`.
