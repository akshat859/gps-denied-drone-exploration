# Combined ground evidence after abrupt controller loss

The [crash IMU study](crash-imu-evidence-results-2026-12-04.md) retained exact
raw, integrated and estimator values that were missing from ULog. It identified
two distinct pose gaps. One pose was published by PX4 and omitted by ULog. A
different send entered the API after the loss request and has no native decode
record. Those captures and verdicts are preserved.

The [predeclared combined protocol](crash-sensor-combined-protocol-2026-12-04.md)
uses fresh captures with the same binary and the separately qualified clean
baseline. Every pose first sent before the request requires native decode,
successful publication and a position check using offline simulator truth at
the original acquisition timestamp. Native publication after request is checked
when present. Unconfirmed sends in the terminal interval are recorded with their
stage and timing. The original strict ULog scorer still runs independently.

The native evidence binary SHA-256 is
`fcf7a7fa0382df79cc6cd826761472e8333682d83b4d6a8bc7e16bc0456e76b4`. Its three
instrumented call sites and shared evidence header are preserved in the build
folder. The installed executable was verified separately. All 297 tests pass.

| Check | Fresh attempt A | Fresh attempt B |
| --- | ---: | ---: |
| Combined ground evidence | Pass | Pass |
| Original strict ULog score | Fail, missing pose and IMU rows | Pass |
| Poses sent before the loss request with confirmed native publication | 255/255 | 257/257 |
| Native publications checked against actual trajectory | 256 | 257 |
| Maximum native pose error | 1.362 mm | 1.223 mm |
| Source IMU samples with exact native evidence | 755/755 | 755/755 |
| IMU source timestamps missing from ULog | 3 | 0 |
| Sends after latch | 0 | 0 |

In A, one send entered the API 0.534 wall ms after the loss request. The old
PX4 decoded and published it before confirmed exit. ULog lacks that pose and
the IMU stamps at 24.768, 24.772 and 24.776 simulation s. The audit checked
the pose against the same recorded trajectory and recovered exact independent
IMU values for the three timestamps. All overlapping native and ULog values
agree. The original A score remains failed.

In B, all native poses and IMU samples have ULog matches. Both runs latched
before replacement startup and admitted no later pose or mission sends. The
replacement produced no native poses. Neither unarmed stop has an ACK from
the exited controller. Planned shutdown and abrupt loss remain separate.

## Airborne simulator stage

The matched clean baseline and both fresh repeats pass the declared ground
evidence gate. The next simulator flight is the measured clock-aware hover
and landing lifecycle using the existing supervision and reset requirements.
Follow it with the original 1.5-second moving-stop check. The final milestone
remains a fresh flight driven by its own LiDAR map and independently scored
at the unchanged 1,771-of-1,788 coverage floor and original safety margins.

## Reproduction

Use the retained `crash-imu-evidence-build-2026-12-04` and its planned clean
baseline. Run `gazebo/capture_abrupt_lidar_loss.py --case native_restart` with
the same models and a fresh output directory. Run the original measured-LiDAR
scorer, admission audit, abrupt-loss audit, and crash IMU value audit. Run
`python3 -m gazebo.analyze_crash_sensor_evidence RUN --strict STRICT_DIRECTORY
--loss LOSS_JSON --imu EXACT_IMU_JSON --clean CLEAN_EVIDENCE_JSON --output NEW_JSON`.
Outputs are under `output/gazebo/crash-sensor-combined-*`.
