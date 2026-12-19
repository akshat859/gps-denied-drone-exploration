# Exact-value IMU evidence through controller loss

The previous abrupt-loss repeat failed the original ULog audit after the final
pre-loss IMU sample disappeared from the file. Its native estimator timestamp
survived, and its exact raw values remained unverified. The
[previous capture and its verdict](abrupt-controller-loss-results-2026-12-04.md)
are preserved.

The isolated SITL build writes separate process-ID records at the raw
Gazebo-bridge publication, primary IMU integrator publication and combined IMU
estimator read. Each stream records contiguous 64-byte records with the native
sample timestamp, values, publication result or read status, and observation
time. The files use the private simulator capture directory and completed
writes reach the running host independently of the ULog writer. This study
tests process loss with the host retained. See the [predeclared protocol](crash-imu-evidence-protocol-2026-12-04.md).

The audit compares the raw float32 values to the original Gazebo feed. It
requires complete native integrator and estimator records through the fixed
pre-loss window and compares all retained ULog overlap. It reports ULog
omissions alongside the original strict score. Unit tests rejected truncated
records, duplicate identity, missing final rows, bad values and late records.
All 294 tests passed before capture.

| Check | Clean planned stop | Abrupt loss A | Abrupt loss B |
| --- | ---: | ---: | ---: |
| Complete native raw, integrator and estimator streams | 5,000/5,000 | 755/755 | 755/755 |
| Source sample stamps absent from the four ULog IMU topics | 0 | 4 | 4 |
| Disagreement where both records are present | 0 | 0 | 0 |
| Original strict score | Pass | Fail | Fail |
| Predeclared exact-IMU experiment verdict | Pass | Fail, additional pose failure | Fail, additional pose failure |

The lost IMU stamps were 25.384 through 25.396 simulation s in A and 26.616
through 26.628 s in B, in 4 ms steps. The new records preserved their actual
raw values, integrator output and estimator input in both runs. All independent
loss and send-admission checks passed. The new experiment's overall verdicts
remain failed because only an IMU ULog omission was permitted and both also
failed the original pose completeness check.

- A retained native decode and successful publication for the missing ULog
  pose, 42.184 wall ms before loss was requested. The original score matched
  255 of 256 poses.
- B matched all 277 pre-request poses. One further local send entered the API
  0.433 wall ms after the loss request and has no native decode record. The
  original score matched 277 of 278 poses. The packet remains unconfirmed.

The [fresh combined pose and IMU protocol](crash-sensor-combined-protocol-2026-12-04.md)
was declared after this diagnosis. These trial files and scores stay separate.
