# PX4 logger boundaries and diagnostic delivery

## Retained diagnostic traces

In the first failed clean trial, the estimator continued emitting diagnostic
records while the host reader fell behind. At the first fault, consecutive
estimator records were emitted **7.952 wall ms** apart, but the corresponding
reader stream had a **435.351 ms** gap around the fault. The estimator worker's
gap was **436.672 ms**. The clock stream independently showed a **12.602 ms**
native emission gap and a **462.985 ms** observer gap around that fault.

| Retained trial | IMU emit to reader, max | IMU reader to worker, max | Clock emit to observer, max |
| --- | ---: | ---: | ---: |
| First clean, strict failure | 427.364 ms | 20.783 ms | 427.280 ms |
| Unchanged clean repeat, strict pass | 31.664 ms | 18.331 ms | 22.613 ms |
| Controlled PX4 restart, strict failure | 15.219 ms | 12.181 ms | 10.981 ms |

On the worst IMU row, 427.364 of 428.900 ms elapsed before the reader's
timestamp. The worker took another 1.536 ms for that row. The measurements put
the main delay upstream of the worker. The retained clocks do not distinguish
stdout backpressure, handling of earlier lines or reader scheduling. The
passing repeat provides the observed comparison for the same configuration.

Run `python3 -m gazebo.analyze_logger_boundaries RUN --output NEW_JSON` for
these timing results. The three machine-readable reports and test log are in
`output/gazebo/logger-boundary-audit-2026-12-03`. The [ground protocol](logger-boundary-protocol-2026-12-03.md)
was declared before new captures, and the [previous strict and native results](pose-receiver-trace-2026-12-03.md)
remain the record for those trials.

## Planned drain follow-up protocol

The first new clean capture passed the strict score with 530 matched poses.
It recorded all four logger registrations and exited with code zero, with no
logger sampling-exit or writer-stop markers. This leaves the logger boundary
audit incomplete for that run. Keep the matched restart on the originally
declared signal-driven path.

For a separate clean experiment, use the same binary and settings. After the
clean unarmed study closes and the existing telemetry tail finishes, issue the
owned simulator client's `logger stop` with a ten-second deadline. Require the
same PX4 process to stay alive through the stop call. Then let the existing
runner stop PX4 and Gazebo. Save the request and completion timestamps and require
the native sampling-exit and writer-stop records to occur between them. Run the
same strict, receiver and logger checks under the original evidence windows.
This experiment tests planned draining when the simulator logger can respond.

## Matched signal-driven clean and restart

The isolated build compiled after correcting an ambiguous source anchor. The
first build attempt stopped before compilation and is retained. The corrected
build adds only `src/modules/logger/logger.cpp` to the prior receiver-trace
candidate. All ten prior candidate source hashes match. The binary SHA-256 is
`07998cad5b814b755e479391dce857dd2dcbc14a33ce75ead7ce77e10c37bf63`.

| Unarmed case | Wire / native decode / publication / ULog poses | Strict result | Logger sampling exit and writer stop |
| --- | ---: | --- | --- |
| Clean, ordinary simulator teardown | 530 / 530 / 530 / 530 | Pass | Missing |
| Controlled process restart | 254 / 253 / 253 / 252 | Fail | Missing for both processes |

In the clean trial, the logger added visual odometry **17.252 wall ms** after
the first successful publication, and the first pose was still present in
ULog. In the restart trial, the logger added visual odometry **122.914 wall ms**
after the first successful publication. That first pose, acquired at
8.336000 simulation seconds, was missing from ULog. Its successful native
publication and the late logger registration were both observed directly.

The last restart-trial pose was sent **0.358 wall ms** after the restart was
requested and before the transport-closure latch. It had no native decode or
publication record. That missing record alone cannot locate the datagram at
shutdown. Both failures remain in the strict score. The two raw IMU sample
timestamps missing from ULog, 25.304 and 25.308 simulation seconds, both appear
at the native estimator input. The estimator trace supplies timestamps only
for this comparison. Exact raw accelerometer and gyroscope values remain
unverified for those samples. The process exit code of zero supplies no evidence
that the logger reached its sampling exit or drained the file writer.

The old PID 369 exited and PID 892 supplied four replacement heartbeats. The
transport remained latched and sent no further pose or mission writes after
inhibition. The LAND API completed in 0.136 wall ms, with no ACK during native
shutdown. The controller stayed unarmed throughout.

## Explicit planned logger stop

The clean planned-stop capture passed the original strict checks with **512/512
LiDAR poses** and **5,001/5,001 source IMU samples** in the original scoring
window. PX4 stayed alive through the 46.460 wall ms client call. Native sampling
exit and writer stop occurred inside that call, **2.201 wall ms** apart. The
closed ULog matched the logger queue's accepted count and first/last publication
timestamps for all four topics. The log held 512 visual-odometry rows and
10,338 rows each for accelerometer, gyroscope and combined IMU. The trace had
zero writer enqueue rejections for those topics. All 512 native pose timestamps
matched both publication and sample time in ULog.

The last accepted combined IMU row had timestamp **43.352 simulation s**.
Estimator reads at **43.356, 43.360, 43.364, 43.368 and 43.372 s** are absent from
ULog even though their host observations preceded sampling exit. Two more reads,
at 43.376 and 43.380 s, followed sampling exit and are also absent. These seven
rows are in the telemetry-only tail after the original score window closed at
42.288 s. Their timestamps remain in the native console and the boundary audit.
These results separate the two shutdown boundaries. An explicit stop drained
the accepted writer queue in this run. The logger still left some upstream
topic samples uncopied. The timing and exact raw values of those unlogged
samples require additional evidence.

## Reproduction and open work

All three new captures, their `*-strict-*` scores, receiver analyses and the
two build attempts are under `output/gazebo/`. The audit folder contains the
predeclared signal-driven protocol snapshot, the boundary JSON files and the
test logs. Use the unchanged measured-LiDAR runner for the signal-driven cases.
For the separate planned case, use `gazebo/capture_logger_planned_drain.py`
with the same build and model arguments, a fresh output and `--case clean`.
After the capture, use `python3 -m gazebo.analyze_logger_boundaries RUN
--with-logger --output NEW_JSON` alongside the existing strict and receiver
analyses. All 266 tests passed, including the missing-record and delayed-reader
controls. All 32 pinned production source hashes and the handoff hash match.

The unresolved ground work is to account for the bootstrap pose and every
shutdown-boundary packet under frozen retries and to separate native stdout
delay from reader scheduling. Planned drain and loss of the controller require
separate evidence. Airborne qualification remains gated on the ground checks.
