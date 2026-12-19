# Measured LiDAR and clock-aware admission — 3 December 2026

The experimental adapter now feeds the **existing live LiDAR pose producer**
through the native-clock gate. Corrected clean and guard-clock-rewind ground
trials pass. Two actual PX4 process-restart trials keep commands inhibited but
**fail the complete-delivery evidence audit**. This is not an airborne lifecycle
qualification, stopping correction or new coverage result.

All **105 focused preflight tests pass**. Every corrected capture uses identical
frozen capture sources, the same candidate executable, room, model, parameters
and half-speed simulator configuration. Arming is disabled in both the controller
and transport. There are no hardware runs.

## Measurement path

`UnarmedLidarController` inherits the existing live multi-elevation LiDAR and
attitude-based odometry pump. Ground-truth poses are read only afterward for
evaluation. The synthetic pose callback from the preceding protocol is explicitly
disabled; the controller thread owns measured pose feeding.

Only at the transport boundary, add the existing five-second remote clock epoch
to the original scan-acquisition timestamp. Position, frame, covariance and the
production odometry calculation remain unchanged. PX4's normal TIMESYNC conversion
must recover the acquisition time. The adapter records scan time, remote sample
time, actual wire position, native session/sequence and host transmission time.
The offline evaluator joins each wire packet to its actual scan, submitted pose
and native `vehicle_visual_odometry` record using time and all three coordinates.

Both pose admission and mission access retain the native convergence/freshness
gate, observed-clock guard and existing IMU supervisor. Queue entry, transmission
and route entry recheck admission. Acquisition age remains at most 180 simulation
ms; timestamp conversion error must be within 8 ms. The native 500-update
convergence requirement, 10 ms RTT rejection, 100 wall-ms delivery freshness and
250 wall-ms silence rules remain unchanged.

Unarmed zero-position setpoints exercise the actual inherited transmission path;
they are not flown goals or planner-selected routes. Before clock qualification,
pose attempts are withheld. Sensor fusion can then settle before the combined
mission gate opens after the existing IMU warmup.

## Independent results

| Unarmed trial | Native pose matches / transmitted | Max conversion error | Max verified static pose error | Detection to LAND API | LAND ACK | Full audit |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Corrected clean | 511 / 511 | 281 µs | 1.26 mm | — | — | Pass |
| One guard-clock rewind | 279 / 279 | 81 µs | 1.43 mm | 0.495 ms | 31.252 ms | Pass |
| Actual PX4 restart | 257 / 258 | 108 µs | 1.64 mm* | 0.262 ms | None | **Fail** |
| Actual PX4 restart, repeat | 255 / 257 | 87 µs | 2.22 mm* | 0.387 ms | None | **Fail** |

*Only the matched measurements have verified pose errors. The unchanged 150 mm
pose-error check also requires every transmitted measurement to be verified; it
fails in both restart trials because evidence is incomplete, not because an
observed error exceeds 150 mm. These are static ground results, not moving pose
accuracy measurements.

The clean study preserves all 5,001 source IMU packets across its 20-second active
window. The rewind study preserves all 1,506 packets through study closure.
Both pass the original raw-value, timestamp, integration and estimator-input
audits, with no oversized integrations or omitted packets. Native ULogs report
no dropouts. GPS remains disabled and unfused; external position is fused before
the fault. Clean setpoint writes total 1,752; the rewind case records 263.

## What the rewind demonstrates

Three simulation seconds after the combined gate opens, exactly one observed
clock sample is presented to the guard one second backward. Raw simulator clock,
world time and sensor acquisition times remain unchanged and monotonic. The
clock rewind is the first fault, inhibits all later mission and pose writes,
rejects further route entries and issues one accepted unarmed LAND. Many later
normal clock observations cannot reopen the session.

This is deliberately **one backward guard observation**, not a reset of Gazebo's
world clock, the sensor stream or an airborne estimator.

## Actual native restart: inhibition works, delivery proof fails

In each restart trial, the collector stops only its owned PX4 process, retains
the continuing Gazebo world and sensors, and starts the same executable attached
to the existing model. Old and replacement PIDs differ. Two separate ULogs and
both native console streams are retained. Replacement heartbeats and a new
native supervisor-start record establish that the replacement process is alive.

EOF from the old native clock stream latches `native_clock_transport_closed`.
Neither run transmits a mission or pose message after inhibition; repeated route
attempts remain rejected. LAND API calls complete within the existing 50 ms
bound. No LAND ACK is received while the native receiver is intentionally being
stopped; this protocol predeclares that an ACK is not required for the restart
case. An API call alone does not establish command acceptance or physical landing.
Replacement heartbeat recovery cannot reopen the gate. A new converged native
clock session is not established or claimed.

The stricter packet audit still fails, and its original results are preserved:

* First restart: one wire pose lacks a native ULog match. It was sent 41.291 wall
  ms before the restart request. The old log's last raw IMU sample is 24.964 s;
  six subsequent 4 ms source samples through the declared pre-injection endpoint
  at 24.988 s are absent. There are no interior gaps in the matched raw sequence.
* Repeat: the first transmitted pose during bootstrap, acquired at 7.736 s,
  lacks a match; it was sent 34.321 wall seconds before injection. The first
  recorded native pose instead corresponds to the next acquisition at 7.800 s.
  Another unmatched pose, acquired at 24.800 s, was sent 0.254 wall ms after the
  injection request but before native EOF was detected and admission latched.
  One raw IMU source sample at 24.828 s is absent after the last logged sample
  at 24.824 s. There are no interior gaps in the matched raw sequence.

The restart IMU audit ends one 4 ms step before the recorded injection time and
does not join two native process epochs. Even this pre-injection window is not
fully evidenced by the old ULog. Neither a zero-dropout log nor a successful
local MAVLink send proves that every receiver publication was recorded. The
startup gap could involve reception, publication or the logger's initial topic
subscription; the current evidence does not distinguish them. Shutdown-tail
location likewise does not prove delivery or loss. Do not trim these packets,
shorten the scored window retrospectively or promote either failed trial.

## Preserved reporting failure and audit scope

The first clean capture completed unarmed with an OPEN gate, but its custom
observer lacked the controller reference needed to write the final study report.
Its `failure.json`, raw recordings and source snapshot are preserved; it is not
used as a clean prerequisite. The common collector now binds that reference,
and the corrected clean capture passes independently.

The unarmed controller disables pose feeding at declared study closure so its
telemetry-only logging tail cannot initiate new pose work. Clean clock readiness
is evaluated at recorded closure, not after the unscored tail expires. For fault
trials, external-position fusion is checked before injection; stopping pose input
after a clock fault does not imply continued valid airborne navigation. Both
native logs are copied to their separate relative paths rather than assigning
an ambiguous canonical `flight.ulg` after restart.

## Reproduction and retained evidence

Capture with a fresh output directory:

```sh
python3 gazebo/capture_measured_lidar_clock.py \
  --build output/gazebo/native-clock-confirmation-build-2026-12-03 \
  --models output/gazebo/lidar-east-wall-second-view-2026-11-24/models \
  --output output/gazebo/CHOOSE-NEW-NAME --case clean
python3 gazebo/analyze_measured_lidar_clock.py output/gazebo/CHOOSE-NEW-NAME \
  --output output/gazebo/CHOOSE-NEW-ANALYSIS
```

After a separately scored matching clean baseline, use `--case clock_rewind` or
`--case native_restart`. Do not run heavy analysis while captures are active.
The preserved capture and analysis pairs are:

* `measured-lidar-clock-clean-2026-12-03-v2` and
  `measured-lidar-clock-clean-analysis-2026-12-03-v2`.
* `measured-lidar-clock-rewind-2026-12-03` and
  `measured-lidar-clock-rewind-analysis-2026-12-03`.
* `measured-lidar-clock-native-restart-2026-12-03` and
  `measured-lidar-clock-native-restart-analysis-2026-12-03`.
* The same restart names with `-repeat` appended.

All are under `output/gazebo/`. The original incomplete clean capture omits the
`-v2` suffix. Preflight evidence is in `measured-lidar-clock-preflight-2026-12-03-v3`.
The executable remains SHA-256
`ef42caf38ecd2418affe2976899a1bb0ae3512926b25e329de460c3dd29dd344`.

`gazebo/check_measured_lidar_clock.py` checks prior archive hashes, the 32 pinned
production files, preserved handoff, installed PX4, identical corrected capture
sources/configurations, all four original results, retained failures and process
cleanup. Its corrected evidence archive is `measured-lidar-clock-evidence-2026-12-03-v2`.
The initial checker's `case`-key assumption error and source are preserved in
the unsuffixed evidence folder; the case-independent capture protocol is intact.
**Integrity validation is separate from experiment qualification:** a complete,
accurately preserved record can contain failed experiments. The small source ZIP
and hashed manifest do not replace the full recording bytes; preserve all output.

## Next justified work

Add observation-only native receiver/publication evidence that independently
distinguishes an absent incoming packet, an unpublished pose and a missed ULog
record, including initial topic advertisement and shutdown. Keep the production
runner and timing/filter decisions unchanged. Repeat a frozen clean/restart pair
with predeclared observation boundaries and preserve every in-flight packet;
planned shutdown and unexpected process loss need distinct acceptance criteria.
Do not make the failed result pass by excluding the discovered gaps.

After that evidence supports qualification, test the measured clock-aware
airborne lifecycle, then repeat the original moving diagnostic-loss experiment
with healthy navigation. It still must confirm speed at most 0.03 m/s for 0.5 s
within 1.5 simulation seconds, with the same 0.150 m displacement, tracking and
actual-clearance requirements and confirmed 0.65 m flight/descent envelope.

The fixed 1,788-cell denominator, classification evidence, negative beam-cell
regression, 3 m sections and 24-section mission budget remain intact. Best
historical passing coverage remains **1,785/1,788 (99.83%)**; no historical flight
is recertified against this newly enforced clock contract. Consistent 99%+ is
the floor while maximizing honest current confirmations. Neural acceleration,
safe speed increases and cooperative recognition/tracking remain later phases.
