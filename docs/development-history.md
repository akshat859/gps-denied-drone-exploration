# Indoor LiDAR inspection

This project develops a small quadcopter that can map and inspect an unfamiliar indoor space without GPS. It starts with repeatable Python experiments and progresses to PX4 and Gazebo flight simulation, then a supervised indoor hardware demo.

For continuation, read the [refreshed project handoff](docs/handoff-prompt.md)
first for current goals, evidence, blockers and the integration sequence.
Dated reports below retain their historical scope.

**Current direction:** consistently achieve **99%+ current confirmed coverage**
while continuing to maximize honest coverage within the safety limits and
mission budget. The percentage is a qualification floor, not a cap or an
automatic stopping rule. In the fixed 1,788-cell reference room, the floor is
1,771 confirmed cells. Retain all evidence thresholds, clearance checks and
explicit disputed/unknown regions. Prior references to mandatory 100% coverage
are historical. See [current goals, startup direction and validation roadmap](docs/project-direction.md),
which also prioritizes later neural decision acceleration and safe speed
increases before recognition or cooperative tracking. The original handoff
prompt and experiment records remain preserved.

## Run the experiments

From the repository root, use Python 3.10 or newer. The experiments use the standard library. On Ubuntu, use `python3` in place of `python`.

```sh
python -m drone_inspection.stage1
python -m drone_inspection.frontier
python -m drone_inspection.multilevel
python -m unittest discover -v
```

Each experiment supports `--output <directory>`. The default `output/` directory is ignored by Git. Open the SVG reports in a browser.

| Directory | Contents |
| --- | --- |
| [`drone_inspection/`](drone_inspection/) | Python sensor model, coverage mapper, planner, and experiments |
| [`gazebo/worlds/`](gazebo/worlds/) | Known-wall calibration scene and two 3D inspection layouts |
| [`tests/`](tests/) | Repeatable checks for sensing, planning, and coverage |
| [`docs/`](docs/) | [PX4 and Gazebo setup and flight checks](docs/px4-gazebo.md), [ParaView trajectory walkthrough](docs/paraview.md), [project handoff prompt](docs/handoff-prompt.md) |

## Fixed-height coverage

The experiment models one quadcopter at 1 m altitude in a branched floor plan. It takes 180 ideal LiDAR measurements at each of six scripted poses. Each beam reports a range of up to 5 m and whether it hit a wall. Two poses are revisited to exercise repeat coverage. Poses are exact and motion between stops is modeled as a straight line. The run saves its map to `output/report.svg` and its beam log to `output/scans.csv`.

1. The synthetic sensor casts rays from the vehicle pose. Each ray stops at its first wall intersection or at the sensor's maximum range.
2. The mapper adds vehicle yaw to the beam bearing and projects the measured range into the map. It counts each 0.5 m grid cell crossed by at least one beam once per scan. A ray touching only a cell corner contributes no observation to that cell.
3. Motion updates a separate set of traveled cells. The reference floor plan is used by the synthetic sensor and for scoring. The mapper receives only a pose and ranges.

The denominator is the **252 modeled interior floor cells**, each with an area of 0.25 m². This is the total floor area of the test layout, so the denominator includes cells still occluded or missed at the end of a run. The first scan sees 85 cells. The six-scan route sees 234 unique cells (92.9%), leaves 18 unknown, and produces zero observed cells outside the reference floor. Of the observed cells, 228 appear in multiple scans. The scripted path crosses 27 cells.

The verification checks include a known wall range at a nonzero vehicle yaw, a cell within range that stays unknown until the quad looks around a corner, an identical scan that increments repeat counts without adding area, and a comparison of the route and observed cells against the reference floor.

## Frontier exploration

A frontier is an observed free cell with an unknown neighbor. The planner marks the cells immediately behind LiDAR hits as occupied in this grid-aligned layout. A breadth-first search finds the nearest reachable unscanned vantage point one cell back from a frontier. Each route cell and its four edge neighbors must already be observed free before departure. That rule reserves about 0.35 m of geometric clearance from occupied or unknown cells for axis-aligned, center-to-center travel on the 0.5 m grid. The planner uses accumulated scans and exact simulated poses. Reference walls and floor cells are used by the simulator and to score coverage and clearance.

Both runs start at the same pose with limits of six scans and 22 m of travel, matching the original scripted route. The frontier run stops when it runs out of scan budget or has no reachable unscanned vantage point within the remaining distance. The reference run produced these results.

| Run | Unique coverage | Scans | Distance | Cells observed multiple times | Minimum wall clearance |
| --- | ---: | ---: | ---: | ---: | ---: |
| Scripted | 234/252 (92.9%) | 6 | 22 m | 228 | 1.250 m |
| Frontier | 252/252 (100%) | 5 | 21 m | 230 | 0.354 m |

The frontier run observed every floor cell by scan four at 17.5 m. Its fifth scan added no coverage because a remaining frontier faced an unmapped patch beyond a wall. Both runs produced zero observations outside the modeled floor. These results use one layout and ideal sensing. Clearance measures the simulated vehicle's centerline, so a flight-dynamics trial still needs to account for the airframe and tracking error.

`output/frontier/report.svg` shows the actual grid route. `output/frontier/decisions.csv` records each scan location, the cumulative distance and mapped cell count, and the waypoints used to reach it. `output/frontier/scans.csv` records individual beam measurements.

## Variable-height survey

The [3D inspection room](gazebo/worlds/multilevel_inspection.sdf) is 10 × 8 × 3 m and contains a floor-mounted platform and an overhead beam. Both scripted routes use 12 horizontal LiDAR scans at the same XY positions. The fixed-height run stays at 0.75 m. The variable-height run scans at 0.75 m, 1.75 m, and 2.25 m. It adds 1.5 m of vertical travel. The experiment reads obstacle geometry from the same scene file intended for Gazebo.

| Survey | Free voxels observed | Scans | Distance |
| --- | ---: | ---: | ---: |
| Fixed height | 296/1,824 (16.2%) | 12 | 72.5 m |
| Variable height | 924/1,824 (50.7%) | 12 | 74 m |

The denominator is the entire modeled free volume in 0.5 m cubes, including altitude layers with zero scans. Each horizontal scan contributes evidence only to the bin containing its altitude. The result measures which voxels a ray crossed. Coverage is scored against room geometry after the run. Both runs reported zero occupied voxels as free in this idealized model. See `output/multilevel/report.svg` for the flown slices and `output/multilevel/summary.csv` for the counts.

## Project roadmap

1. **Verify the simulated inspection baseline.** Two continuous PX4/Gazebo flights completed the same altitude-changing route. After requiring free-space rays to cross voxel interiors, the maps observed 45.8–46.6% of reference free volume with zero occupied voxels marked free in this room. The [simulator runbook](docs/px4-gazebo.md) records clearance, reproduction commands, and options for video.
2. **Fly increasingly complex 3D runs.** PX4 flew successive planner-selected legs and a 0.50 m grid-level climb in the partitioned room. The climb passed clearance and tracking checks and began 0.544 simulation seconds after the first changing vertical setpoint under the trial's motion criterion. Reusing scan evidence gave identical maps to full replay. The altitude trial restricted the second leg to vertical candidates to isolate climb behavior.
3. **Evaluate GPS-free navigation — in progress.** The best passing single flight remains **1,785/1,788 modeled-free voxels (99.83%, or 223.125/223.5 m³)**. The latest completed trial, `lidar-east-wall-combined-verification-2026-11-28`, is **rejected**: its original full score failed the unchanged 0.150 m clearance requirement. It finished at **1,763/1,788 (98.60%)**, below the preceding passing trial at 1,776/1,788 (99.33%). It completed all 24 sections, reached 11/11 goals, retained zero ever-false-free cells, and landed and disarmed. All five verification visits confirmed their predicted targets, including three capped exploration detours, but the overall coverage regressed. Minimum scored moving-segment clearance was 0.135242 m; an additional settled-hover audit found 0.105997 m. Six oversized IMU packets remained despite half-speed execution. All 144 tests and the preflight seven-capture replay passed 151 checkpoints and 144 candidate routes; those proposal checks did not guarantee adequate clearance along actual motion. The candidate remains experimental and off by default. Resolve the timing/clearance issue before another coverage flight. See the [rejected flight and exact diagnosis](docs/combined-verification-2026-11-28.md), [preceding passing flight](docs/history-half-speed-2026-11-28.md), and [runbook](docs/px4-gazebo.md). The fixed denominator, classifier thresholds, tracking/clearance checks, recordings and handoff prompt are preserved. Known launch origin, grid-aligned surfaces, new-layout robustness, general SLAM, onboard compute and hardware flight remain limitations or unverified work.
4. **Establish repeatability and improve speed.** The new floor is 99%+ confirmed coverage, with higher coverage still valuable. Existing passing development flights exceed it, but a frozen repeatability batch and held-out layouts remain to be demonstrated. Resolve timing and actual clearance first, profile the mapping/planning pipeline, then compare conventional improvements and a bounded neural viewpoint-ranking policy. Measure decision-latency reduction separately from flight-speed gains; preserve deterministic validation and fallback. See the [current protocol and neural phase](docs/project-direction.md).
5. **Build and test one quad.** Size a simple 3D-printed frame around the flight controller, sensor, compute, and battery. Keep software interfaces portable across airframes. Bench-test the electronics and sensors, verify manual hover, then work up to a supervised indoor inspection; host-side simulation does not establish onboard readiness.
6. **Add recognition or observe a cooperative test quad later.** After the repeatability and performance work, define a separate recognition/tracking experiment. A visual marker can identify the cooperative quad and support time-stamped position logging while the inspection quad follows its own route. Measure position error, track loss and recovery; start with labeled simulation data.

The [28 November predictor audit](docs/blind-channels-2026-11-28.md) preserves the
earlier offline channel correction and its exact failed-view reconstruction.
The [subsequent surface/timing investigation](docs/surface-normal-and-imu-timing-2026-11-28.md)
records the rejected broad normal veto, narrower history policy, IMU timing-clamp
mechanism, unarmed comparisons, and focused flight probes. The completed coverage
trial is reported separately above. The handoff prompt and original archives
remain unchanged.

The [view-stability continuation](docs/view-stability-2026-11-28.md) records the
offline predictor prototype, 139 passing tests, seven-sequence route audits,
earlier verification opportunities, and the preserved combined-sample failure.
It reports no new flight or coverage gain.

The [combined-pose and early-detour experiment](docs/combined-verification-2026-11-28.md)
adds the stronger candidate check and capped exploration interruptions, then
records the rejected fresh flight, its clearance excursions and the unresolved
IMU timing problem. The best passing coverage record is unchanged.

The [29 November unarmed timing investigation](docs/imu-delivery-2026-11-29.md)
reproduces a 36 ms integrated IMU packet during a controlled PX4 pause while
Gazebo keeps producing 4 ms measurements. Exact sensor-value matches find no
raw timestamp distortion in these captures, and native estimator-interface
checks reproduce the integration-time inconsistency. Sample consumption and
queue handling need further isolation before a correction or clearance pass
can be claimed. No new coverage flight was performed; best passing coverage,
safety requirements, production code and the handoff prompt remain unchanged.

The [subsequent queue comparison](docs/imu-queue-comparison-2026-11-29.md)
isolates raw sample loss from catch-up bundling. Larger queues alone still
produce a 60 ms estimator input after a controlled pause. An isolated ordered
processing candidate delivers all 3,751 source samples through the traced
subscribers and estimator as 4 ms packets without gaps or relay omissions.
It remains an unarmed-tested candidate outside the production runner; varying
motion, repeated pauses, a normal isolated build and actual-clearance validation
are still required before another coverage flight.

The [normal-build and repeated-pause continuation](docs/imu-repeated-pauses-2026-11-29.md)
completes a normal isolated PX4 build and twelve native changing-input checks.
Repeated unarmed pauses produce no oversized candidate packets, but the final
repeat omits one 4 ms packet between the integrator and estimator alongside a
native accelerometer timeout. The candidate therefore fails complete delivery
and remains outside the flight runner. The next task is to isolate that relay
and validity decision while preserving freshness checks; clearance and reliable
99%+ coverage are not yet revalidated.

The [relay-timeout diagnosis](docs/imu-relay-timeout-2026-11-29.md) directly traces
the remaining rejection to PX4's unchanged 40 ms sensor-voter timeout. A clean
observational run is preserved, and a controlled unarmed delay reproduces six
stale-packet rejections without a consuming bookkeeping copy. An offline latched
integrity monitor detects the preserved gap and keeps the fault after recovery;
it is not yet connected to flight control. Live fault reporting and simulated
stop/landing behavior must be validated before the clearance and coverage trials.

The [1 December live diagnostic supervisor](docs/live-imu-supervisor-2026-12-01.md)
keeps the clean unarmed case open and latches on both an injected native sensor
timeout and diagnostic-feed silence. Each fault produces one acknowledged
unarmed landing command, and diagnostic work stays inhibited after data recover.
All 23 focused tests pass. This does not validate an airborne maneuver: the
silence case has a 159 ms detection-to-command delay, and the opt-in supervisor
still needs a direct connection to the offboard lifecycle before controlled
flight-response and actual-clearance qualification. Best passing coverage remains
99.83%; the denominator, production flight code and historical scores are unchanged.

The [opt-in offboard adapter continuation](docs/offboard-supervision-2026-12-01.md)
connects that latch to the inherited Hover setpoint pump and route-entry gate
through an independent MAVLink I/O owner. An initial complete batch failed after
synchronous audit writes delayed processing and dispatch. Separating the writer
allowed all four repeated unarmed cases to pass the same declared checks:
clean input stays open; native failure, diagnostic silence during a blocked main
loop and an actual owned-controller exit inhibit further routes. Native/silence
dispatch takes 0.172/0.599 ms, with accepted ACKs in 30.904/26.452 ms. All 35
focused tests pass, and every attempt is preserved. Full mission startup,
arming/reset behavior, airborne response, mode transitions and actual clearance
remain to be qualified before another coverage flight. The best passing coverage
and historical production runner remain unchanged.

The [full supervised simulator lifecycle](docs/supervised-lifecycle-2026-12-01.md)
now exercises LiDAR pose feeding, startup/arming, steady hover and landing through
the opt-in adapter. A qualified clean trial retains 0.687 m minimum steady-hover
extra clearance; a diagnostic-feed-loss trial retains 0.685 m before the fault,
enters AUTO_LAND 0.024 simulation seconds after the native command, and reports
disarm after 12.4 wall seconds. Both reset counters remain 9, and the two active
studies deliver all 7,406/6,626 source IMU packets through the estimator input.
The initial missing-stream capture and original validator failure remain
preserved; the separate refined response audit passes. All 47 distinct focused
tests pass. Moving-segment clearance and actual-invalid-navigation recovery
remain unqualified; no new coverage flight was performed. Best passing coverage
remains 99.83%, with the fixed denominator and historical production code intact.

The [map-guarded movement continuation](docs/supervised-motion-2026-12-01.md)
records three matched clean/interruption pairs for a scripted 0.5 m segment.
All three clean flights pass, with same-flight confirmed flight/descent envelopes
and zero ever-false-free cells. All three moving interruption trials **fail**
the unchanged 1.5 simulation-second sustained-stop deadline: 2.708 s originally,
2.752 s with one private simulator gain change, and 2.020 s with that gain and
half peak setpoint speed. The slower trial limits post-command displacement to
0.0365 m, but remains unqualified. All 59 focused tests pass. Preserve these
failures and investigate the recorded landing handoff before another coverage
flight. No candidate is promoted; production files, recordings, the handoff
prompt and best passing **1,785/1,788 (99.83%)** coverage remain unchanged.

The [landing-response diagnosis](docs/landing-response-diagnosis-2026-12-01.md)
adds 84 offline native trajectory-component cases and an observation-only matched
simulator pair. The clean flight passes; the moving interruption again fails
physical stopping at 2.020 s. Newly logged processed controller velocity requests
meet the diagnostic stop criterion at 0.900 s and estimated velocity at 1.052 s,
while actual motion takes longer. During the return, velocity estimation
understates actual speed across the stopping threshold. This narrows the next
investigation to estimation and control response without proving a corrective
gain or estimator change. All 65 focused preflight tests pass. No control change
is promoted, and the coverage flight remains deferred with the same safeguards.

The [measurement-time investigation](docs/odometry-measurement-time-2026-12-01.md)
confirms that the current unsynchronized MAVLink receiver replaces supplied
odometry acquisition time with receive time. A corrected unarmed test matches
84/84 packets; every 40/80 ms aged probe loses its measurement age. This is a
failed timestamp contract, not a flight pass. Five-recording analysis also finds
that a simple velocity time shift does not explain the return response. All 75
focused tests pass. Next implement and qualify clock synchronization in the
opt-in adapter while unarmed before another airborne qualification. Historical
scores, recordings, production code and the handoff prompt remain preserved;
best original passing coverage remains 99.83%, without recertifying old flights
against this newly identified contract.

The [3 December synchronized ground tests](docs/synchronized-odometry-2026-12-03.md)
now preserve acquisition time through normal native TIMESYNC. With an observed
simulator clock five seconds ahead of PX4, 42/42 clean probes convert within
45 microseconds; 22/22 probes before an injected clock-feed loss convert within
27 microseconds. Clock loss latches at 250.936 wall ms, and healthy recovery does
not resume feeding. All 84 focused tests pass. Native convergence is verified
from ULog afterward; live convergence confirmation and airborne arming/route-gate
integration remain next. No airborne run, stopping qualification or production
promotion follows from these ground tests. Best original passing coverage remains
99.83%, with the denominator and previous evidence unchanged.

The [native-confirmation command-gate continuation](docs/native-clock-command-gate-2026-12-03.md)
now requires direct live PX4 convergence, a fresh observed clock and healthy IMU
supervision before mission access. Queue entry, transmission and route entry all
recheck admission. Corrected clean, native-confirmation-loss and actual clock-reader
restart cases pass unarmed: 685/685 transmitted poses match, with at most
132 microseconds of conversion error. Faults dispatch accepted unarmed stops in
0.296/1.741 ms and stay latched after recovery. All 98 focused tests pass. The
initial fail-closed run and original validator result remain preserved. Next
connect the real LiDAR lifecycle, verify further restart/rewind behavior unarmed,
then requalify airborne stopping; no airborne or coverage pass is claimed here.

The [measured-LiDAR clock continuation](docs/measured-lidar-clock-2026-12-03.md)
connects the unchanged real LiDAR pose producer to native clock admission.
Corrected clean and one-observation clock-rewind cases pass unarmed, matching
790/790 transmitted measurements with at most 281 microseconds of conversion
error. Two actual PX4 process-restart trials keep commands inhibited but **fail**
complete-delivery audits: missing native pose records and shutdown-tail IMU
records remain unresolved, including a separate initial-pose gap in the repeat.
All 105 focused preflight tests pass. All captures and failed scores are retained.
Next separate native reception/publication from logging gaps before airborne
qualification. No stopping fix, production promotion or new coverage is claimed;
the best historical passing result remains 99.83%.

The [native receiver trace](docs/pose-receiver-trace-2026-12-03.md) now separates
publication from logging: all 259 restart-trial poses reach native decoding and
successful publication, while the first is missing from ULog. Five IMU timestamps
absent from the shutdown log appear at estimator input. The strict score stays
failed. A clean repeat passes 509/509 poses; the first clean attempt fails real
diagnostic freshness and is retained. All 110 focused tests pass. Logging
readiness/drain and diagnostic delay remain open before airborne qualification.
The handoff was refreshed at the user's request; its prior version is preserved.

The [logger boundary investigation](docs/logger-boundary-investigation-2026-12-03.md)
localizes the earlier diagnostic delay ahead of the observer worker and directly
records late visual-odometry registration in a new unarmed restart. The restart
fails the strict score at 252/254 matched poses. A separate clean planned logger
stop matches all four topics at the writer boundary and passes the original
score with 512/512 poses. Seven later estimator reads remain outside the ULog
in the telemetry tail. All 266 tests pass. Restart evidence and diagnostic
delivery remain open before airborne qualification.

The [4 December stdout timing study](docs/diagnostic-pipe-results-2026-12-04.md)
adds a passive host reader and pipe trace. Two unarmed attempts stayed within the
existing freshness limits. One passed with 511/511 poses. The other failed at
509/510 because the logger registered the topic after the first native
publication. The earlier long reader stall did not recur. All 269 tests pass.

The [first-pose startup experiment](docs/pose-bootstrap-results-2026-12-04.md)
advertises the topic early in isolated SITL. Both clean runs and the controlled
restart retain their first real published pose. Both planned logger stops match
the writer boundary for all four audited topics. The strict verdicts remain
one clean pass, one clean clock-evidence failure and one restart packet-evidence
failure. All 276 tests pass.

The [command admission study and return-to-flight gates](docs/lidar-admission-results-2026-12-04.md)
record the actual clock view checked at final send admission. Two clean unarmed
trials and one clock-guard rewind pass the original strict score and new proof
audit. Shutdown boundary evidence comes next, followed by clock-aware airborne
hover and landing, the moving stop test and a fresh map-driven coverage flight.

The [planned logger shutdown study](docs/logger-topic-drain-results-2026-12-04.md)
passes twice unarmed. The final drain captured every queued sample across all
five checked topics, with zero guarded sends after inhibition. Exact source IMU
evidence covers another 281 and 289 samples through the declared boundary.
Controller-loss evidence remains the next ground gate before airborne checks.

The [abrupt controller-loss study](docs/abrupt-controller-loss-results-2026-12-04.md)
passes fail-closed checks twice unarmed. All 513 emitted poses matched native
reception, successful publication and ULog. One run still fails the original
strict score at 754/755 IMU rows. The last sample reached the native estimator
before loss, and its exact raw values are absent from ULog. This is the
remaining ground evidence gap before the clock-aware airborne checks.

The [combined crash-evidence study](docs/crash-sensor-combined-results-2026-12-04.md)
closes that ground gate with two fresh unarmed passes. Exact native IMU records
survive process loss, and all 513 native pose publications were matched to
simulator truth within 1.4 mm. One original strict ULog score remains failed
with independently accounted omissions. The next simulator stage is
clock-aware hover and landing, followed by the moving stop check and coverage.

The [clock-aware simulator flight study](docs/clocked-hover-results-2026-12-04.md)
passes two clean takeoff, hover and landing flights and a matched diagnostic-loss
landing. The fault inhibits further mission sends, preserves valid LiDAR-based
navigation through touchdown and ends with confirmed disarm. Across the three
flights, all 1,941 LiDAR publications match ULog. The moving stop check is the
next simulator gate before a new coverage flight.

The [clock-aware moving fault probe](docs/clocked-motion-results-2026-12-04.md)
passes the clean segment and reproduces the physical stopping failure. Live
capture staged on Linux reached the planned interruption after the original
workspace run aborted at map handoff. Stopping took **1.884 simulation s**
against the unchanged **1.5 s** limit. Motion clearance, clock and pose evidence,
inhibition and landing passed. The moving stop remains the coverage gate.

The [landing-only synchronization study](docs/landing-xy-sync-results-2026-12-06.md)
passes the clean flight. Two fault attempts landed after route admission
closed. The third reached the planned interruption and confirmed an actual
stop in **1.504 simulation s**, down from **1.884 s** and **0.004 s** over the
unchanged limit. Clock, pose, clearance, landing and disarm checks passed in
that trial. The translating stop still blocks a new map-driven coverage flight.

The [integrated stopping-position study](docs/landing-brake-results-2026-12-06.md)
passes the clean and translating diagnostic-loss trials in Gazebo. The measured
sustained stop took **1.452 simulation s** against the **1.500 s** limit. This
qualifies the moving-stop probe and opens the full coverage integration stage.

The [clock-aware coverage return](docs/clocked-coverage-results-2026-12-06.md)
rebuilt all 50 historical checkpoints and flew a fresh east-wall opening. PX4's
first in-air magnetic heading alignment triggered the estimator-reset guard
before the first map handoff. The vehicle landed and disarmed, with no fresh
coverage map. The installed heading-alignment behavior is now the coverage
blocker.

The [heading startup and coverage repeat](docs/heading-startup-results-2026-12-06.md)
qualifies continuous simulator heading and passes the moving-stop test in
**1.468 simulation s**. The fresh map-driven flight completed **9 of 24 routes**
and confirmed **1,657 of 1,788 cells (92.67%)**, with zero false-free cells.
A native clock freshness interruption ended the sortie. PX4 landed and disarmed.

The [clock exchange and CPU placement study](docs/owner-clock-coverage-results-2026-12-07.md)
passes the short moving-stop trial in **1.460 simulation s**. Its CPU-separated
coverage trial flew **4 of 24 routes** and confirmed **1,511 of 1,788 cells
(84.51%)**. A shared gap in simulator clock, native confirmation and reset
telemetry ended the sortie. The previous nine-route score remains the best
new result for the clock-aware coverage adapter.

The [Gazebo sensor timing comparison](docs/isolated-bulk-coverage-2026-12-07.md)
reproduced long physics steps with both simulated LiDAR streams active in a
stationary room. Its coverage trial landed during the climb, before the first
map. The [horizontal LiDAR study](docs/sector-lidar-coverage-2026-12-07.md)
records the subsequent sensor configurations and their qualification results.

The [asynchronous PX4 console trial](docs/async-console-coverage-2026-12-09.md)
passed both motion checks and completed five simulated coverage routes.
A clock admission interruption ended the mission at 78.52% confirmed
coverage. The supervisor recorded no odometry watchdog fault.

The [Python timing investigation](docs/interpreter-pause-coverage-2026-12-09.md)
captured a full collection spanning a live telemetry pause. A rerun with
full collections deferred passed clock, pose, and lifecycle checks. It
landed after the third map build reached the 45-second deadline. Offline
profiling traced most of that build to beam registration and scan evidence.

The [faster mapping trial](docs/fast-mapping-coverage-2026-12-09.md) built
14 maps with an 11.77-second median and completed 13 of 24 routes. The
last map confirmed **96.70%** with zero false-free cells. The simulator
landed after an odometry interruption.

The [socket timing flight](docs/udp-arrival-coverage-2026-12-15.md) reached
**97.71%** after 18 routes before clock confirmation expired. The subsequent
[PX4 scheduling flight](docs/px4-schedule-coverage-2026-12-15.md) reached
**95.47%** after 11 routes. One disputed descent cell ended that flight.
Both attempts failed the raw IMU audit.

The [rear LiDAR seam trial](docs/rear-seam-coverage-2026-12-16.md) completed
19 of 24 routes and confirmed **98.60%** with zero false-free cells. Clock
freshness ended route work during handoff 20. Raw IMU logging remains incomplete.

The [clock wakeup and raw logging trials](docs/clock-wake-coverage-2026-12-16.md)
retained complete raw IMU logs in two coverage flights. The longer flight
passed the lifecycle and clock checks and completed **23/24 routes at 98.55%**.
A disputed descent cell prevented the last route. Its replay passed with
revised rear-beam handling. The next flight ended after four routes on a
clock interruption. Stage 3 remains open.
