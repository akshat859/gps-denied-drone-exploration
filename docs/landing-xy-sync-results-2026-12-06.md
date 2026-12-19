# Landing-only horizontal synchronization in Gazebo

The prior clock-aware translating fault trial stopped in 1.884 simulation s
against a 1.5 s limit. The [native component study](landing-response-diagnosis-2026-12-01.md)
showed that synchronizing the horizontal trajectory with descent can stretch
the horizontal velocity request. The [declared protocol](landing-xy-sync-protocol-2026-12-06.md)
tested that one change in an isolated PX4 SITL build.

The candidate synchronized X and Y together during native AUTO_LAND and ran
the vertical trajectory on its own timing. Comparison with the baseline build
found differences in exactly three native source files, all in the trajectory
smoother and its AUTO task. The installed PX4 binary hash and base source commit
matched the baseline. The pair used the same map gate, 0.5 m segment, 12 s
smoothstep, 0.0625 m/s peak command, gains, clock checks and thresholds as the
[previous staged trials](clocked-motion-results-2026-12-04.md). Live captures were
written to Ubuntu temporary storage and copied to the workspace after flight.

## Clean reference

The original motion and independent clock, pose and landing scores passed.
The same-flight map cleared the swept envelope and descent column. Actual
horizontal displacement was 0.5000 m, endpoint error was 0.0021 m, maximum
time-aligned tracking error was 0.0699 m and minimum extra clearance across
mapping and movement was 0.679 m. The single native activation marker followed
receipt of LAND by 24 ms and entry into AUTO_LAND by 8 ms, in simulation time.
All 942 LiDAR pose publications matched ULog. The flight landed and disarmed
before the planned logger shutdown.

## First fault attempt

The live map cleared the segment and descent column. The controller then
reported a closed additional route admission gate 40 simulation ms into the
segment, before the scheduled diagnostic loss. It took its normal landing path
and disarmed. The measured speed at receipt of LAND was 0.0016 m/s, below the
minimum speed required to test braking. The original failed motion and clock
scores are retained. The runner did not record the exact clock snapshot at the
rejected route entry.

The retry reused the preserved clean recording and kept the admission checks
and flight settings. WSL had cleared the clean recording's temporary copy
between invocations. That launch stopped before flight. The next invocation
referenced the workspace copy and staged the new recording on Ubuntu storage.

## Staged fault repeat

The controller finished the map handoff and then rejected route work while
the transport was in `WARMUP`. The moving segment and scheduled diagnostic
loss were never reached. It landed and disarmed. Both original scores failed.

Recorded native clock confirmations had gaps of 117.90 and 122.66 wall ms
near the first and second aborts, respectively. The independent Gazebo clock
advances had nearby gaps of 99.23 and 98.15 wall ms. The first abort's motion
end was 102.55 ms after the last accepted native confirmation and 15.35 ms
before the next. The admission limit is 100 ms for the native send age and
Gazebo clock advance and peer ages. The second abort has a LAND API timestamp,
and the actual route rejection time was unlogged. These observations measure
freshness symptoms and leave the source of the gaps unresolved.

## Valid translating fault trial

The third flight attempt reached the observer-only diagnostic interruption
while moving at 0.06044 m/s. The candidate activated 12 simulation ms after
PX4 entered AUTO_LAND. Mission sends stayed inhibited through landing and
disarm. The independent clock and pose score passed, with all 747 LiDAR poses
matched to ULog and 87 pose updates after inhibition. Minimum extra clearance
across mapping and movement was 0.679 m. The maximum time-aligned tracking
error was 0.0704 m and the maximum horizontal displacement after LAND was
0.0282 m. The sole failed check in the original motion score was sustained stop.

| Time since native LAND, simulation seconds | Prior run | Candidate |
| --- | ---: | ---: |
| Native horizontal feedforward dwell | 0.912 | 0.696 |
| Reconstructed horizontal position-loop request dwell | 0.872 | 0.696 |
| PX4 estimated horizontal velocity dwell | 1.072 | 1.416 |
| Gazebo truth sustained stop, ≤1.500 required | 1.884 | **1.504** |
| First ground contact | 2.752 | 2.760 |

The candidate reduced measured stopping time by 0.380 simulation s and missed
the deadline by 0.004 s. Actual speed first fell under 0.03 m/s in the
0.352–0.364 s interval. The model then reversed direction. The final interval
above the limit was 0.984–0.996 s after LAND, at 0.03085 m/s horizontally. The
original scorer first confirmed the continuous 0.5 s dwell at a recorded pose
sample at 1.504 s. Peak reverse north velocity increased in magnitude from
0.0423 to 0.0551 m/s. The valid fault recordings support examining that return
motion and its velocity estimate before changing the controller again.

## Qualification and evidence

The landing candidate remains experimental. The translating stop requirement
remains unmet, which blocks full map-driven coverage integration.
The benchmark remains 1,788 reference-free cells with a minimum of 1,771
confirmed cells and the original route and descent checks.

The isolated build, clean reference, two airborne aborts, and valid moving
fault capture and scores are under `output/gazebo/landing-xy-sync-*`.
`landing-xy-sync-audit-2026-12-06` holds the declared protocol, clock and logger
audits, response comparison, truth-velocity interval audit and file validation.
The candidate-only build hash is
`8386a6013e9d114033ec0d7ab06ac05be071110a431c531fa6e1cc9bb778031a`.
All 306 tests passed. All 432 archived files and 32 pinned production sources
matched their hashes, and the handoff matched its recorded hash.
