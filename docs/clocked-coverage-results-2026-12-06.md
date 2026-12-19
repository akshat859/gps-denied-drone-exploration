# Map-driven Gazebo coverage with clock-aware supervision

The [moving braking trial](landing-brake-results-2026-12-06.md) passed at
1.452 simulation s. The [coverage protocol](clocked-coverage-protocol-2026-12-06.md)
then opened the existing 24-section east-wall mission to the qualified adapter.
The adapter uses the original mapper and planner with the existing final-send
clock checks and native LAND handling. All 309 tests passed before launch.

## Recorded coverage replay

The two reference recordings were the passing history half-speed flight and
the rejected combined-verification flight from 28 November. The independent
audit checked 25 checkpoints per run, including swept and descent envelopes,
clearance, goal feasibility, and the section distance cap. The late-flight
tracking and clearance verdicts from the original recordings were retained.

Each checkpoint was reconstructed from its recorded request and raw scan
window, seeded by the preceding archived map's cumulative evidence. All 50
rebuilds reproduced free, blocked, ever-free, scan history, reconfirmation and
route fields. Every rebuilt ever-free set was within the fixed reference-free
set. The evidence is in `output/gazebo/clocked-coverage-preflight-2026-12-06/`.

## Fresh simulator flight

The simulator took off, completed the new eight-second settled hold, and flew
the first 5.104 simulation s of the east-wall opening move. PX4 reset its heading
before the first live map handoff. The supervisor latched, inhibited further
mission sends, and dispatched LAND in 0.352 wall ms. PX4 acknowledged and entered
AUTO_LAND, then landed and disarmed. The minimum sampled descent clearance from
side boundaries, ceiling, and obstacles was 0.644 m beyond the airframe radius.
The capture and score are preserved under `output/gazebo/lidar-east-wall-clocked-coverage-2026-12-06*`.

The heading-reset counter advanced from 1 to 2 as PX4 marked in-flight
magnetic alignment complete. The estimated height above the floor at that
publication was 1.511 m and the heading update was 1.335°. PX4's native
`checkHaglYawResetReq()` schedules the first in-air alignment after crossing
the 1.5 m height threshold. Both historical recordings show the same heading
counter transition about 5.2 simulation s after the opening move began. This
provides a repeatable explanation for the coverage abort. The passing motion
probe held altitude at 1.25 m throughout translation.

The fresh flight had zero registered route sections and no completed coverage
map. It receives no new coverage percentage. All 729 recorded LiDAR pose
publications matched ULog, but the strict clock and lifecycle scores failed.
The clock score flagged the 98 pose sends after mission inhibition. The normal
logger stop was ineligible after the fault. All owned simulator processes
exited with code zero, and the 32 pinned production sources, 432 archived
files and handoff hash were verified.

The integrated landing behavior qualifies the earlier moving-stop probe.
Completing the coverage sortie now requires a simulator startup path that
qualifies heading before mapping motion. The zero-reset requirement during
mission motion remains in force.
