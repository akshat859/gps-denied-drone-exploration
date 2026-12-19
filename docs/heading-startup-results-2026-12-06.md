# Heading qualification before Gazebo coverage

The prior [coverage flight](clocked-coverage-results-2026-12-06.md) reproducibly
hit the estimator-reset guard during its opening climb above 1.5 m. The new
[simulator protocol](heading-startup-protocol-2026-12-06.md) qualifies the
transition to native three-axis magnetic fusion during the stationary launch
climb. The private build changes one file, PX4's `mag_control.cpp`, relative to
the qualified landing build. The installed PX4 binary hash and source commit
match, and all 311 tests passed before flight.

The clean trial passed the original motion, clock, pose and landing checks.
PX4 began magnetic initialization at an estimated 1.007 m above the floor
with a filtered heading innovation of −0.00412 rad. ULog recorded the start of
three-axis magnetic fusion 2.768 simulation s before settled hover, and the
heading-reset counter remained constant through the moving segment and landing
command. The largest heading sample step around the transition was 0.000147 rad.

The matched diagnostic-loss trial qualified heading at 1.002 m above the floor.
It passed all original motion, clock, pose, stopping and landing checks.
Measured horizontal speed at the LAND command was 0.05862 m/s, sustained stop
was confirmed in **1.468 simulation s**, and maximum horizontal displacement
after LAND was 0.0295 m. Minimum extra clearance during mapping and motion was
0.680 m. All 746 LiDAR publications matched ULog. Both trials give the coverage
runner independent evidence of continuous heading startup with the same binary
and unchanged diagnostic, estimator-reset and stop limits.

## First map-driven sortie with qualified heading

The opening survey completed after a single native heading transition at
1.009 m. The host-side planner built a live map from 164 accepted scans and
the simulator flew all three segments of its first selected route. The last
completed map confirmed **957 of 1,788 cells (53.52%)**, with no false-free
cells at any recorded scan update and no unsafe proposals. Minimum extra
clearance across the scored route was 0.599 m and maximum path error was
0.0175 m.

The run ended when command admission closed during the survey at the first
destination. The controller landed and disarmed. The supervisor detected no
estimator reset and all 1,495 LiDAR publications matched ULog. The independent
audit verified the clock checks on admitted sends, while the original lifecycle
verdict failed on the controller's early return. This is a partial flight of
one of 24 routes and falls short of the coverage requirement. The scorer now
retains incomplete surveys and reports their missing measurements.

## Coverage repeat

The repeat crossed the previous abort point and completed **9 of 24 routes**.
The last completed map, at handoff 10, used 1,589 accepted scans and confirmed
**1,657 of 1,788 cells (92.67%)**. The other 131 reference-free cells were
48 blocked and 83 unknown. All ten maps had zero false-free cells in their
recorded scan histories. All ten proposed routes passed the independent swept
envelope, descent, geometry and budget checks. The 25 completed scored segments
had 0.236 m minimum extra clearance and 0.0239 m maximum path error. All
5,411 LiDAR publications matched ULog. PX4's native and MAVLink reset counters
both ended at 9, with no supervisor fault.

The command transport returned to `WARMUP` while the tenth route was starting.
The controller issued LAND and disarmed. The independent clock audit verified
all admitted sends. The qualification failed because the controller returned
early, 15 route sections remained and the confirmed count was below 1,771.
The planned logger drain and owned simulator cleanup completed.

The prior and repeat aborts coincided with gaps of 122.39 and 110.71 wall ms
between accepted native clock confirmations just before LAND dispatch. The
freshness limit is 100 wall ms. In the first flight the Gazebo clock advance
feed also had an 86.75 ms gap near LAND. In the second, the Gazebo clock
advanced in a burst before LAND, and the first later native confirmation
arrived 1.41 ms after dispatch. The evidence places the failures around
short-lived timing gaps. It leaves the exact stage that produced each gap
unresolved. The `WARMUP` check occurs before an individual send can be tested,
so the repeat's new per-send trace did not capture that qualification change.

The stopped sortie and all scores are preserved under
`output/gazebo/lidar-east-wall-heading-startup-coverage-retry-2026-12-06*`.
The corresponding audit directory contains independent map checks, raw timing
comparisons, the logger audit and the declared protocol. The next coverage
blocker is transient clock freshness during a long sortie. The qualification
limits and existing coverage floor remain in force.
