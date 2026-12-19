# Gazebo coverage with owner-thread clock replies

The [preceding sortie](heading-startup-results-2026-12-06.md) completed nine
map-selected routes and confirmed 1,657 of 1,788 cells. It landed after a gap
between accepted PX4 clock confirmations. The new
[protocol](owner-clock-exchange-protocol-2026-12-06.md) sends eligible replies
through the existing MAVLink owner and gives a pending request up to 10 wall ms
for Gazebo to report the required simulator time. PX4 and final command
admission retain their previous limits.

The simulator build and flight settings match the preceding heading-qualified
sortie. The new clean and diagnostic-loss motion trials both passed heading,
clock, pose, clearance and landing checks. All 960 clean and 765 fault LiDAR
pose publications matched ULog. The moving fault reached LAND at 0.05904 m/s,
confirmed sustained stop in **1.460 simulation seconds** against the 1.500 s
limit, and traveled at most 0.0266 m horizontally after LAND. All 313 tests passed.

## Coverage with default CPU scheduling

The simulator completed its opening survey and entered the first map handoff.
It landed and disarmed before the map worker produced a completed snapshot.
The last saved map count is therefore unavailable. The strict lifecycle score
failed on early controller return, while all 1,064 transmitted LiDAR poses
matched ULog. The descent stayed at least 0.592 m clear of the model's side
boundaries, ceiling and obstacles beyond the airframe radius.

During that map build, the exact transport snapshot recorded a native
confirmation age of 104.46 wall ms, a peer age of 104.56 wall ms and an
independent Gazebo advance age of 5.71 wall ms. Command qualification returned
to warmup. An attempted pose was withheld before a fresh native confirmation
arrived and transport reopened. A later odometry admission failure ended the
sortie. The first snapshot demonstrates a freshness interruption. It does not
identify the precise timing stage at the controller's later early return.

## Coverage with separate CPU groups

The [CPU placement trial](coverage-cpu-placement-protocol-2026-12-07.md) flew
**4 of 24 routes** and confirmed **1,511 of 1,788 cells (84.51%)** in its last
completed map. All four maps had zero recorded false-free cells and their
proposals passed the map and geometry checks. The 11 scored segments had
0.236 m minimum extra clearance and 0.0177 m maximum path error. All 3,075
transmitted LiDAR poses matched ULog. The simulated aircraft landed and disarmed.

The fifth handoff stopped before its map finished. The recorded route-entry
check found the latest accepted native confirmation 103.75 wall ms old, the
latest PX4 TIMESYNC request 103.87 ms old, and the last Gazebo clock advance
101.80 ms old. Their actual wall-time gaps were 157.95, 157.81 and 146.55 ms,
respectively. Gazebo advanced by just 4 simulation ms across that 146.55 ms
gap. The reset watchdog then latched when MAVLink odometry was absent for more
than 250 ms. The aborted-flight score also recorded post-inhibition LiDAR sends
and the normal planned logger stop was ineligible. The six capture processes
exited with code zero.

The clock path processed 1,137 eligible replies after waiting more than 1 ms
for a matching observation during this run. The map-handoff failure crossed
the Gazebo, PX4 and reset telemetry streams at the same time. The two tests
establish that both owner-thread replies and CPU placement leave a shared
timing interruption. Its exact source remains unresolved. Separate process
timing for simulator advances and host scheduling is needed before choosing
another coverage configuration. All 314 tests passed before the CPU trial.

The completed captures and independent scores are under
`output/gazebo/lidar-east-wall-owner-clock-coverage*`. Raw timing correlation is
in `output/gazebo/owner-clock-coverage-cpu-audit-2026-12-07/clock-gap-stage-audit.json`.
