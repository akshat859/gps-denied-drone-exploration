# Python collection pauses during simulated coverage

The instrumented baseline built three maps and completed two routes before
LAND. Its third map confirmed 1,198 of 1,788 cells (67.00%) with zero
false-free cells. The simulated aircraft landed and disarmed.

At the first watchdog fault, a PX4 diagnostic took 100.39 wall ms to reach
the supervisor. The in-process timing thread missed 105.24 ms between
successive wakes. During the same interval, the two independent scheduler
probes kept running, with maximum wake intervals of 11.05 and 15.02 ms.
Python recorded a 106.06 ms generation-2 garbage collection spanning
that interruption. The collection reclaimed zero objects.

The next experiment defers automatic generation-2 collection in the
CPython 3.12 simulator process. It retains the configured generation-0
and generation-1 thresholds and restores all thresholds after cleanup.
The probe records collection intervals and peak resident memory. The
clean and diagnostic-loss motion trials qualify the setting before
attempting the 24-route mission. The same clock limits and independent
map, flight and landing checks apply throughout.

## Flight with full collection deferred

The first clean attempt ended before takeoff when the PX4 startup script
exited. An unchanged retry passed both motion trials. The translating
diagnostic-loss trial confirmed a sustained stop in 1.464 simulation
seconds and moved 0.027 m horizontally after the command. All 318
regression tests passed.

The coverage flight passed the lifecycle, independent clock and pose, and
physical descent checks. It recorded zero full garbage collections and no
supervisor faults. The longest PX4 diagnostic emission-to-processing time
was 53.07 wall ms. All 2,789 transmitted poses matched ULog. The
supervisor process peaked at approximately 208 MiB resident memory.

The third map build hit its 45 wall-second deadline, and the aircraft
landed and disarmed after two routes. The last saved map confirmed
**1,155 of 1,788 cells (64.60%)** with zero false-free cells. This sortie
failed the route-completion and coverage checks.

Offline replay used the third handoff request, the second map and the
captured scans. It proposed the same map and route in both placements.
The pinned run took 52.54 wall seconds and the normally scheduled run
took 59.51 wall seconds. Both exceeded the live deadline without the
concurrent simulator. The saved replays are in
`output/gazebo/deferred-collection-audit-2026-12-09-v2/map3-replay/`.

The profiled third map spent 46.27 profiler seconds in map replay and
45.13 of those seconds accumulating scan evidence. Beam registration
took another 39.00 profiler seconds. Ray traversal, cell-interior checks
and CSV processing account for much of that work. Profiler overhead
increased elapsed time, so the 52.54- and 59.51-second unprofiled runs
are the comparisons against the flight deadline. The profile and its
summary are beside the offline replays.
