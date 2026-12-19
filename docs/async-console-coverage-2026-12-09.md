# PX4 console logging during simulated coverage

At the seventh handoff of the December 8 flight, MAVLink odometry stopped
arriving for 669.46 wall ms. Native estimator diagnostic emissions paused for
621.39 ms and PX4 TIMESYNC requests paused for 626.16 ms. The Gazebo peer
clock continued delivering clock samples, with a maximum 36.67 ms interval
in the 1.5-second window around the watchdog fault.

The console reader spent 638.14 ms between receiving a voter diagnostic
and completing its console write and flush. It resumed 423.08 ms after
the odometry watchdog latched. Once enqueued, that record reached the
supervisor within 0.34 ms. The overlap is consistent with backpressure on
PX4's stdout pipe. The archived timestamps also allow for time when the
reader thread was unscheduled.

The new trial uses the existing bounded audit writer for console output.
The pipe reader queues each console line and immediately continues decoding
diagnostics. The writer preserves console line order and flushes at shutdown.
The observer treats an audit backlog overflow or write failure as a fault.
A regression test holds a console write open and verifies the foreground
diagnostic still reaches the supervisor.

The clean motion and translating diagnostic-loss trials use the same private
single-LiDAR model, software and console path as the coverage trial. The
original motion and clock gates, map replay checks, 24-section route budget
and fixed 1,788-cell benchmark apply.

## Qualification and coverage

The first clean capture completed without a supervisor fault. Its original
score failed because the scorer compared the combined audit count with
only the structured files. The revised scorer verifies the console writer's
count against the console file and includes it in the total. The fresh
clean and moving diagnostic-loss trials both passed. The translating fault
confirmed a sustained stop in 1.470 simulation seconds. All 317 tests passed.

The new coverage run completed five of 24 routes and 15 moving segments.
Its last completed map confirmed **1,404 of 1,788 cells (78.52%)** with zero
false-free cells. Minimum extra clearance was 0.250 m and maximum path error
was 0.028 m. It landed and disarmed. All 4,108 transmitted poses matched
ULog, and the admission audit found zero pose sends after inhibition.
The early controller return failed mission qualification.

The console writer drained all 235,593 console records. Its longest
individual console write took 13.84 wall ms. The longest diagnostic interval
from receipt to console enqueue was 1.88 ms and the longest native diagnostic
emission-to-processing interval was 74.63 ms. The odometry watchdog stayed
clear, with a maximum observed delivery gap of 162.18 ms.

During the survey after route five, the last accepted PX4 confirmation
aged to 113.03 ms. The controller landed before it requested map six.
The 80.91 ms gap in Gazebo clock delivery coincided with a 98.71 ms gap
in requests at the MAVLink owner. PX4 then emitted a 32 simulation ms
round-trip reading with the same confirmation sequence. The existing 10 ms
limit excluded it. The next accepted confirmation was processed 3.25 ms
after the rejected pose admission and about 1.1 ms after the controller
issued LAND. The evidence localizes this attempt to clock admission. The
five-route result leaves the best clock-aware coverage at 92.67%.

The completed maps confirmed 954, 1,159, 1,200, 1,317, and 1,404 reference
cells in order. The route limit counts bounded sections of paths chosen from
the current map. Each section may contain several flight segments and pass
through space that earlier scans already confirmed. The last map contains
358 unknown and 26 blocked reference cells. These cells count against the
fixed denominator even when the sortie ends early.

Independent scores and timing comparisons are in
`output/gazebo/lidar-east-wall-async-console-2026-12-09-v2-score/` and
`output/gazebo/async-console-audit-2026-12-09-v2/`. All 432 archived
evidence hashes and 32 production source hashes verified after the run.
