# CPU placement with the qualified single-LiDAR configuration

At the fifth viewpoint of the prior flight, the independent Gazebo clock
reader received no step for 80.91 wall ms. After a burst of requests, PX4
rejected a synchronization reply at a 32 simulation ms round trip. The
controller requested LAND when the last valid confirmation reached 113.03
wall ms.

Apply the previously exercised CPU groups to the qualified single-LiDAR
and asynchronous-console configuration. Gazebo and the raw topic
recorders use CPUs 0–3, the mapper uses CPU 4, PX4 uses CPUs 5–6, and
the controller, supervisor and live clock reader use CPU 7. The run uses
the same binary, model, clock and motion qualification, map replays and
24-route budget.

Two independent probes record scheduler wake times on CPUs 3 and 7.
Their timestamps can show whether other work could run during a long
step. They cannot identify which Gazebo thread was waiting or which
resource it needed. Preserve and score the entire recording, including
any early return.

## Flight result

The simulator built six maps, completed five routes, and landed and
disarmed after the watchdog interrupted route six. The sixth map confirmed
**1,563 of 1,788 cells (87.42%)** with zero false-free cells. All 4,559
transmitted LiDAR poses matched ULog. The score flagged 84 pose sends after
inhibition and ten missing samples in each raw IMU log. All three native
IMU evidence files reached their 65,536-record cap. The full mission
qualification failed. The previous 92.67% remains the clock-aware high.

The diagnostic that triggered the watchdog spent 120.52 wall ms between
native emission and Python receipt. Console enqueue took 0.018 ms and
the diagnostic reached processing about 0.36 ms after receipt. Over the
same interval, consecutive voter emissions stayed within 11.84 ms while
voter receipt paused for 124.73 ms. The clock reader had a 120.78 ms gap
between two packets whose source timestamps were only 8.00 wall ms apart.
Both scheduler probes woke 12 times during the diagnostic delivery delay.
Their longest wake gaps were 15.02 ms on CPU 3 and 13.07 ms on CPU 7.

Two live readers stopped receiving promptly even though native producers
and separate probe threads were still advancing. The evidence narrows the
failure to the delivery paths, which share the Python process. It leaves
thread scheduling, interpreter pauses and transport buffering unresolved.
Timing and scheduler records are in
`output/gazebo/async-console-cpus-audit-2026-12-09/`.
