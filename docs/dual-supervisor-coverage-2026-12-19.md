# Stage 3 simulation report, December 19

The two-CPU supervisor experiment **did not qualify**. Keep the default
placement and all existing time limits. The change was intended to give the
clock reader and transport owner more opportunity to run concurrently.

## Experiment

On the eight-CPU WSL host, the opt-in `--dual-supervisor` flag assigned
Gazebo CPUs 0–2, the mapper CPU 4, PX4 CPUs 5–6 and the supervisor CPUs 3
and 7. It requires the native clock reader and raw logger polling and
enables socket arrival measurements for both motion and coverage.

An initial clean trial lost clock qualification. With the expanded tracing
configuration, the clean and diagnostic-silence trials passed motion, clock,
landing brake and heading checks. They retained all 12,126 and 9,396 raw
IMU samples respectively. After the diagnostic landing command, horizontal
travel was 2.7 cm and the sustained stop took 1.448 simulation seconds.

## Coverage flight

| Measurement | Result |
| --- | --- |
| Route sections reached | 5 of 24 |
| Confirmed free cells | 1,570 of 1,788 (87.81%) |
| Blocked / unknown among reference free cells | 35 / 183 |
| Scans | 791 |
| False-free cells / unsafe proposals | 0 / 0 |
| Minimum extra clearance | 0.236 m |
| Maximum path error | 0.017 m |
| Median mapping pause | 12.52 wall seconds |

The first fault was 251.05 ms of odometry silence against the 250 ms
limit during a survey hold. The vehicle landed and disarmed. The reset
stream gap reached 276.84 ms. A native sensor fault followed the timeout.
The raw IMU streams and integrator each contained 50,648 samples, but the
estimator input lacked the packets at 219.824 and 219.828 simulation
seconds. The clock audit also flagged 71 pose updates after mission
inhibition. This clean trial cannot use the diagnostic-loss exemption.

## Timing evidence

The odometry receive gap was 276.82 ms. Kernel timestamps suggest about
269.19 ms between arrivals, with 48 ms between simulation timestamps.
The clock offset estimate shifted by up to 8.94 ms near the stop. Socket
queueing alone cannot explain the delay. Gazebo's peer clock continued
advancing about every 8 ms throughout this interval.

The separate sampler recorded no reads for 181 ms midway through one
sampling cycle. Across the surrounding window, the owner accumulated
1.04 ms of runnable wait and PX4's MAVLink sender accumulated 1.93 ms.
These counters omit blocked time and cannot explain the sampling gap.
The evidence does not establish which process first stalled.

## Reproducing the timing audit

Run the sampler separately in Linux while the capture is active. Supply
the capture Python process ID and its output directory. The sampler uses
CPU 2 and waits for the capture's task manifest. The analysis uses
`CLOCK_MONOTONIC_RAW` nanoseconds specific to each recording.

```sh
python3 gazebo/sample_supervisor_schedule.py "$capture_pid" "$run"
# After capture, for the December 19 dual-trace coverage recording
python3 gazebo/analyze_supervisor_schedule.py "$run" 949709863911 950010929183
```

Only reads wholly inside the window contribute. Each thread's first
and last observations bound its counter deltas. A single observation
has no measured delta. Raw recordings are local and excluded from Git.

Next, compare PX4 publication and send times with the sampler's own
write and wake times. Review pose handling during automatic landing
separately before another qualification attempt.
