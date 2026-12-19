# Direct Gazebo clock subscription in simulated flight

The previous flight landed on its first route after a PX4 synchronization
reply exceeded the 10 simulation ms round-trip limit. The next accepted
confirmation arrived 6.52 wall ms after pose admission closed.

This experiment replaces the live clock reader's general-purpose Gazebo
CLI and JSON conversion with a direct subscription to the same owned
Gazebo topic. The helper records the callback timestamp on the same
monotonic clock as the Python reader. That timestamp measures delivery
through the pipe. Flight admission still uses the time at which Python
receives the observation, the measured simulator stamp, and the existing
PX4 clock and freshness limits. The independent raw Gazebo clock
recorder provides the comparison timestamps.

Qualify the native reader on matching clean and translating fault
trials before flying the 24-route coverage mission. Keep the approved
single-LiDAR model, optimized mapper, flight evidence and independent
scoring. Record the native-reader binary hash with each capture.

## Results

The clean and moving diagnostic-loss trials both passed. The translating
fault confirmed a sustained stop in 1.448 simulation seconds and moved
0.0270 m after LAND. The two clock captures matched all 18,792 and
16,532 samples in their common windows. All 318 regression tests passed.

The coverage run built nine maps and completed eight routes and 25
moving segments. It confirmed **1,606 of 1,788 cells (89.82%)** with zero
false-free cells. The median map build took 25.00 wall seconds. The
simulator landed and disarmed during route nine. All 5,800 transmitted
LiDAR poses matched ULog, with zero sends after inhibition. The strict
mission score failed on incomplete coverage, early controller return
and 17 missing raw ULog samples per IMU stream.

The native reader matched all **98,934** raw clock timestamps in the
common window. Callback-to-Python delivery was 6.14 ms at the 99th
percentile and reached 59.58 ms at its worst. At the route interruption
the latest Gazebo observation was only 8.03 ms old. PX4's last accepted
confirmation was 100.70 ms old. The last request seen by the owner was
71.58 ms old and its observation wait had expired. The first diagnostic
fault field remained empty and the odometry gap stayed below the
250 ms limit. This interruption came from clock admission.

The matched Gazebo sample sets establish that the direct reader received
the same observations as the raw recorder. The flight trace leaves
open whether PX4's request scheduler, MAVLink delivery or the host's
receive loop caused the gap in requests at the owner. Scores and timing
are under `output/gazebo/lidar-east-wall-native-reader-2026-12-15-score/`
and `output/gazebo/native-clock-reader-audit-2026-12-15/`.
