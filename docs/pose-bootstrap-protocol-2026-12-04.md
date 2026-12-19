# First real pose and planned logger shutdown

Declared 4 December 2026 before capture. In a separate SITL build, the primary
MAVLink receiver advertises the visual-odometry topic before its receive
thread starts. The existing uORB `Publication::advertise()` call initializes
the topic with a null data pointer. Only the existing receive path publishes
pose data. Record native advertisement success and time independently of
the logger registration and the receiver's real publications.

Use the prior model, room, parameters, half-speed settings, clock admission
and freshness checks. Keep the flight controller unarmed. Run two clean
attempts with the existing planned logger stop after the telemetry tail.
Independently score both. Run one controlled restart with the original
signal-driven teardown after a clean attempt passes. Preserve all results
in fresh directories. Planned logger shutdown and controller loss retain
their existing protocols and verdicts.

For each process, require native advertisement and accepted full-log
registration before its first successful pose publication. Compare the
multiset of ULog visual-odometry `(publication, sample)` timestamps to the
successful native publications for the full recording, including bootstrap
and shutdown. Any additional ULog pose fails that boundary check. For the
replacement process, require advertisement and registration without any
published or logged poses while the prior session stays inhibited. Reuse the
unchanged independent receiver, logger and strict analyses. A passing startup
check cannot override missing wire or IMU evidence during restart.

For each clean run require exact first-pose evidence, valid wire lineage,
the original strict score and independent planned-stop writer verification.
Preserve all estimator observations outside the strict score window. Report
samples omitted before sampling exit as separate upstream evidence gaps.
Negative controls must reject late or missing registration, failed or duplicate
advertisement, missing or extra ULog poses, and failed native publication.
