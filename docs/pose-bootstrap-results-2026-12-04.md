# First real LiDAR pose in PX4 ULog

The prior failed clean trial published its first real pose about 147 wall ms
before the logger registered visual odometry. This continuation adds one
SITL-only call to the primary MAVLink receiver before its receive thread starts.
The call advertises the topic with a null data pointer. The existing receiver
still publishes real pose measurements from the same measured-LiDAR feed.
The build preserved the other ten native source hashes and the installed
PX4 executable. See the [predeclared protocol](pose-bootstrap-protocol-2026-12-04.md)
and [prior late-registration evidence](diagnostic-pipe-results-2026-12-04.md).

The independent startup audit checks advertisement, accepted logger registration
and first publication in time order. It also compares both sample and publication
timestamps for the full set of native and ULog poses, including the first one.
Tests reject late registration, missing or extra samples, and failed native
publication. The original strict check separately evaluates source poses, sensor
values, freshness and supervision for the declared window.

## Two clean runs with planned logger stop

| Measurement | Attempt A | Attempt B |
| --- | ---: | ---: |
| Real poses transmitted, published and logged | 511/511 | 509/509 |
| Logger registered before first publication | 13.600 wall s | 13.430 wall s |
| Planned writer-stop interval after sampling exit | 2.957 wall ms | 1.800 wall ms |
| Original strict score | Pass | Fail, clock proof for one setpoint |
| Omitted estimator reads around sampling exit, before / after | 2 / 2 | 5 / 2 |

Both runs retain the first real pose and pass full native-to-ULog pose pairing.
The planned stop drains the accepted writer queue in both runs. ULog counts
and first/last publication timestamps agree for all four checked topics.
The omitted estimator reads occurred in the separate telemetry tail. Every
IMU source sample in the original strict window passed the raw and integrated
checks, 5,000 in A and 5,001 in B.

Attempt B's unchanged strict score rejects a clock audit row. Its send API
entry is timestamped at 408222843507 host ns. The clock snapshot attached to
that row comes from sequence 2003, emitted **2.006 wall ms after** send entry
and observed **4.960 wall ms after** it. The prior observed sequence, 2002, was
confirmed and its emission was 30.777 wall ms before the send entry. The wire
audit takes the entry timestamp before the send call and reads the native
clock view after the call. The stored evidence therefore pairs two different
instants. It does not establish the exact snapshot used at final admission.
Keep the original score failed and capture the checked view at admission in a
separate follow-up. Neither clean run latched a live freshness fault.

## Controlled process restart

The original process registered visual odometry **12.927 wall s before** its
first real publication. All **257 native publications** appear in ULog with
the expected timestamp pairs. The replacement advertised and registered the
topic, logged zero poses and published zero poses. It supplied four heartbeats
while the transport remained inhibited. The full restart record contains no
placeholder poses.

The original strict restart score remains failed at **257/258 wire poses**.
The final datagram was sent **0.939 wall ms** after the restart request, before
transport closure latched. It has no native decode record. All 755 source
IMU samples pass in the declared pre-injection window. The LAND API completed
0.162 wall ms after detection. No acknowledgement was recorded during shutdown.
Both restart processes exit without the separate planned-stop markers.

## Reproduction and status

The isolated build is `output/gazebo/pose-bootstrap-build-2026-12-04`, binary
SHA-256 `8e099c4d80f7d6e9acf7ac4cd88a3e33c22a2b96d760d2d90d4394977cafa38b`.
Build with the preceding logger-boundary flags and `--pose-topic-preannounce`.
Use the existing `capture_logger_planned_drain.py` for `--case clean` and
`capture_measured_lidar_clock.py` for `--case native_restart`, with fresh
directories and the same models. Run the original strict analysis, receiver
diagnosis and logger-boundary audit. Then run
`python3 -m gazebo.analyze_pose_bootstrap RUN --strict STRICT_JSON --receiver
RECEIVER_JSON --logger LOGGER_JSON --output NEW_JSON` to check the startup
sequence and the full native-to-ULog timestamp pairs.

All capture and analysis folders start with `output/gazebo/pose-bootstrap-`.
All 276 tests pass. The startup evidence now passes across the three captures.
Clock admission evidence, the final datagram during restart and upstream IMU
tail sampling remain open. The experiments were all unarmed.
