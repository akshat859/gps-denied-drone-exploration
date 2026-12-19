# Odometry measurement-time contract — 1 December 2026

The continuation identifies and reproduces a **measurement timestamp defect**.
The LiDAR sender supplies scan acquisition time, but the unsynchronized PX4
MAVLink receiver substitutes receive time. A corrected unarmed experiment matches
**84/84 uniquely tagged packets** and observes replacement in every packet,
including deliberately aged 40 ms and 80 ms measurements. The measurement-time
contract **fails**. This is a defect reproduction, not a passing navigation test
or proof that this defect alone causes the stopping failure.

No airborne trial, hardware connection, control change or coverage flight was
performed in this continuation. The previous **2.020 s** physical stop remains a
failure against the unchanged 1.5 s deadline. Best original passing coverage
remains **1,785/1,788 (99.83%)** under its original scoring; this investigation does
not recertify old flights against the newly identified timestamp contract.

## Separating time horizons and attitude

`gazebo/audit_velocity_timing.py` reads five preserved recordings: the instrumented
clean flight, instrumented interruption, preceding slow interruption and the two
faster interruption cases. It compares each current output and delayed internal
EKF state with simulator truth at **that state's own sample time**. Native state
layout and `EKF2::PublishStates` are checked against the installed PX4 source.
The delayed state is usually **152 ms** behind publication; that is the filter's
internal horizon, not evidence of a 152 ms error in the current output timestamp.

Truth stays offline. Diagnostic velocity uses a 40 ms centre difference. A
constant-lag model is fitted only over +0.30 to +1.20 seconds; the later +1.20 to
+1.80 seconds is held out. Gain-only and bias-only waveform alternatives use the
same training window. A positive lag means estimate(t) resembles truth(t-lag).
These are descriptions of recorded waveforms, not clock corrections or new
velocity measurements for the aircraft.

| Interruption recording | Fitted lag | Held-out raw XY velocity RMSE | Held-out lag-model RMSE | Gain-only model RMSE |
| --- | ---: | ---: | ---: | ---: |
| Original faster | 6 ms | 0.015222 m/s | 0.015086 m/s | 0.005699 m/s |
| Faster response gain | 22 ms | 0.018340 m/s | 0.019728 m/s | 0.003127 m/s |
| Preceding slow | 10 ms | 0.008411 m/s | 0.008701 m/s | 0.001261 m/s |
| Instrumented slow | 26 ms | 0.009929 m/s | 0.010782 m/s | 0.001491 m/s |

A time shift worsens the held-out comparison in three of four interruption
recordings. An amplitude discrepancy describes these intervals better, but its
fitted gain is **not** a justified correction multiplier or a causal diagnosis.
The clean flight has very small horizontal motion and is a weak signal for lag
identification; it is retained as a separate control.

Gazebo model orientation is independently compared with PX4 attitude after the
existing NED/FRD to ENU/FLU frame conversion. During +1.0 to +1.5 s of the
instrumented interruption, full orientation error is 1.093 degrees RMS, while
tilt-estimation error is only **0.012795 degrees RMS**. The difference is therefore
predominantly heading, rather than a comparable tilt-estimation error. Requested
tilt versus true tilt differs by **0.331115 degrees RMS** in the same interval:
physical attitude response is not instantaneous. This separates estimating tilt
from following the commanded tilt; neither comparison alone isolates an actuator
or controller term.

The initial held-out window extended to +2.25 s. Actual model height is already
below the nominal floor near +2.2 s during skid/contact settling, before the later
logged ground-contact flag at +2.684 s. The final fit ends validation at +1.80 s
to avoid that interaction. **First logged ground contact is not an independent
measurement of first physical contact.** The original stop scores are unchanged.

Final audit: `output/gazebo/velocity-timing-audit-2026-12-01-v3/`. The exploratory
first audit and the partial second attempt (older logs lack the optional attitude
setpoint dataset) remain preserved, with explicit limitations/failure records.

## Confirmed receive-time fallback

The established sender in `drone_inspection/gps_denied_hover.py` places
`self.pose_stamp // 1000` in outgoing MAVLink ODOMETRY. This is scan acquisition
time in the simulator clock domain. It does not perform MAVLink TIMESYNC.

The native receive chain is:

1. `MavlinkReceiver::handle_message_odometry` converts `odom_in.time_usec` through
   `MavlinkTimesync::sync_stamp`.
2. That wrapper calls `Timesync::sync_stamp`.
3. Until the native filter converges, `Timesync::sync_stamp` returns
   `hrt_absolute_time()` instead of the supplied measurement time.

The installed native convergence window is 500 accepted synchronization samples.
No handshake exists in the current adapter. The unarmed test's default link
receives zero TIMESYNC requests and sends zero responses. Neither native
convergence criteria nor freshness checks were bypassed or modified.

All five old recordings consequently show zero difference between native visual
odometry publication and native sample time. **Zero here does not establish zero
scan-processing latency.** Acquisition time was erased at this interface. The
historical recordings do not preserve exact outgoing ODOMETRY packets, so their
per-packet original scan ages cannot be recovered exactly from ULog alone.
The audit labels position errors at the *native sample time* accordingly.

## Unarmed contract experiment

`gazebo/capture_odometry_timestamp_contract.py` reuses the owned ground capture
harness and the same isolated PX4 binary. Its command wrapper permits heartbeat
and message-interval requests, rejecting arming and flight-mode commands. It sends
only small, uniquely tagged **synthetic position packets**, with measurement time
0/40/80 ms before the last received native attitude timestamp. These are not
LiDAR poses, planner inputs, a new map or a navigation-accuracy result. Simulator
truth is not fed to navigation.

| Declared test age | Matched packets | Input timestamp retained | Native sample equals native publication | Timestamp advanced by |
| --- | ---: | ---: | ---: | ---: |
| 0 ms | 28 | 0 | 28 | 4–12 ms |
| 40 ms | 28 | 0 | 28 | 44–48 ms |
| 80 ms | 28 | 0 | 28 | 84–92 ms |

The complete corrected capture has **84 sent / 84 matched packets**, 17 unarmed
heartbeats, no observed arming, no arming/offboard commands and zero exit codes
for all four owned processes. The result explicitly records
`receive_time_fallback_reproduced=true` and
`measurement_timestamp_contract_passed=false`.

The first capture sent a final packet immediately before shutdown: 92 were sent,
91 logged, with index 91 missing and no native ULog dropouts. Its incomplete
delivery remains a failure. The corrected capture stops sends at the declared
16-second boundary and retains the existing one-second tail. The requirement
that every sent packet match remains unchanged. An earlier analyzer assertion
incorrectly required a default TIMESYNC request; that failed attempt and its exact
source are also preserved.

Corrected capture: `output/gazebo/odometry-timestamp-contract-2026-12-01-v2/`.
Final packet audit: `output/gazebo/odometry-timestamp-contract-analysis-2026-12-01-v3/`.
Both the capture and the analysis retain exact source snapshots and input hashes.

## Next implementation and qualification

Implement a proper acquisition-clock to PX4-clock mapping and TIMESYNC exchange
in the **opt-in simulator adapter**. First establish the native synchronization
state while unarmed; record original acquisition time, converted native sample
time, receipt time and synchronization evidence separately. Do not manufacture
convergence, echo an old clock value as current time, retime packets to conceal
their age, feed Gazebo truth, or choose a fixed `EKF2_EV_DELAY` merely to compensate
for a variable undocumented processing delay.

The unarmed regression must retain all-packet matching and demonstrate that the
aged probes preserve measurement age after the measured clock conversion, within
a predeclared bound justified by native clock resolution. Test peer restart,
clock rewind, loss of synchronization, stale and future measurements against the
existing route/arming inhibition. Preserve the native TIMESYNC convergence/RTT
rules and existing scan, diagnostic and sensor freshness thresholds. Only after
that contract passes should a new matched clean/moving-interruption flight pair
assess the unchanged 1.5-second sustained-stop requirement.

The 0.150 m clearance/tracking limits, 0.65 m mapped flight/descent envelope,
classification evidence thresholds, negative beam regression, mission budget and
fixed 1,788-cell denominator remain unchanged. Consistent 99%+ is still the floor;
maximize honest current confirmation within the resource and safety limits.
Full coverage repeatability, mission-time/battery effects, neural decision
acceleration and later recognition/cooperative tracking remain subsequent work.

All **75 focused tests pass**. The timing tests check lag sign, held-out-window
isolation, gain alternatives, quaternion sign/frame conversion and interpolation
gaps; the ground tests check declared age and command restrictions. The source
archive and integrity report are in
`output/gazebo/measurement-time-evidence-2026-12-01/`. The manifest indexes the
recording bytes in their retained folders; the ZIP is source and diagnostic
evidence, not a substitute for the full project including `output/`.

[Offline comparison figure](../output/gazebo/measurement-timing-figures-2026-12-01-v2/timing-summary.png)
