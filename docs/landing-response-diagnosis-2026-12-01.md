# Landing-response diagnosis — 1 December 2026

This continuation investigates the three failed moving interruption probes in
[the preceding experiment](supervised-motion-2026-12-01.md). Their original
2.708, 2.752 and 2.020 simulation-second stopping failures remain unchanged.
The fixed deadline is 1.5 seconds, including 0.5 continuous seconds at horizontal
speed no greater than 0.03 m/s. No coverage flight or hardware connection is used.

## Recorded requests and actual motion

`gazebo/audit_landing_response.py` independently reproduces the original actual
stopping measurements from the three preserved truth recordings. It separately
examines native trajectory velocity, estimated velocity and an approximate
horizontal position-loop request reconstructed from trajectory velocity plus
`MPC_XY_P` times position error. Latest local-position publication alignment is
0/4/0 ms in the three recordings. The reconstruction is diagnostic: it is not
logged internal controller state and does not include every constraint/filter.

| Original failed case | Native trajectory-velocity dwell, s | Reconstructed position-loop dwell, s | Estimated-velocity dwell, s | Actual stop confirmation, s |
| --- | ---: | ---: | ---: | ---: |
| Original gain | 1.080 | 2.560 | 2.720 | 2.708 |
| Response gain | 1.076 | 1.996 | 2.796 | 2.752 |
| Response gain, half speed | 0.932 | 0.892 | 1.052 | 2.020 |

Each diagnostic dwell uses the same 0.03 m/s / 0.5 s criterion on that signal,
measured from the native landing command. It is distinct from the qualification's
finite-difference actual-motion metric. Gaps over 0.1 s and nonfinite values reset
the diagnostic evidence window. Fast requested or estimated stopping cannot
replace the actual result. First logged ground contact follows the command at
2.704/2.692/2.684 s; the slower actual stop is confirmed before ground contact.

Results and full sample traces are in
`output/gazebo/landing-response-audit-2026-12-01-v3/`. The first audit attempt
stopped at a tuple/list normalization assertion; its partial CSV and exact source
are retained separately. Corrected normalization reproduces all original values
without rescoring or modifying them. The retained v2 audit has the same horizontal
results; v3 uses the proper vertical position gain for the unused diagnostic Z
column, keeping the complete CSV physically consistent.

## Native trajectory-component ablation

PX4's `PositionSmoothing::_generateTrajectory` synchronizes all three axes with
`VelocitySmoothing::timeSynchronization`. An offline comparison compiles the
installed native implementation and a copied implementation with synchronization
limited to XY. It also compares returning to an initial XY position with requesting
zero XY velocity and letting the integrated trajectory stop where it reaches.
Neither executable has a vehicle or network interface; neither changes PX4.

There are **84 component cases**: two synchronization implementations, two target
forms, three descent speeds (0/0.3/0.7 m/s) and seven initial horizontal states.
Three speed magnitudes come from the failed recordings; positive, negative,
diagonal and stationary controls are additional component cases. Acceleration
and jerk limits, finite output, final descent speed, sign symmetry, equal diagonal
axes and no unintended horizontal motion from rest pass. Per-axis jerk constraints
do not imply identical axis and diagonal stopping times.

At the slower recording's illustrative 0.061557 m/s starting speed and 0.7 m/s
descent request, commanded stop confirmations are:

| Component configuration | Commanded dwell confirmed, s | Maximum commanded XY displacement, m |
| --- | ---: | ---: |
| Native XYZ synchronization, return target | 0.888 | 0.022595 |
| Native XYZ synchronization, zero-velocity target | 0.936 | 0.025998 |
| Separate Z, return target | 0.632 | 0.007713 |
| Separate Z, zero-velocity target | 0.632 | 0.007883 |

The test assumes zero initial acceleration/vertical velocity and ideal tracking.
It does not reproduce complete `FlightTaskAuto` activation state, the estimator,
controller, airframe, floor or contacts. It is not an exact flight replay, a new
flight qualification or a justification to change landing behavior on its own.
The native generator already meets the deadline in this idealized comparison;
reducing generator delay alone may leave the actual response failure unresolved.
No copied smoothing change is integrated into a PX4 binary or runner.

Source, commands, native headers, binaries, raw CSVs and results are preserved in
`output/gazebo/landing-smoothing-ablation-2026-12-01-v2/`. The original compile
failure due to a missing standard header is also retained.

## Observation-only matched simulator pair

The next measurement adds only `vehicle_local_position_setpoint` and
`vehicle_attitude_setpoint` to the private simulator ULog topic list. This records
the processed controller velocity/acceleration/thrust request and attitude target
that were missing from the earlier captures. It does not expose the horizontal
velocity integrator as a separately logged signal, so attribution to that term
requires further evidence.

The wrapper is `gazebo/capture_landing_diagnostics.py`. The same slow 0.5 m / 12 s
probe, gain 3.6, isolated binary, world/model, estimator, safety supervisor,
same-flight map gate and all qualification thresholds remain fixed. The two extra
topics enter configuration matching; the interruption case requires a separately
passing clean capture with identical source/protocol/configuration. Extra logging
can affect execution load, so timing and packet completeness are independently
checked again rather than assumed unaffected. **65 focused tests pass** before
capture, including the six new logger-validation and signal-dwell checks.

The instrumented clean capture passes all combined checks: 44 accepted map scans,
784 confirmed free cells, zero current/ever false-free cells, confirmed flight
and descent envelopes, 0.501391 m actual displacement, 0.736677 m motion extra
clearance and 0.066138 m maximum time-aligned tracking error. The minimum across
initial hover, mapping and movement is 0.677270 m. Both new telemetry streams are
present. After confirmed landing/disarm and log closure, the cleanup helper had
to SIGKILL the owned Gazebo process; its exit code -9 is preserved. PX4 and all
other capture processes exit zero. This cleanup event is separate from flight
qualification and does not authorize killing unrelated processes.

The matching interruption capture **fails only `horizontal_stop_confirmed`**.
It builds 45 scans / 792 confirmed free cells, with no current/ever false-free
cells and both envelopes confirmed. The aircraft is actually translating at
0.059500 m/s before the native landing command. Sustained stopping again takes
**2.020 simulation seconds**; post-command displacement is **0.034758 m**. Motion
extra clearance is 0.734888 m; minimum initial-hover/map/motion clearance is
0.678194 m. The healthy IMU/fusion/reset, latched inhibition, one landing command,
no later mission writes, dispatch, ACK, mode transition and disarm checks pass.
All capture processes exit zero in this trial.

The measured controller-output audit provides the missing distinction:

| Instrumented interruption signal | Dwell confirmed after native landing command |
| --- | ---: |
| Logged processed controller XY velocity request, including position correction | **0.900 s** |
| Logged estimated XY velocity | **1.052 s** |
| Actual motion, original qualification method | **2.020 s** |
| Actual diagnostic velocity using a separate 40 ms centre difference | 2.028 s |
| First logged ground contact | 2.684 s |

The original physical stop is confirmed before ground contact but remains too
late. The separate centre-difference diagnostic agrees closely; it does not
replace or overwrite the original scorer. The controller audit has 335 native
samples before ground contact, at most 8 ms apart, with zero publication alignment
age for the joined local-position and attitude records.

Between +1.0 and +1.5 seconds, mean actual north velocity is **-0.036603 m/s**,
while mean estimated north velocity is **-0.024016 m/s**. The negative sign is
the return movement. The estimate therefore understates the return speed across
the 0.03 m/s stop threshold. Maximum horizontal velocity-estimate error in that
window is 0.020422 m/s; in the preceding half second it reaches 0.021107 m/s.
Mean full-quaternion attitude error is 0.404/0.438/0.289 degrees in the first
three half-second windows, so attitude response also needs examination rather
than being assumed instantaneous. A small angle error can matter for these
small requested horizontal accelerations.

These observations locate a mismatch between requested/estimated stopping and
actual response; they do **not** isolate a single causal gain, prove estimator
time lag, prove an integrator fault or establish a corrective parameter value.
No control correction, copied smoothing change or speed is promoted. The new
pair measures the same unresolved response, not full-mission repeatability.

Captures are in `output/gazebo/landing-diagnostics-{clean,silence}-2026-12-01/`;
combined independent scores use the corresponding `*-analysis-*` folders.
Processed controller/attitude traces and staged measurements are in
`output/gazebo/landing-controller-{clean,silence}-audit-2026-12-01/`.

## Next investigation and preservation

Use the preserved time-aligned velocity, position, attitude, LiDAR odometry and
IMU data to distinguish velocity-estimation lag/bias from attitude and velocity
loop response during descent. Check signal timestamps and measurement-to-estimate
delay explicitly. A perfect-velocity counterfactual may be used only offline to
bound sensitivity; Gazebo truth must not enter live navigation. The processed
controller output already requests stopping within the deadline, so a faster
trajectory generator alone is not a demonstrated correction. Do not change gains,
estimator freshness, timestamps or stop thresholds merely to obtain a pass.

Keep the translating-response gate closed before another coverage mission. A
subsequent bounded simulator change needs its own declared rationale, regression
checks, passing clean prerequisite and independently scored moving interruption.
Full-mission time/battery effects, frozen-configuration 99%+ repeatability and
further honest gains remain after that gate. Neural decision acceleration and
recognition/cooperative tracking remain later project phases.

The integrity report and source archive are under
`output/gazebo/landing-response-diagnosis-evidence-2026-12-01/`. The manifest
indexes recording bytes in their existing folders. The ZIP contains source,
protocols, scores and offline component evidence, not the large flight recordings;
preserve the entire project including `output/`. Initial failed tool attempts,
the original failed flight scores and prior archives are retained. Integrity
success does not turn a failed flight into a qualified response.

Best passing coverage remains **1,785/1,788 (99.83%)**; the latest coverage flight
remains rejected. Maximize honest current confirmations with consistent 99%+ as
the floor. The denominator, classifier thresholds, negative beam regression,
historical recordings and handoff prompt remain fixed.
