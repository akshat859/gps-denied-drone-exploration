# Opt-in offboard supervision — 1 December 2026

## Scope and current decision

This continuation connects the latched diagnostic fault signal to an **opt-in
adapter around the existing Hover controller**. It exercises the inherited
setpoint pump and rejects new registered-route entry after a fault. The
historical runner and its 32 frozen production files are unchanged.

All captures are unarmed local PX4/Gazebo tests. Arming is disabled by the adapter;
no offboard mode change, airborne movement, navigation qualification, physical
landing or clearance result is claimed. The full Hover mission startup and
cleanup sequence have not yet been exercised through the adapter. The ground
test disables external-position feeding; it does not supply truth positions to
navigation or claim valid position control.

The objective remains maximizing honest **current confirmed coverage**, with
repeatable 99%+ as a floor. Best passing coverage is still **1,785/1,788 (99.83%)**,
with the same 223.5 m³ reference denominator. The latest coverage flight remains
rejected at 1,763/1,788 (98.60%). No coverage, classification threshold, recording,
mission budget, clearance rule or historical score changes in this continuation.
Neural acceleration and recognition/cooperative tracking remain later phases.

## Direct command path

`gazebo/supervised_offboard.py` wraps the existing `Hover` class through a private
transport facade. The adapter checks qualification before a target-bearing pump,
registered-route entry or movement entry. The underlying transport also checks
every queued mission message again at transmission, so an earlier proposal or
enqueue cannot authorize a command after inhibition.

One I/O thread owns pymavlink receive, message encoding and UDP writes. It serves
ordinary queued messages and is woken directly by the diagnostic worker when a
fault latches. Under the same short lock it inhibits future mission commands,
discards queued mission messages and requests one MAV_CMD_NAV_LAND. It services
that request before ordinary queued traffic. Heartbeats, external-position
feeding and normal cleanup remain available; duplicate landing requests are
suppressed. Unit tests exercise queued-setpoint removal, mode/setpoint rejection,
route-entry checks, arming rejection and one-shot dispatch without a controller
pump.

The wrapper binds this transport only to the owned local SITL UDP endpoint. The
native sensor voter, stabilization, estimator settings and historical controller
checks are retained. This adapter is outside the ordinary coverage runner and
has not been promoted for coverage flights.

The installed pymavlink UDP implementation can return from `write` after a socket
error without raising it. Accordingly, **return from the command API is not
proof of delivery**. The independent receive owner records PX4 COMMAND_ACK and
its result. Acknowledgement establishes command acceptance, not physical landing
or a safe flight-mode transition.

## Protocol declared before capture

All attempts preserve a `declared-protocol.json` written before starting PX4.
The limits are unchanged across the synchronous and asynchronous logging batches:

| Criterion | Declared value |
| --- | --- |
| Diagnostic warm-up | 20 simulation seconds |
| Native-to-supervisor diagnostic age | At most 100 wall ms |
| Independent input/voter silence watchdog | 250 wall ms |
| Fault detection → completed landing-command API call | Less than 50 wall ms |
| API completion → accepted PX4 ACK, while PX4 remains running | Less than 500 wall ms; result 0 |
| Mission writes after inhibition | Zero |
| Arming commands / airborne runs | Zero / zero |

Cases use the same isolated PX4 binary and static room, with speed factor 0.5:

* **Clean:** 55 elapsed simulation seconds, including warm-up; no injected fault.
* **Native fault:** 75 elapsed simulation seconds; the opt-in 120 wall-ms relay
  delay begins at 62.500 absolute simulation seconds. PX4's unchanged 40 ms voter
  rejects stale packets. Expected first fault must follow that delay.
* **Diagnostic silence:** 55 elapsed simulation seconds; suppress the observer's
  diagnostic feed for 450 wall ms after 30 elapsed simulation seconds. Deliberately
  block the main loop for 650 wall ms at the same point. Detection, command API
  completion and ACK must all occur before that wait ends. This controlled wait
  is not a benchmark of real mapping or CPU-bound planning.
* **Owned PX4 exit:** end only the unarmed PX4 process started by the harness,
  using SIGINT after 30 elapsed simulation seconds. The diagnostic pipe must
  close and the route gate must remain latched. No ACK or physical recovery is
  expected from an exited controller. A send attempt does not recover that
  controller or qualify an airborne response.

The first three cases retain a one-simulation-second logger tail outside the
study window. The exit case ends at the injected shutdown and has no tail.
All timings use the same Linux CLOCK_MONOTONIC_RAW as the native diagnostic
stream. Simulation timestamps select the study windows and test sample continuity;
they are not substituted for wall-clock response time.

## Preserved failed attempts and logging correction

The initial wrapper completed a clean unarmed capture, then failed its post-run
hash assertion because a dictionary key was a string rather than a Path. That
attempt and its exact source snapshot are retained; it is not counted as a
completed four-case batch.

The next complete batch (`...capture-2026-12-01-v2`) **failed qualification**:

| Case | Result | Evidence |
| --- | --- | --- |
| Clean | Failed | Uninjected diagnostic delivery reaches 149.492 ms at first fault; stays latched |
| Native fault | Failed | Earlier diagnostic staleness precedes the intended native fault; dispatch takes 61.001 ms, exceeding the 50 ms limit |
| Diagnostic silence with main-loop wait | Passed its unarmed response checks | Watchdog observes 250.079 ms silence; API call follows detection by 2.647 ms; accepted ACK follows by 26.038 ms, while main loop is still waiting |
| Owned PX4 exit | Passed its command-inhibition checks | Pipe closure latches; API attempt follows by 4.615 ms; no ACK claimed |

The clean case's first rejected record reaches the pipe reader approximately
0.058 ms after native emission but is processed about 149.435 ms later. The
synchronous implementation writes audit data under the observer lock, and writes
and flushes state events before handing the stop request to the transport. This
places disk waits on both diagnostic processing and command dispatch. These
measurements locate the delay after receipt; they do not by themselves identify
the operating system's exact reason for every pause.

`gazebo/async_audit_writer.py` now owns the disk writes on a separate thread. The
supervisor enqueues original telemetry and event records in a bounded queue and
continues processing and dispatching. Queue overflow and writer errors are
explicit faults; audit failure latches the supervisor. At shutdown the writer
drains, and the audit checks compare every native diagnostic line with the saved
telemetry, plus exact enqueued/written/file-line counts. Lost audit data cannot
qualify as a successful recording. A shutdown error is deferred until the harness
has preserved the original raw logs and failure metadata.

Four new focused tests exercise a deliberately blocked writer without delaying
the live stop action, bounded overflow, an explicit disk error and the resulting
live latch. **35 focused tests passed** with the asynchronous implementation.
The synchronous batch remains failed; its 100/250/50/500 ms limits are unchanged.

## Completed asynchronous batch

All four cases in `output/gazebo/offboard-supervisor-capture-2026-12-01-v3/`
passed their **declared unarmed command-path checks**, with sources fixed
throughout the batch. The independent raw-data audit preserves the following:

| Case | Final state | Detection → command API completion | API → accepted ACK | New route entries rejected |
| --- | --- | ---: | ---: | ---: |
| Clean | OPEN, no faults or stop command | — | — | 0 |
| Native fault | LATCHED on native sensor rejection at 62.560 s | 0.172 ms | 30.904 ms | 158 |
| Diagnostic silence | LATCHED after 251.460 ms without input | 0.599 ms | 26.452 ms | 258 |
| Owned PX4 exit | LATCHED on actual diagnostic pipe closure | 0.260 ms | No ACK expected or observed | 1 |

The silence case's command and ACK both occur during the measured main-loop
wait. Every fault case issues one stop request; no mission message is transmitted
after inhibition. In the native and silence cases, later healthy inputs do not
reopen the gate. The exit case demonstrates inhibition after losing the owned
controller, with an explicitly unacknowledged send attempt.

| Active native-emission → worker timing | Records | Median | p95 | Maximum |
| --- | ---: | ---: | ---: | ---: |
| Clean | 17,500 | 0.142 ms | 0.364 ms | 5.282 ms |
| Native fault | 27,495 | 0.144 ms | 0.386 ms | 55.747 ms |
| Diagnostic silence, excluding intentionally suppressed records | 17,384 | 0.142 ms | 0.372 ms | 33.800 ms |
| Owned PX4 exit | 5,000 | 0.143 ms | 0.347 ms | 2.833 ms |

The native-fault case records an individual **237.377 ms audit write** and a
maximum observed audit queue depth of 58. All 38,348 queued audit records are
written. Diagnostic delivery still remains within 100 ms and dispatch within
50 ms. The blocked-writer regression and this capture support separating audit
I/O from fault handling; they do not establish a universal host scheduling bound.
All four audit queues drain with exact record counts and no errors or overflow.

ULog study-window source/raw/integrator/estimator-input counts are:

| Case | Actual post-warm-up ULog window | Gazebo source / raw per sensor | Integrator / estimator input |
| --- | ---: | ---: | ---: |
| Clean | 35.096 s | 8,775 / 8,775 | 8,775 / 8,775 |
| Native fault | 55.000 s | 13,751 / 13,751 | 13,751 / 13,746 |
| Diagnostic silence | 35.000 s | 8,751 / 8,751 | 8,751 / 8,751 |
| Owned PX4 exit | 10.000 s | 2,501 / 2,497 | 2,497 / 2,497 |

The clean case's requested duration is exceeded by 0.096 simulation seconds at
the first qualifying main-loop observation of the end condition. Its live
activation also occurs at a later attitude observation than the evaluator's
fixed 20-second warm-up boundary. Inclusive ULog counts therefore differ from
live accepted-record counts; the audit reports the actual windows rather than
forcing identical counts. It does not change a flight mission budget.

All logged raw rows join uniquely to Gazebo values, retain 4 ms intervals and
matching sample/publication timestamps, with no internal source-sequence gaps or
ULog dropouts. All recorded states are unarmed and landed; HIL is disabled.
The first three cases contain the full source window in each raw ULog stream.
The exit case has four terminal source measurements absent from each raw ULog
stream; that shutdown-boundary deficit remains explicit. All saved integration
periods are 4 ms. The five native-fault omissions are diagnosed as native timeout
rejections with no consuming bookkeeping copy and remain a delivery failure.

## Raw-data and interpretation limits

Raw IMU checks join unique sensor values back to Gazebo measurements and retain
the original 4 ms source intervals. The native-fault batch's five omitted
estimator inputs remain omissions; detecting an invalid mission does not convert
it to complete delivery. No native timeout or integration-time bound is relaxed.

During the synchronous exit case, Gazebo records 2,501 source measurements in the
selected ten-second post-warm-up window, but each raw sensor ULog stream contains
2,496 matched rows. The five terminal source measurements absent from the ULog
are disclosed, rather than shortening the window or declaring complete source
delivery. Logged rows match uniquely and have no internal gaps; terminal logging
coverage and fault-response qualification are separate claims. The refined audit
reports this deficit explicitly.

Development captures use changing implementations. Neither successful cases
chosen from them nor a single passing four-case batch establish mission
reliability, a frozen coverage repeatability result or robustness across layouts.
Diagnostic response time is also separate from mapping/planning latency,
sensor-to-command latency, command-to-motion delay and safe flight speed.

## Reproduction and retained evidence

The preserved normal PX4 build is
`output/gazebo/imu-live-supervisor-build-2026-12-01/`; its binary SHA-256 remains
`be6fee1b751cb10b32704c651e193c129cd13a15e04a52881517902139bd1e5f`.
The installed PX4 binary and checkout remain unchanged.

The capture command is:

```powershell
wsl -d Ubuntu-24.04 --cd /path/to/gps-denied-drone-exploration --exec python3 gazebo/capture_supervised_offboard.py --build output/gazebo/imu-live-supervisor-build-2026-12-01 --models output/gazebo/lidar-east-wall-second-view-2026-11-24/models --output output/gazebo/CHOOSE-A-FRESH-OUTPUT
```

The wrapper refuses an existing output folder, running PX4 or an occupied UDP
14550. It snapshots all capture sources before starting and checks them after
each case. Analyses are under `output/gazebo/offboard-supervisor-analysis-2026-12-01-v2/`,
its `-v2-refined` continuation and `...-v3/`. The refined version explicitly
distinguishes exact logged-row matches from complete terminal source coverage in
the exit case. The final integrity archive is under the v3 analysis's `evidence/`
directory. It preserves both failed and subsequent attempts, original sources,
protocol, full raw captures, command timestamps, audit queue statistics and
focused-test logs. Nine unarmed native captures were performed in this
continuation: the interrupted wrapper's clean case and two complete four-case
batches. They are retained separately, without a combined mission-success rate.

## Next engineering step

Next exercise the full opt-in Hover lifecycle in a separately declared
controlled simulator trial. Qualify estimator
reset handling during startup/arming, actual offboard exit and landing-mode
acknowledgement, stopping motion, descent behavior and disarm. Preserve explicit
abort reasons; a validity fault cannot count as an uninterrupted valid mission.

Then independently validate settled-hover and moving-segment actual extra
clearance of at least **0.150 m**, together with the existing path/pose checks,
before another coverage flight. Freeze that configuration for the planned 99%+
repeatability batch and further honest coverage gains. The current mapped
envelope, descent checks, evidence rules and fixed denominator remain binding.
