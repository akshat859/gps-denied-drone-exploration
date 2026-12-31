# Nearby waypoints before distant exploration goals

The optional planner changed nine proposals in 563 replay checkpoints.
The first two flights used no substitute waypoint. A traced repeat
used two and qualified. The buffered control confirmed all 13 forecast
additions before stopping early. Keep the option off by default.
All attempts remain separate from the frozen [4/10
reference series](reference-series-01.md).

## When the first waypoint changes

An initial comparison across 20 recordings found 92 decisions that
started a new exploration goal beyond the current section. A nearby
view can look attractive in isolation, especially when the direct
route already passes through the same area. The planner therefore
compares **distinct frontier cells across the whole proposed trip**.

For a new exploration goal requiring more than two conservative
sections, the planner finds the highest-gain unvisited viewpoint
reachable in one section. It excludes negative-height rewards and
requires at least half the predicted visibility of the final goal.
The first section includes the connector to the grid. A separate
search checks the onward route using the remaining budget. Both legs
require a confirmed swept envelope and descent column.

The forecast uses the recorded LiDAR model at the first endpoint and
subsequent section endpoints, reserving a grid step per future section.
It counts each predicted cell once and divides by a cost estimate of
six seconds per meter plus four seconds per section. This estimate
excludes mapping pauses and future map changes. The alternative must
increase both the distinct cell count and the estimated rate. It may
add at most one section per decision and must fit the original mission
budget. The distant goal stays active and is revalidated on the next
map. Retained goals and verification stops are excluded.

## Replay results

All 563 snapshots from 25 recordings passed the existing replay checks.
The set includes 91 historical, 230 frozen reference and 242 RAM-backed
snapshots. There were 543 proposed routes, minimum extra clearance
0.245 m and zero false-free cells. The separate audit reconstructed the
two paths for each changed decision, checked their clearance and
recomputed the visibility and section counts.

| Recording | Decision | Direct predicted cells | Via nearby waypoint |
|---|---:|---:|---:|
| Buffered 4104 | 9 | 10 | 17 |
| Control 4103 | 12 | 10 | 13 |
| Control 4107 | 8 | 16 | 19 |
| Reference 4102 | 1 | 37 | 38 |
| Reference 4103 | 12 | 11 | 22 |
| Reference 4105 | 1 | 36 | 37 |
| Reference 4105 | 8 | 15 | 22 |
| Reference 4106 | 10 | 17 | 18 |
| Verification view 4103 | 8 | 14 | 24 |

Summing independent comparisons gives 44 additional predicted
observations, 10 m more travel and five more sections. Restricting the
forecasts to reference-free cells after selection gives a net increase
of 37 observations. These are neither measured confirmations nor a
single mission's gain. On verification view 4103 at decision 8, the
route length increased from 13.50 to 17.50 m and the conservative
section count from six to seven. Only the original scans are available.

## Initial PX4/Gazebo attempts

Both flights used above-floor planning, buffered mapping and temporary
logs in RAM. Only the nearby waypoint experiment was enabled. Both
landed and disarmed with GPS unfused, continuous LiDAR, no false-free
cells and no unsafe proposals. Neither qualified.

| Metric | 4103 | 4105 |
|---|---:|---:|
| Completed sections | 24 | 22 |
| Current confirmed / 1,788 | 1,770 (98.99%) | 1,758 (98.32%) |
| Blocked / unknown | 13 / 5 | 26 / 4 |
| Minimum extra clearance | 0.234 m | 0.236 m |
| Maximum path error | 0.031 m | 0.021 m |
| Matched pose sends | 12,091 / 12,091 | 10,680 / 10,680 |
| Median mapping and planning pause | 7.60 s | 7.22 s |
| Commanded distance | 50.83 m | 39.83 m |

Seed 4103 passed every check except the 1,771-cell floor. At decision
9 the nearby forecast increased from 35 to 40 cells, but travel
increased from 6.50 to 8.50 m and estimated gain fell from 0.686 to
0.597 cells per second. At decision 13 the local view predicted four
cells against twelve at the endpoint and would add two sections.

Seed 4105 at decision 13 predicted three local cells against eleven at
the endpoint. It failed the half-gain screen even though the full
route forecast improved from 12 to 16.

## Isolating the half-gain rule

We checked the ten reference and ten RAM-backed recordings using the
rebuilt nearby maps, then both fresh flights using their captured maps.
Skipping only the half-gain rule admitted eight additional proposals.
All passed the recorded envelope, section and travel checks with at
least 0.249 m extra clearance. Each row starts from an independent
snapshot. The existing nine substitutions were skipped.

| Recording | Decision | Local / goal | Direct → proposed cells | Extra m | Extra sections | Added targets missing at finish |
|---|---:|---:|---:|---:|---:|---:|
| Verification view 4103 | 16 | 1 / 7 | 8 → 9 | 1 | 1 | 1 |
| Control 4107 | 4 | 16 / 43 | 59 → 62 | 0 | 0 | 0 |
| Review 4107 | 9 | 4 / 13 | 15 → 16 | 0 | 0 | 0 |
| Reference 4101 | 17 | 1 / 3 | 3 → 4 | 1 | 1 | 0 |
| Reference 4102 | 10 | 2 / 7 | 7 → 9 | 1 | 1 | 0 |
| Reference 4106 | 14 | 2 / 8 | 9 → 11 | 0 | 1 | 0 |
| Reference 4109 | 12 | 5 / 13 | 17 → 21 | 3 | 1 | 1 |
| Nearby 4105 | 13 | 3 / 11 | 12 → 16 | 3 | 1 | 1 |

The last column intersects newly predicted cells with reference-free
cells absent from the original final free map. Geometry and final maps
enter only after route selection. No lost prediction intersected that
missing set. Three changes affect already passing flights (reference
4101, 4102 and 4109). Neither zero-cost change targeted a missing cell.
Nearby 4103 still had no substitute. Keep the screen for now. There are
no scans along these alternatives to establish a coverage improvement.

Using original maps throughout also yielded eight screened proposals,
with 4101 changing to decision 9. Historical goals can differ from the
rebuilt planner's goals. Filter on `screened` when comparing these runs.

## Clock checks during the mission

The 4105 controller rejected entry to section 23 when the native send
and peer timestamps were 100.369 and 100.438 wall ms old, both beyond
100 ms. Source advance age was 86.986 ms. Receipt age was 100.233 ms
against a separate 250 ms silence limit. The clock
transport returned to warmup later, at a receipt age of 139.741 ms.
The LAND API completed 44.102 ms after rejection. The encompassing
native receipt gap was 145.317 ms. Gazebo advanced 15 ticks over
137.754 wall ms, with a longest tick of 17.166 ms. This rules out a
single long Gazebo tick in that interval but does not identify the
cause. The independent clock and pose report failed its prerequisite
for a qualified lifecycle. All pose sends matched. Preserve the timing
limit.

The PX4 voter interval at warmup lasted only 8.10 ms. Looking across
the full native send interval revealed a 111.94 ms voter gap and a
111.80 ms packet gap. The voter advanced just 4 ms in simulation time.
The cross-process comparison below examines the same pause.

The table compares native send age immediately before replacement
(clipped at first LAND completion) with ages recorded at actual wire
admissions. All values are wall milliseconds from gate opening onward.
Rejected attempts are separate from the two admitted columns.

| Recording | Peak age | Oldest pose admission | Oldest mission admission |
|---|---:|---:|---:|
| Nearby RAM 4105 | 158.99 | 60.25 | 85.71 |
| Buffered fresh 4104 | 118.72 | 92.16 | 95.86 |
| Buffered fresh 4106 | 110.06 | 49.80 | 91.94 |
| Buffered fresh 4108 | 109.22 | 81.02 | 86.34 |
| Floor fresh 4105 | 113.16 | 63.29 | 97.19 |
| Nearby RAM 4103 | 81.60 | 64.58 | 81.49 |
| Buffered RAM 4104 | 94.38 | 67.26 | 93.19 |
| Review RAM 4106 | 73.34 | 73.26 | 63.43 |
| Verification view RAM 4110 | 73.28 | 67.55 | 52.65 |
| Reference 4101 | 104.35 | 86.20 | 68.67 |

Reference 4101 passed despite a peak over 100 ms. Nearby 4105's
largest gap occurred earlier than the rejection and included a
137.28 ms Gazebo tick. Floor 4105 rejected odometry with a native age
of 111.19 ms while the peer age was just 13.53 ms. A mission peak
alone cannot identify the failed check or a common cause.

## Clock delivery across processes

At the nearby 4105 stop, **the delay was already present at the native
Gazebo clock callback**. Between simulation times 712.184 and 712.188 s,
Gazebo logged 16.59 ms elapsed. The independent native callbacks were
122.21 ms apart. Python observed the second callback 6.03 ms later.
The full 111.94 ms PX4 voter pause fell inside the native callback gap.
Improving only the Python reader would leave that gap unexplained.

For each clock stop the trace selects the native callback interval
with greatest overlap between the two PX4 confirmation sends. It
matches both simulation stamps to Gazebo's elapsed time and compares
host timestamps using the raw monotonic clock. The source column is
the matching step, which can differ from the longest Gazebo step.
The final column counts native callbacks strictly inside the selected
voter gap and confirmation window. Durations are wall milliseconds.

| Stop | Source | Native callbacks | Python reads | PX4 voter | Callbacks during voter gap |
|---|---:|---:|---:|---:|---:|
| Nearby RAM 4105 | 16.59 | 122.21 | 128.18 | 111.94 | 0 |
| Buffered fresh 4104 | 122.06 | 132.76 | 132.32 | 132.40 | 1 |
| Buffered fresh 4106 | 11.96 | 15.14 | 15.43 | 141.50 | 16 |
| Buffered fresh 4108 | 7.18 | 21.91 | 21.91 | 116.16 | 13 |
| Floor fresh 4105 | 8.00 | 32.09 | 73.75 | 40.09 | 2 |

These stops warrant different investigations. On buffered 4104 most of
the interval was already visible at the simulator. On buffered 4106 and
4108 the independent reader continued through PX4 silence. Floor 4105
also shows 41.69 ms between the second native callback and Python read.
The native reader and PX4 subscribe separately. Their overlapping gaps
do not establish a causal order or measure absolute transport latency.

The five comparison flights in the preceding table also show why
overlap alone is a poor failure indicator. At peak native age, buffered
RAM 4104 had 61.47 ms of shared silence and verification view 4110 had
23.38 ms. Both passed. Nearby 4103, review 4106 and reference 4101 had
less than 1 ms of overlap between the selected native and voter gaps.

None of those five captures included scheduler samples. For comparison,
three December 19 recordings have Linux scheduling counters. The trace
uses the mission peak for each, with 30 ms on either side of its send
interval. On the RAM PX4 and shared local simulation runs, the MAVLink
receiver accumulated 23.76 and 25.93 ms of runnable wait. On the dual
trace run the sampler itself went 195.50 ms between reader samples.
These counters omit blocked time and cannot establish the cause of
the later 4105 pause.

## Traced repeat of 4105

The repeat **qualified at 1,777/1,788 (99.38%)**. It used the same seed,
above-floor buffered mapper, nearby option, RAM staging, CPU placement
and timing limits as the earlier 4105 attempt. The only planned change
was running the existing [scheduler sampler](dual-supervisor-coverage-2026-12-19.md#reproducing-the-timing-audit)
alongside the capture. Both processes exited successfully.

All 24 sections completed. The vehicle landed and disarmed with GPS
unfused and continuous LiDAR. Eleven reference-free cells remained
blocked and none unknown. There were zero false-free cells or unsafe
proposals. Minimum extra clearance was 0.236 m, maximum path error
0.026 m and commanded distance 46.34 m. All 11,595 pose sends matched
the flight log. The median mapping and planning pause was 7.68 s.

The scored leg endpoints matched both proposed substitutes. The audit
below tracks reference-free cells forecast only for the nearby route.
Continuous confirmation requires membership in every later free map.

| Decision | Direct → nearby forecast | Planned extra travel | Added cells free on next map | Continuously free | Free at finish |
|---|---:|---:|---:|---:|---:|
| 1 | 36 → 37 | 0 m | 7/7 | 7/7 | 7/7 |
| 12 | 9 → 15 | 3 m | 6/6 | 4/6 | 6/6 |

At decision 1 the next map also confirmed all six cells predicted only
for the direct route. At decision 12 the detour forecast one additional
section. Cells (9, 2, 1) and (11, 0, 1) later became blocked and returned
to free. These observations show what the flown route measured. The
direct route was never flown from those exact maps.

Native age peaked at 84.825 ms, below the 100 ms limit. The oldest
admitted pose and mission samples were 72.913 and 77.308 ms. The
selected Gazebo step took 20.20 ms, native callbacks were 37.93 ms
apart and the PX4 voter gap was 37.98 ms. Across the padded scheduling
window, the transport owner accumulated 19.62 ms of runnable wait,
the Python reader 8.46 ms and the PX4 MAVLink receiver 0.65 ms.
Each thread had 14 samples with a maximum spacing of 14.01 ms.
The earlier rejection did not recur. This result cannot establish its
cause or show that tracing improves reliability.

## Traced buffered control

Fresh buffered-only replays passed 321 checkpoints across 15 recordings.
The 311 proposals had at least 0.245 m extra clearance. The first traced
control attempt lost its session during section 10. Only launch records
and logs survived in `clock-delivery-control/ram-4105`. It is unscored.
The separate retry used a persistent working directory. Both used seed
4105 with nearby exploration disabled.

The retry matched the traced nearby flight's common sources, sampler,
simulator inputs, CPU placement and declared protocol apart from the
nearby option. The initial maps already differed on 11 reference cells.

| Measure | Nearby | Buffered control retry |
|---|---:|---:|
| Completed sections | 24 | 21 |
| Confirmed at checkpoint 1 | 952 | 955 |
| Confirmed at checkpoint 22 | 1,771 | 1,753 |
| Confirmed at last map | 1,777 | 1,753 |
| Last blocked / unknown | 11 / 0 | 27 / 8 |
| Qualified | Yes | No |

At checkpoint 22, 27 cells were free only on the nearby map and nine
only on the control map. The control confirmed all seven additions from
decision 1 by checkpoint 2. It confirmed four of the six from decision
12 by checkpoint 13 and the remaining two at checkpoint 14. All 13
were still free at the control's last map. The nearby run reached two
of those targets one checkpoint sooner. Neither the 18-cell difference
at checkpoint 22 nor the 24-cell final difference isolates a planner effect.

The control landed and disarmed with GPS unfused, zero false-free cells,
zero unsafe proposals and 0.229 m minimum extra clearance. LiDAR continuity
failed. All 10,349 pose sends matched the log. During section 22 the
controller rejected odometry at a native age of 115.696 ms. Peer age
was 0.528 ms. LAND completed 13.944 ms after rejection.

The longest Python read gap was 91.212 ms. The corresponding native
callbacks were 8.040 ms apart and the second took 83.214 ms to reach
Python. A different step had the longest native gap (10.568 ms).
The longest PX4 voter gap was 9.490 ms. A TIMESYNC response with
36 ms round trip repeated sequence 68906 and could not refresh the
confirmation. The next request expired and two more were outside the
guard before rejection.

In the padded trace window the owner and reader accumulated 3.98 and
3.53 ms of runnable wait. The owner decided on a reply 78.76 ms before
logging that exchange.

## TIMESYNC reply timing

The control's delayed reply was the longest of 66,935 eligible exchanges
from measured gate opening to first LAND completion. The audit selects
each flight's longest decision-to-event interval independently. These
intervals do not necessarily coincide with the largest native age or a stop.

| Seed 4105 recording | Decision to event (ms) | Decision to PX4 (ms) | PX4 to event (ms) | Interpreter wake gap overlap (ms) |
|---|---:|---:|---:|---:|
| Buffered control retry | 78.757 | 78.239 | 0.518 | 78.674 |
| Traced nearby pass | 19.734 | 0.055 | 19.679 | 0 |
| Initial nearby | 31.765 | 0.103 | 31.662 | 31.200 |
| Floor fresh | 38.274 | 0.068 | 38.205 | 33.937 |

The audit pairs the measured remote response with the original native
request time reconstructed from PX4's simulation timestamp minus its
round trip. The control reply had a 36 ms simulation round trip and
failed the native freshness update. It remains useful timing evidence.
The three table durations use raw host time. The event timestamp precedes
JSON serialization and queueing. The signed PX4-to-event difference can
be negative if PX4 records its result after Python timestamps the event.

An 86.083 ms interpreter wake interval overlapped nearly the entire
control delay. No recorded garbage collection overlapped it. The probe
records generation 2 collections and shorter-generation collections
lasting at least 5 ms. In the enclosing 96.992 ms scheduler sample window,
the transport owner accumulated 79.048 ms of CPU time and 0.257 ms of
runnable wait. Counter updates can arrive in bursts. This evidence makes
owner starvation a poor explanation for the full interval. It cannot
distinguish Python execution, native library work or socket delivery.

## Instrumented motion trials

The opt-in `gazebo.capture_timesync_motion` entry point measures raw wall
and owner thread CPU time at service entry, send entry, connection write
entry and return, send return and exchange recording entry. Preparation
includes guard acquisition. Write time includes waiting to resume Python.

Both runs passed motion, clock, landing brake and heading checks.
Each eligible exchange from gate opening to first LAND had six samples
and one matching PX4 record. Durations are wall ms unless labeled CPU.

| Measurement | Clean | Diagnostic silence |
|---|---:|---:|
| Matched exchanges | 4,221 | 3,036 |
| Longest decision to Python event | 13.772 | 12.207 |
| Write during that exchange | 13.653 | 12.145 |
| Write CPU during that exchange | 0.038 | 3.823 |
| Decision to PX4 during that exchange | 0.053 | 0.095 |
| Longest decision to PX4 across all replies | 12.484 | 22.415 |
| Write during the longest decision to PX4 | 0.014 | 0.027 |

The slowest Python returns occurred after PX4 had already processed
the reply. During each longest decision-to-PX4 interval, the owner
logged its exchange within 0.07 ms. Both of those PX4 records reported
12 ms simulation round trips and could not refresh the native gate.
Neither short trial reproduced the control's 78 ms delay.

The capture script and scores are in `output/gazebo/timesync-phase-audit`.
Recompute the summaries from the project root with

```bash
python3 -m gazebo.inspect_timesync_pause output/gazebo/timesync-phase-audit/{clean,fault}
```

## Instrumented coverage

The fresh buffered 4105 simulation with reply timing and scheduler
sampling **passed all five checks**. It completed 24 sections, landed
and disarmed with continuous LiDAR and GPS unfused. All 10,950 pose
sends matched the flight log. Minimum extra clearance was 0.236 m and
maximum path error was 0.021 m. No false-free cells or unsafe proposals
were recorded.

The final map confirmed 1,777 of 1,788 reference cells (99.38%), leaving
11 blocked and zero unknown. Nearby exploration was disabled. The traced
nearby pass reached the same count, with five final cells unique to each
flight. Commanded travel was 43.83 m here and 46.34 m on the nearby pass.
Local verification at decisions 16 and 18 used two of 24 sections. Both
targets at each stop became free on the next map and stayed free. Keep
nearby exploration opt-in. These attempts remain separate from the
frozen 4/10 series.

The longest decision-to-event interval lasted 19.744 ms. The connection
write took 19.697 ms of wall time and 0.107 ms of thread CPU, with PX4
recording the reply after 0.108 ms. The longest strictly matched delay
to PX4 occurred on a different exchange (19.721 ms, 0.021 ms write).

All 70,824 eligible exchanges carried complete phase samples. The offline
audit paired 70,823 to PX4 by both timestamps. At simulation time
241.504 s a single record shared the remote stamp but implied a request
at 241.508 s. This one-tick discrepancy stays unmatched and excluded
from the native maximum. The offline pairing is separate from the live
clock gate and the scored pose lineage.

Peak native age reached 97.207 ms. The oldest admitted pose and mission
samples were 96.925 and 77.147 ms. During the peak, the Gazebo step
from 60.816 to 60.820 simulation seconds took 78.445 wall ms. Native
callbacks were 78.707 ms apart and Python reads 78.698 ms apart.
The earlier control's long Python delay did not recur. This flight
does not establish that instrumentation improves reliability.

For a timed simulation add `--timesync-phase-timing` to the buffered
`gazebo.capture_floor_junction` command and supply the instrumented
diagnostic-silence motion, brake and heading evidence. The preflight
checks the timing mode and transport source hash. The local launch
script is `output/gazebo/timesync-phase-audit/coverage.py`. Inspect
the recorded flight from the repository root with

```bash
trial=output/gazebo/timesync-phase-audit/coverage-4105
python3 -m gazebo.inspect_timesync_pause "$trial/flight"
python3 -m gazebo.trace_clock_delivery --mission-peak "$trial/flight"
python3 -m gazebo.inspect_clock_gap --mission-peak "$trial/flight"
python3 -m gazebo.inspect_verification_retention "$trial"
```

## Instrumented follow-ups

Seeds 4103 and 4107 were chosen because they missed the coverage floor
in the frozen series. Both used the 4105 buffered protocol, timing probe
and scheduler sampler. One of these three instrumented flights qualified.
They are a targeted comparison. The frozen series remains at 4/10.

| Seed | Sections | Confirmed | Blocked / unknown | Peak native age (ms) | Expired waits / exchanges | Longest streak |
|---|---:|---:|---:|---:|---:|---:|
| 4103 | 10 | 1,720 (96.20%) | 49 / 19 | 87.289 | 412 / 42,242 | 2 |
| 4105 | 24 | 1,777 (99.38%) | 11 / 0 | 97.207 | 33 / 70,866 | 2 |
| 4107 | 7 | 1,575 (88.09%) | 41 / 172 | 102.940 | 247 / 27,145 | 3 |

Both new flights landed and disarmed with GPS unfused, zero unsafe
proposals and zero false-free cells. Minimum extra clearance was
0.236 m on 4103 and 0.226 m on 4107. The control code and limits
were unchanged. Each new flight had one offline reply pairing with
a candidate one tick away, excluded from the strict match count.

### Seed 4103 clearance stop

At checkpoint 10 the route to (0.75, 0.75, 1.25) m passed the current
map checks. At checkpoint 11 voxel (0, 0, 3) inside the starting
envelope had changed from free to blocked. Recorded return count
rose from six to seven. The subsequent 29 clear observations lacked
the viewpoint separation needed for reconfirmation. The planner
stopped with insufficient start clearance. Clock, pose, lifecycle
and descent checks passed. Of 1,760 cells confirmed at least once,
40 were no longer free on the last map. A useful replay is to check
whether earlier points on the same route avoid historically disputed
cells in the endpoint envelope while retaining a view of the goal.

### Seed 4107 clock stop

The controller rejected odometry at 100.965 ms native age during a
hold. LAND completed 3.898 ms later. LiDAR continuity failed. All
4,365 pose sends matched the flight log. The next accepted confirmation
was sent 4.727 ms before rejection and recorded 1.975 ms afterward.

The three consecutive expirations before the check are shown below.
Times are wall milliseconds relative to each owner request. Negative
offsets indicate an observation already received by the native reader.

| Request simulation seconds | Native callback | Python read | Owner decision |
|---:|---:|---:|---:|
| 295.792 | −5.337 | 15.780 | 23.162 |
| 295.800 | −7.533 | 7.617 | 25.204 |
| 295.812 | −9.070 | 20.113 | 16.484 |

The audit matches the exact simulation stamp and classifies each
expired request against the existing 10 ms observation budget. In
111 of 247 expirations the native callback was in time and the Python
read was late. In the other 136 both timestamps were in time. Python
records the read before acquiring the guard and notifying the owner,
so an on-time read alone cannot establish when the owner could act.
The next timing probe should measure those two steps and the owner's
return to service. Preserve the existing rejection and landing behavior.

The local runner is `output/gazebo/timesync-phase-audit/pair.py`.
From the repository root in WSL, reproduce the analysis with

```bash
root=output/gazebo/timesync-phase-audit
python3 -m gazebo.inspect_clock_expiries "$root"/coverage-{4103,4105,4107}/flight
python3 -m gazebo.trace_clock_delivery "$root/coverage-4107/flight"
python3 -m gazebo.inspect_clock_gap "$root/coverage-4107/flight"
```

## Clock notification trials

The opt-in motion probe records the first reader notification for a
pending request after the clock guard updates. It also records when
the owner first and last enters service for that request. Only the
owner can send a reply. The existing 10 ms deadline still applies.
The optional `--short-switch` flag requests a 1 ms CPython thread
switching interval for the capture process and restores the original
value on exit. The Linux scheduler can still delay a thread.

| Interval and case | Exchanges | Expired | Callback to read p99 (ms) | Notifications | Notice to last service p99 (ms) | Peak native age (ms) | Qualified |
|---|---:|---:|---:|---:|---:|---:|---|
| 5 ms clean | 4,158 | 0 | 6.176 | 163 | 5.810 | 59.660 | Yes |
| 5 ms diagnostic silence | 2,410 | 0 | 6.276 | 117 | 8.373 | 118.839 | No |
| 1 ms clean | 4,213 | 1 | 2.639 | 138 | 3.432 | 54.494 | Yes |
| 1 ms diagnostic silence | 3,024 | 0 | 2.620 | 89 | 7.768 | 45.388 | Yes |

The 5 ms diagnostic attempt returned to warmup before fault injection.
It landed and disarmed but did not exercise the requested fault.
The 1 ms pair passed motion, clock, braking and heading checks. Its
one expired clean request waited 10.586 ms. The matching native
callback arrived 29.164 ms after the request. A faster Python wake
alone could not have supplied that observation within the deadline.

Callback latency covers all unsuppressed clock reads during the
exchange window. Notification latency covers requests still pending
when the reader signaled. A service call already underway is counted
separately. Read-to-notification p99 stayed below 0.06 ms in all four
runs. The longest delays were elsewhere. These sequential short trials
do not establish repeatability. Leave the default unchanged.

## Short switch coverage on 4107

The buffered 4107 trial with `--short-switch` passed the clock, pose,
lifecycle, coverage floor and descent checks. **It did not qualify.**
After 22 of 24 sections, no frontier fit the remaining route budget.
The flight landed and disarmed with GPS unfused, continuous LiDAR,
zero false-free cells and zero unsafe proposals. All 11,145 pose sends
matched the flight log. Minimum extra clearance was 0.230 m.

| Measure | Earlier 4107 | Short switch 4107 |
|---|---:|---:|
| Confirmed cells | 1,575 | 1,777 |
| Sections completed | 7 | 22 |
| Expired waits / exchanges | 247 / 27,145 | 12 / 72,236 |
| Expired waits per 1,000 | 9.10 | 0.17 |
| Longest consecutive expirations | 3 | 1 |
| Peak native age (ms) | 102.940 | 77.968 |
| Median mapping and planning pause (s) | 17.53 | 8.27 |

All 72,217 eligible replies matched native records. The 99th percentile
callback-to-read delay was 2.635 ms. Across 2,241 notifications the
99th percentile read-to-notification delay was 0.028 ms and the time
from notification to last service entry was 3.913 ms. The earlier run
ended sooner, had different mapping times and lacked notification
instrumentation. These measurements cannot isolate the effect of
the switching interval. The frozen series stays at 4/10.

At checkpoint 22, the best views for two frontier cells each promised one new cell.
The planner took a 1.002 m route for (13, 0, 1). A 7.002 m route to
(5.75, 6.25, 0.75) m for (11, 5, 0) also fit the 7.502 m budget and
passed offline envelope and descent checks with 0.250 m extra reference
clearance. At checkpoint 23 the nearest remaining view was 6.001 m
away with only 5.001 m available. The longer route was never flown,
so its coverage and completion are unknown. A useful replay would
estimate how many targets each choice leaves reachable on the next map.

Coverage preflight requires the same timed transport sources and
1,000 µs interval as the qualified motion pair. The local runner is
`output/gazebo/clock-wake-audit/short/coverage.py`. Review with

```bash
trial=output/gazebo/clock-wake-audit/short/coverage-4107
python3 -m gazebo.inspect_clock_expiries "$trial/flight"
python3 -m gazebo.inspect_clock_gap --mission-peak "$trial/flight"
python3 -m gazebo.inspect_timesync_pause "$trial/flight"
```

## Earlier turn on 4103

At checkpoint 10, the planned transit endpoint (0.75, 0.75, 1.25) m
included one currently free cell with multiple prior returns in its
clearance envelope. The offline audit excludes that cell from both
legs, including descent checks. It uses only checkpoint 10 for planning.

Stopping one grid step earlier at (1.25, 0.75, 1.25) m predicts four
endpoint targets, three shared with the original five. The ordinary
onward route still crosses the disputed cell's clearance envelope.
Turning toward (1.25, 1.25, 1.25) m before moving west avoids it.
Both original and alternative routes predict seven distinct targets
over two sections and 4.002 m. These are visibility forecasts and
include cells outside the reference room. The alternative onward
route also passed the recorded checkpoint 11 envelope and descent
checks with 0.25 m minimum extra reference clearance. That map came
from the original flight. The alternative has not been flown.

## Transit stop replay

The offline selector takes the nearest earlier unvisited route point
with no repeated returns inside its current free envelope. It excludes
the original endpoint's previously disputed cells on both legs and
requires all original forecast targets within the same or smaller
distance and section budget. Reference geometry and the next recorded
map are used only after selection.

| Maps | Checkpoints | Exploration transits | Exposed endpoints | Alternatives |
|---|---:|---:|---:|---:|
| Buffered rebuild, 15 recordings | 321 | 155 | 23 | 6 |
| Four instrumented coverage attempts | 66 | 27 | 3 | 1 |

All seven alternatives kept the same distance and section count.
Minimum extra reference clearance was 0.2497 m. Every earlier stop
and onward route remained clear on the next recorded map. The only
original endpoint that lost clearance was 4103 at checkpoint 10.
The other six changes have no demonstrated benefit. This remains
an offline experiment.

```bash
root=output/gazebo
replay=$root/clock-delivery-control/full
python3 -m gazebo.assess_transit_stops --replay-root "$replay" \
  "$root"/reference-series-01/41{01..10}/flight \
  "$root"/lidar-east-wall-{history-half-speed-2026-11-28,combined-verification-2026-11-28,raw-partition-2026-12-16,px4-schedule-2026-12-15,balanced-goals}
python3 -m gazebo.assess_transit_stops "$root"/timesync-phase-audit/coverage-{4103,4105,4107}/flight \
  "$root"/clock-wake-audit/short/coverage-4107/flight
```

The local motion launch scripts are under
`output/gazebo/clock-wake-audit/{default,short}/run.sh`. To review
both experiments from the repository root in WSL, run

```bash
python3 -m gazebo.inspect_clock_expiries output/gazebo/clock-wake-audit/{default,short}/{clean,fault}
python3 -m gazebo.inspect_transit_clearance output/gazebo/timesync-phase-audit/coverage-4103/flight 10
```

## Late exploration ties

At checkpoint 22 of short-switch 4107, seven other first stops preserved
the predicted view of (13, 0, 1) and left a route to (11, 5, 0).
The replay chose (7.25, 3.75, 1.25) m after 2.502 m of travel, including
the connector. From there, (5.75, 6.25, 0.75) m was 4.5 m away with
5 m remaining over two sections. Both legs passed the map envelope and
descent checks and had 0.250 m extra reference clearance each.

On the recorded checkpoint 23 map the second target was still unknown
and predicted visible from that second stop. The route there still fit
from the proposed first stop and exceeded the budget from the recorded
stop. That map came from the original flight. Only a new simulation
can test the observations and replanning after the alternative turn.

The offline rule considers new, non-transit exploration goals with one
target and two to four sections left. It keeps the recorded choice if
any other target remains reachable after it. Otherwise it compares
unvisited first stops with exactly the same predicted target and ranks
pairs by additional cells at the second view, then shorter onward and
first distances, then coordinates. Unused first-section distance does
not carry forward. Reference geometry and later maps only score the result.

Of 847 checkpoints across 38 recordings, four matched the decision
criteria. Three had no other target with an unvisited view in budget.
Only short-switch 4107 changed. This gives one candidate for a controlled
simulation and little evidence about general performance. The flight
planner and frozen results are unchanged.

Run from the repository root in Bash with the archived maps available.

```bash
root=output/gazebo
base=$root/clock-delivery-control/full
mapfile -t runs < <(python3 -c 'import json,sys
for name in sorted({json.loads(line)["run"] for line in sys.stdin}):
    print("output/gazebo/" + name)' < "$base/map-replay.jsonl")
python3 -m gazebo.assess_late_views --replay-root "$base" "${runs[@]}"
captured=(
  "$root"/timesync-phase-audit/coverage-{4103,4105,4107}/flight \
  "$root"/clock-wake-audit/short/coverage-4107/flight \
  "$root"/above-floor-audit/fresh-{4104,4108}/flight \
  "$root"/buffer-audit/{fresh-4105,ram-4104,ram-4106,repeat-4108}/flight \
  "$root"/clock-delivery-audit/ram-4105/flight \
  "$root"/control-audit/ram-{4103,4105,4107}/flight \
  "$root"/floor-audit/fresh-{4105,4108}/flight \
  "$root"/local-exploration-audit/ram-{4103,4105}/flight \
  "$root"/review-audit/ram-{4104,4106,4107}/flight \
  "$root"/verification-view-audit/ram-{4103,4110}/flight
)
python3 -m gazebo.assess_late_views "${captured[@]}"
```

## Late-view simulation

`--late-views` enables the same selector in the above-floor simulator
planner. It is mutually exclusive with the other planner experiments.
Without the flag the buffered comparison planner is unchanged. Only
the first leg becomes a proposed route. A changed snapshot records
`survey_original_goal_m`, `survey_next_view_m`, `survey_next_distance_m`
and `survey_next_targets`. These predictions provide no occupancy evidence.
The next decision uses the new scans, pose and remaining budget.

Rebuild the replay set in a new directory before capture. The replay
checker is source-pinned, so earlier modes also need fresh replays.

```bash
python3 -m gazebo.check_floor_junction --above-floor --buffered --late-views \
  NEW_REPLAY_DIRECTORY \
  output/gazebo/fast-mapping-audit-2026-12-09/_fast_mapping_geometry.cpython-312-x86_64-linux-gnu.so
```

Use the same three planner flags with `gazebo.capture_floor_junction`,
`--junction-replays NEW_REPLAY_DIRECTORY` and the matched `--short-switch`
motion configuration. The local launcher is
`output/gazebo/late-views-audit/coverage.py`. It uses a single-use
output directory. Preserve that directory when preparing another trial.

The source-pinned replay in `output/gazebo/late-views-audit/full`
passed 586 checkpoints across 26 flights. All 565 proposed routes
passed the checks with at least 0.245 m extra reference clearance.
No false-free cells appeared. Only the short-switch 4107 checkpoint 22
used the tie break, reproducing the 2.502 m first leg from raw scans.

The fresh seed 4107 flight under `output/gazebo/late-views-audit/coverage-4107`
failed qualification after 19 of 24 sections. It landed and disarmed
with 1,772 of 1,788 cells confirmed (99.11%), no false-free cells,
no unsafe proposals and 0.236 m minimum extra path clearance. Its
route already differed by checkpoint 9. It stopped during section 20,
before the first eligible decision at checkpoint 21. The rule had no
effect on this flight. The frozen series remains at 4/10.

The supervisor returned to warmup at a native receipt age of 101.711 ms.
The 164.229 ms receipt gap included a 161.020 ms PX4 sensor voter gap
and a 161.117 ms packet gap. The independent Gazebo reader received 19
callbacks during the voter gap. Its longest overlapping native callback
interval was 8.834 ms. All 63,190 eligible TIMESYNC replies matched
native records. The recorded scheduler counters cover MAVLink and
logger tasks but omit the PX4 sensor work queue. Sampling that queue
alongside the existing counters would help distinguish a scheduling
delay from a stall elsewhere in sensor delivery.

```bash
flight=output/gazebo/late-views-audit/coverage-4107/flight
python3 -m gazebo.inspect_clock_gap "$flight"
python3 -m gazebo.trace_clock_delivery "$flight"
python3 -m gazebo.inspect_timesync_pause "$flight"
```

## PX4 queue timing on 4107

The separate repeat in `output/gazebo/queue-timing-audit/coverage-4107`
passed all five qualification checks. It completed 24/24 sections,
confirmed 1,774/1,788 cells (99.22%), recorded no false-free cells or
unsafe proposals, and landed and disarmed without GPS fusion. Minimum
extra path clearance was 0.236 m. Checkpoints 21–24 retained a goal,
so the late-view rule never changed a decision. This comparison leaves
the frozen series at 4/10.

The declared protocol and capture source hashes matched the failed
late-view trial. The external sampler changed. Its separate copy in
the trial directory matches the digest in `running.json`. The local
single-use launcher is `output/gazebo/queue-timing-audit/coverage.py`.
For another comparison use a fresh output directory and launch
`gazebo.sample_queue_schedule` in place of the baseline sampler with
the capture PID and flight directory. Keep the project root on PYTHONPATH.

The longest voter gap lasted 88.687 ms and the longest estimator packet
gap lasted 88.659 ms at nearly the same time. The counter reads around
the voter gap began about 2.7 ms before it and ended about 4.6 ms after it.
The seven state observations per thread fell inside the gap.

| Linux thread | TID | Runnable wait (ms) | CPU time (ms) | State samples |
|---|---:|---:|---:|---|
| wq:manager | 403 | 0.000 | 0.000 | 7 sleeping |
| wq:manager | 752 | 80.803 | 0.305 | 7 runnable |
| wq:rate_ctrl | 716 | 80.844 | 0.176 | 7 runnable |
| wq:INS0 | 753 | 0.327 | 0.355 | 7 sleeping |

PX4 revision `d6f12ad1` schedules Sensors on `wq:nav_and_controllers`
and the single-instance estimator on `wq:INS0`. The former name exceeds
Linux's 15-byte thread-name limit. A worker can retain its creator's
name, so the active manager thread is a candidate for the voter queue.
The thread name alone cannot establish that identity. Wait counters can
advance when a thread resumes. The samples support a scheduling delay
during this interval, without establishing the cause of the earlier
161 ms pause. That recording lacks queue samples.

Clock confirmations continued during the voter pause. The peak native
age of 67.925 ms occurred elsewhere, alongside a 40.819 ms voter gap.
Inspect both intervals before drawing conclusions about clock stops.

```bash
flight=output/gazebo/queue-timing-audit/coverage-4107/flight
python3 -m gazebo.trace_clock_delivery --mission-queues "$flight"
python3 -m gazebo.trace_clock_delivery --mission-peak "$flight"
python3 -m gazebo.inspect_clock_gap --mission-peak "$flight"
```

## Voter pauses across 4107 flights

`gazebo.inspect_voter_pauses` examines consecutive PX4 sensor voter
emissions from clock gate opening through the first completed LAND
command. It counts intervals overlapping that window and reports their
full duration and mission overlap separately. The 40 ms filter selects
events for analysis only. All qualification limits are unchanged.

| Recording | Voter intervals | At least 40 ms | Longest (ms) | Queue samples |
|---|---:|---:|---:|---|
| Short switch | 180,656 | 5 | 54.939 | Unavailable |
| Late views | 158,087 | 9 | 161.020 | Unavailable |
| Queue timing | 182,381 | 12 | 88.687 | All four threads around every gap |

The failed late-view flight's 161.020 ms interval overlapped the mission
by 108.219 ms. Requiring the next voter emission before LAND would
exclude the stop itself. The independent reader received 19 callbacks
inside this gap, with at most 8.834 ms of silence. The earlier capture
cannot establish whether the voter was waiting for CPU time.

On the qualifying queue-timing repeat, the 45.04 and 88.69 ms gaps
had maximum observed per-thread waits of 36.63 and 80.84 ms respectively.
In the ten other gaps the largest wait was 1.56 ms. Across those ten,
the longest overlapping callback intervals ranged from 8.3 to 37.6 ms.
The report matches each selected callback interval to a Gazebo step
using simulation timestamps. For instance, the 37.6 ms callback interval
matched a 22.1 ms source step. The measurements span different clocks
and capture points and cannot establish where all the delay arose.

At a 30 ms filter all 45 intervals had complete queue brackets. The same
two events had the largest waits. Each counter delta includes the edges
between the pause and its surrounding reads. Missing counters produce
a null maximum. Keep the current CPU placement for now. The next useful
comparison would record the last CPU of each worker and per-CPU activity
on PX4 CPUs 5 and 6 to test whether the long waits coincide with load
on one or both CPUs.

```bash
for trial in clock-wake-audit/short late-views-audit queue-timing-audit; do
  python3 -m gazebo.inspect_voter_pauses "output/gazebo/$trial/coverage-4107/flight"
done
python3 -m gazebo.inspect_voter_pauses --minimum-ms 30 \
  output/gazebo/queue-timing-audit/coverage-4107/flight
```

## CPU timing on 4107

The separate run in `output/gazebo/cpu-timing-audit/coverage-4107`
failed qualification after 21/24 sections with 1,758/1,788 confirmed
cells (98.32%). It landed and disarmed with no false-free cells or
unsafe proposals. Minimum extra path clearance was 0.231 m. All 10,364
pose sends matched the ULog. The late-view rule remained unused.
The declared protocol and capture source hashes matched the qualifying
queue-timing repeat. The external sampler changed. The frozen series
remains at 4/10.

The admission gate rejected an odometry send at a native clock age of
104.631 ms. The peer age was 5.267 ms. During the 106.068 ms native
send gap the longest voter interval was 8.636 ms. The longest gap
between Python clock reads was 76.200 ms while the corresponding native
callbacks arrived 7.964 ms apart. The interpreter wake probe recorded
an overlapping 80.397 ms gap without an overlapping recorded collection.

The sampler read Linux CPU counters at 100 ticks per second. Reads
bracketing the native send gap extended 6.65 ms before and 4.27 ms
after it. The 12 samples were at most 13.51 ms apart.

| Assigned task | CPU | Busy ticks | Idle ticks | Longest unchanged interval (ms) |
|---|---:|---:|---:|---:|
| PX4 | 5 | 0 | 11 | 0 |
| PX4 | 6 | 0 | 11 | 0 |
| Supervisor | 3 | 1 | 10 | 10.28 |
| Supervisor | 7 | 0 | 2 | 85.90 |

CPU 7 accounted for just 20 ms across the roughly 117 ms bracket.
Zero busy ticks cannot establish that the processor was idle throughout.
The whole-mission analysis counts only samples inside the mission and
breaks runs of unchanged counters when reads are over 20 ms apart.
It found four intervals of at least 40 ms, all on CPU 7. Two overlapped
the two longest Python reader pauses (94.63 and 76.20 ms) by 73.00 and
72.16 ms respectively. The second interval ends earlier in this analysis
because the next sample followed LAND.

Across 167,484 voter intervals, 11 lasted at least 40 ms. Nine had less
than 1 ms of measured wait on every sampled queue. During a separate
59.35 ms pause, INS0 showed 59.06 ms of wait and last ran on CPU 5
at both interior samples. A 68.38 ms sample gap limits attribution.
Keep CPU placement unchanged. The next comparison should record the
last CPU and state of the Python reader and owner alongside the queue
threads. This run measured last CPU only for PX4 work queues and cannot
identify which CPU was running the reader.

The single-use launcher is `output/gazebo/cpu-timing-audit/coverage.py`.
Preserve the copied sampler and digest with this run. Reproduce the
analysis from the repository root with these commands.

```bash
flight=output/gazebo/cpu-timing-audit/coverage-4107/flight
python3 -m gazebo.inspect_clock_gap "$flight"
python3 -m gazebo.trace_clock_delivery "$flight"
python3 -m gazebo.inspect_cpu_timing "$flight"
python3 -m gazebo.inspect_voter_pauses "$flight"
```

## Supervisor thread timing on 4107

Two separate trials used the same declared protocol, capture source
hashes and CPU allocation as the CPU timing comparison. The external
sampler added state and last CPU for the Python owner and clock reader,
then for each native reader process thread. Both trials failed
qualification. The frozen series stays at 4/10.

**First trial.** The simulator stopped during steady hover before the
first map. The controller reported lost tracking or progress. Clock
admission rejected a setpoint at a native age of 103.678 ms and the
supervisor returned to warmup. Cleanup confirmed disarm. All 600 pose
sends matched the ULog. No coverage score is available.

The Gazebo step took 8.00 ms. Independent native clock callbacks were
105.29 ms apart, with 114.66 ms between Python reads. CPU 3 counters
were unchanged for 96.58 ms. In the 13 reads bracketing the native
send gap, owner runnable wait increased by 101.31 ms. Nine interior
samples showed the owner runnable with CPU 3 as its last processor.
The Python reader accumulated 9.47 ms of wait. Native thread 419
accumulated 97.39 ms, but its placement was unrecorded. The counters
do not establish that both threads waited on the same CPU.

**Second trial.** All seven native threads had separate scheduling
records. The flight passed the clock, pose, lifecycle, coverage floor
and descent checks. It landed and disarmed after 22/24 sections with
1,775/1,788 cells confirmed (99.27%), no false-free cells or unsafe
proposals, and 0.235 m minimum extra path clearance. All 10,124 pose
sends matched the ULog. Peak native age was 93.022 ms.

Across 124,117 observations per Python thread, the owner last ran
on CPU 3 in 61,842 samples and CPU 7 in 62,275. The reader counts were
62,595 and 61,522. Of three intervals with unchanged supervisor CPU
counters for at least 40 ms, only one overlapped a reader pause of
that length. The longest unchanged interval lasted 104.13 ms on
CPU 3 without such a pause. The earlier joint delay did not recur.
These data do not justify pinning the supervisor to either CPU.

At checkpoint 22 the planner chose a 0.502 m route for (13, 0, 1).
The late-view rule found no substitution. On that map, the ten
unvisited one-section stops predicting that target left at least
6 m to the view at (5.75, 6.25, 0.75) m, with 5 m left after a stop.
Going directly to that view for (11, 5, 0) fit the 7.502 m budget
exactly and had 0.250 m extra reference clearance. At checkpoint 23
the nearest view was 8.001 m away with 5.001 m remaining. Compare
target order in replay before changing the planner. The effect of
the longer route on new observations is unknown.

Each audit directory preserves a single-use launcher, the sampled
flight and a copy of the external sampler with its hash in
`coverage-4107/running.json`. The timing reports use the last CPU
reported by Linux at each sample. Sleeping threads can retain the
same CPU value across many reads. Missing placement stays unknown.

```bash
first=output/gazebo/supervisor-cpu-audit/coverage-4107/flight
second=output/gazebo/native-cpu-audit/coverage-4107/flight
python3 -m gazebo.inspect_cpu_timing "$first"
python3 -m gazebo.trace_clock_delivery "$first"
python3 -m gazebo.inspect_cpu_timing "$second"
python3 -m gazebo.trace_clock_delivery --mission-peak "$second"
python3 -m gazebo.assess_late_views "$second"
python3 -m gazebo.inspect_frontier_access "$second" --output NEW_FRONTIER_REPORT.jsonl
```

## Seeing the near target in motion

At checkpoint 22 of the native CPU trial, going straight to
(5.75, 6.25, 0.75) m for cell (11, 5, 0) leaves a predicted sight
line to (13, 0, 1) during the first section. The path passes
(7.25, 1.75, 0.75) m without stopping and reaches its first handoff
at (7.25, 2.75, 0.75) m after 2.502 m. The remaining 5 m use the
entire two-section allowance. The envelope and descent checks passed
on the saved map and both parts had 0.250 m extra reference clearance.
The distant view remained reachable from the proposed handoff on the
next recorded map. The actual short route confirmed the near cell
but left the distant view out of reach.

The offline comparison runs only when the existing late-view rule
cannot fit separate stops. It reconstructs the first section with
the route cap, combines straight segments and samples the commanded
motion profile at the 200 ms mapping interval. It uses the current
heading and calibrated level LiDAR model. The four starting phases
(0, 50, 100 and 150 ms) each yielded 20 consecutive predicted views
of the near cell. Repeating with a 3 cm offset in either direction
along each axis gave a minimum of 17 across all 28 cases. This tests
position sensitivity only. Actual attitude, scan pairing and returns
can differ. No prediction enters the map or the live planner.

Across 937 checkpoints from 42 recordings, six decisions met the
late-view criteria. Four had no second view. The short-switch case
could use separate stops. Only the native CPU case produced a new
distant-first candidate.

For an independent check, the 27 captured flights supplied 74 completed
sections with at most four sections left and a following map. The audit
excluded targets predicted visible at any stationary waypoint. It found
19 cell observations predicted during motion in all 28 cases. The next
maps classified 15 as free and four as blocked, all consistent with
the reference layout. Eight observations had at least 17 consecutive
predictions in every case, including six free and two blocked. These
are observations on the same layout. They cannot establish which
scans resolved a cell or whether the alternative flight would qualify.

Reuse the Bash arrays and paths from [Late exploration ties](#late-exploration-ties)
to reproduce both checks. The hover-only attempt had no maps.

```bash
trials=("${captured[@]}" "$root"/{late-views,queue-timing,cpu-timing,native-cpu}-audit/coverage-4107/flight)
python3 -m gazebo.assess_late_views --target-order --replay-root "$base" "${runs[@]}"
python3 -m gazebo.assess_late_views --target-order "${trials[@]}"
python3 -m gazebo.check_moving_views "${trials[@]}"
```

## Distant-first simulation

The simulator flag `--distant-first` includes the late-view rule. Use
it with `--above-floor` in place of `--late-views`. The default planner
is unchanged. The experiment first tries to fit two separate stops.
Only when the near stop strands all remaining targets does it consider
a longer trip with a predicted passing view in all 28 sensitivity cases.
It ranks candidates by the smallest consecutive view count across the
cases, then by additional target count and shorter onward distance.

Only the current section is proposed. The distant endpoint and its
target cells are retained for revalidation against fresh observations.
The forecast is stored in `survey_passage_forecast`, with the near cells
in `survey_passing_targets` and the previous proposal in
`survey_original_goal_m`. A capture with the flag enabled can finish
without exercising the rule. Check the snapshots for the forecast field.

The replay and capture checkers pin the planner and forecast sources.
Use a new replay directory for each mode after changing the checker.

```bash
python3 -m gazebo.check_floor_junction --above-floor --buffered --distant-first \
  NEW_REPLAY_DIRECTORY \
  output/gazebo/fast-mapping-audit-2026-12-09/_fast_mapping_geometry.cpython-312-x86_64-linux-gnu.so
```

Use those three flags with `gazebo.capture_floor_junction`,
`--junction-replays NEW_REPLAY_DIRECTORY` and the matched
`--short-switch` motion evidence. The local single-use launcher is
`output/gazebo/distant-first-audit/coverage.py`. Preserve its output
when preparing a fresh comparison.

### Replay and fresh flight

The source-pinned rebuild in `output/gazebo/distant-first-audit/full`
passed all 676 checkpoints from 30 recordings. All 653 proposed routes
passed their checks. Minimum extra reference clearance was 0.245 m,
with no false-free cells. The comparison used the prior late-view
replay for its 26 recordings and the captured maps for the four
additional flights. Free, blocked and ever-free cells, scan history
and reconfirmation data matched at every checkpoint.

Only the native CPU trial's checkpoint 22 changed path. It proposed
the first section to (7.25, 2.75, 0.75) m with a distant goal of
(5.75, 6.25, 0.75) m. Its forecast reproduced the minimum of 17
consecutive views across 28 cases. The short-switch recording retained
the earlier two-stop decision. Later snapshots replay the original
flight's observations.

The separate fresh seed 4107 trial under
`output/gazebo/distant-first-audit/coverage-4107` completed 24/24 sections
and landed and disarmed without GPS fusion. It failed only the confirmed
cell floor with 1,770/1,788 (98.99%), one below the required 1,771.
There were 13 blocked and five unknown reference cells, zero false-free
cells and zero unsafe proposals. Minimum extra path clearance was
0.236 m and all 12,372 pose sends matched the flight log.

No snapshot recorded a passing forecast. Checkpoint 21 retained a
transit goal and 22–23 pursued conflicts. With one section left,
checkpoint 24 had a single unvisited view within budget for the
above-floor frontiers. It targeted (9, 0, 0), added eight confirmed
cells and lost none. A useful next replay is to check earlier views
of the unresolved cells near (8–10, 2, 0) and whether those views
could preserve the final approach. The distant-first maneuver still
needs a fresh flight that exercises it. The frozen series stays at 4/10.

## Shortening a retained exploration route

The distant-first flight finished one cell short. On the final map
five reference cells were still unknown. At checkpoint 24 the three
clear shortest grid paths to the selected endpoint offered no
consistent passing view of those cells across the 28 sensitivity
cases. A more promising opportunity appeared at checkpoint 10.

The offline rule examines retained exploration goals requiring two
sections. A candidate must reach an unvisited stop in one section,
predict every retained target at rest and add at least one frontier
above or at floor level. Any predicted view at the original transit
stop or destination that would be lost must remain visible in motion
in every sensitivity case. Ranking favors more added cells, fewer
views dependent on motion and shorter distance. The rule uses only
the current snapshot and request. Reference geometry, the next map
and the final unknown cells enter the subsequent evaluation only.

The audit covered 887 checkpoints from 41 flights with maps, including
the ten original trials. Of 75 eligible decisions, two offered a
shortcut. Neither was on a qualifying flight. Both routes passed
the clearance checks on their respective saved maps.

| Flight and checkpoint | Recorded distance | Alternative | Extra clearance | Added reference targets |
|---|---:|---:|---:|---:|
| Distant-first 4107, 10 | 3.001 m | 2.001 m | 0.250 m | 2 |
| Floor correction 4108, 18 | 3.501 m | 1.501 m | 0.250 m | 2 |

For 4107 the alternative at (1.75, 1.75, 1.75) m kept target
(0, 1, 1) and predicted at least 14 consecutive views of transit
cell (1, 3, 1). Of the three extra predictions, (0, 0, 1) and
(9, 0, 0) were in the reference free set. The recorded flight
eventually confirmed both, so neither represents a guaranteed gain.

On the recorded checkpoint 11 map, the proposed origin had ten
one-section views covering three final unknowns. One view covered
both (11, 0, 0) and (11, 1, 0). Other views reached (8, 2, 0).
The recorded origin had none. The comparison keeps the next map and
visited list fixed. A different flight could change both. This offline
comparison preceded the simulator integration below.

To reproduce from the repository root in Bash, run the following
against the saved flights with maps.

```bash
root=output/gazebo
python3 -m gazebo.assess_retained_views "$root"/reference-series-01/41{01..10}/flight
for score in "$root"/*-audit/*/score/qualification.json "$root"/clock-wake-audit/short/*/score/qualification.json; do
  flight="${score%/score/qualification.json}/flight"
  if test -f "$flight/handoff_map-01.json"; then
    python3 -m gazebo.assess_retained_views "$flight"
  fi
done
```

## Reproduction

Local evidence is under `output/gazebo/local-exploration-audit/`.
Use an unused replay directory. From the repository root in WSL run

```bash
python3 -m gazebo.check_floor_junction --above-floor --buffered --nearby \
  NEW_REPLAY_DIRECTORY \
  output/gazebo/fast-mapping-audit-2026-12-09/_fast_mapping_geometry.cpython-312-x86_64-linux-gnu.so
python3 -m gazebo.audit_nearby_exploration NEW_REPLAY_DIRECTORY
python3 -m gazebo.inspect_clock_gap output/gazebo/local-exploration-audit/ram-4105/flight
python3 -m gazebo.inspect_clock_gap --mission-peak output/gazebo/local-exploration-audit/ram-4105/flight
python3 -m gazebo.trace_clock_delivery output/gazebo/local-exploration-audit/ram-4105/flight
for trial in dual-trace ram-px4 shared-local-sim; do
  python3 -m gazebo.trace_clock_delivery --mission-peak \
    "output/gazebo/lidar-east-wall-${trial}-flight-2026-12-19"
done
python3 -m gazebo.inspect_nearby_threshold --replay-root NEW_REPLAY_DIRECTORY \
  output/gazebo/reference-series-01/41{01..10}/flight \
  output/gazebo/control-audit/ram-{4103,4105,4107}/flight \
  output/gazebo/buffer-audit/ram-{4104,4106}/flight \
  output/gazebo/review-audit/ram-{4104,4106,4107}/flight \
  output/gazebo/verification-view-audit/ram-{4103,4110}/flight
python3 -m gazebo.inspect_nearby_threshold output/gazebo/local-exploration-audit/ram-{4103,4105}/flight
repeat=output/gazebo/clock-delivery-audit/ram-4105
python3 -m gazebo.audit_nearby_exploration "$repeat/flight" --leg-report "$repeat/score/leg_report.json"
python3 -m gazebo.inspect_clock_gap --mission-peak "$repeat/flight"
python3 -m gazebo.trace_clock_delivery --mission-peak "$repeat/flight"
control=output/gazebo/clock-delivery-control/retry-4105
python3 -m gazebo.compare_nearby_flights "$repeat" "$control"
python3 -m gazebo.inspect_clock_gap "$control/flight"
python3 -m gazebo.trace_clock_delivery "$control/flight"
python3 -m gazebo.inspect_timesync_pause "$control/flight" "$repeat/flight" \
  output/gazebo/local-exploration-audit/ram-4105/flight \
  output/gazebo/floor-audit/fresh-4105/flight
```

The audit prints one JSON record per substitution. It also accepts a
captured flight directory. For a new simulation use the same flags and
`--junction-replays NEW_REPLAY_DIRECTORY` with the qualified motion,
heading, simulator and map inputs to `gazebo.capture_floor_junction`.
The experimental flags are mutually exclusive. Regenerate matching
replays for earlier options because the replay checker changed.

## Retained shortcut in simulation

`--retained-shortcut` includes the distant-first and late-view rules.
It replaces a retained two-section exploration goal only when a
one-section stop meets the visibility and clearance checks above.
The new stop ends transit. Its predicted targets are recorded for
planning, and only measured returns can change the map.

The Series 02 preflight covered 724 checkpoints from 32 recordings.
All 699 proposed routes passed the map, budget and independent geometry
checks. Minimum extra clearance was 0.245 m. No false-free cells appeared.
Free, blocked and ever-free sets, scan history and reconfirmation data
matched the previous distant-first replay at 676 checkpoints and the
original recordings at the 48 newly included checkpoints.

The shortcut triggered once, at checkpoint 10 of distant-first 4107.
Later replanning used the changed goal with the original recorded poses,
so those later routes cannot predict a flight outcome. At checkpoint 18
of floor correction 4108, the above-floor planner retained six targets
instead of the original three. The offline alternative no longer met
the target requirement. See [Series 02](reference-series-02.md) for
the independent flight test.
