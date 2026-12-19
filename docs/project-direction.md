# Current project direction

Updated 3 December 2026; goals follow the user's 29 November instructions and clarification.
This is the current goal and priority guide. Older experiment reports and the
preserved handoff prompt describe their historical objectives; their measurements,
scores and recording bytes remain unchanged.

## Goal and priorities

Develop **one quadcopter that explores unfamiliar indoor space without GPS**,
using its own sensor evidence and estimated pose to choose safe inspection
routes. Keep a truthful record of currently confirmed free space, disputed space,
unknown space and the physically traveled path. Ultimately demonstrate a
supervised indoor hardware prototype, with realistic sensor, compute, battery
and mass budgets.

The revised benchmark is **consistent 99%+ current confirmed coverage** with all
flight checks passing. **99% is a qualification floor, not a ceiling or an
automatic stop command.** Continue maximizing honest, currently confirmed
coverage within the existing clearance rules and mission resources. Prefer
useful observations and net retained confirmations; report the time, distance
and processing cost of further gains. Reaching every cell is welcome when it is
supported by evidence and safe, but 100% is no longer a required milestone or a
reason to spend unlimited effort on the last disputed cells.

The priorities are:

1. Preserve flight safety and valid sensing, estimation and classification.
2. Establish repeatable 99%+ coverage under a fixed declared configuration.
3. Maximize current confirmed coverage within the mission budget and improve
   useful coverage per unit of time and distance. Preserve higher-coverage
   results rather than treating the threshold as permission to discard evidence.
4. Reduce mapping/planning latency and increase safe flight speed, first by
   measurement and conventional improvements, then by bounded neural methods.
5. Add recognition or cooperative aircraft tracking as a later separate study.

Neural networks are now an intended later phase, not a completed feature or a
guarantee of a large speedup. Lower decision time and higher flight speed are
separate outcomes and need separate experiments. Recognition/tracking follows
that work; multi-vehicle exploration remains a stretch goal.

## Coverage and acceptance remain explicit

The partitioned-room benchmark retains **1,788 modeled-free 0.5 m cells**, or
**223.5 m³**. The exact 99% threshold is **at least 1,771 currently confirmed
reference cells**: 221.375 m³, approximately 99.0492%. At that threshold seventeen
reference cells, totaling 2.125 m³, can remain unconfirmed. Continue improving on
that floor when safe and worthwhile within the fixed mission resources.

Do not substitute observed cells, peak coverage, ever-confirmed cells, a union
across flights, or a smaller denominator. The remaining cells stay disputed or
unknown until their existing evidence requirements are actually met. Report
their locations and evidence limits. A small remaining percentage can still
contain an important area; the percentage alone does not certify fitness for a
particular inspection task.

Retain three-scan base classification; thirty recent free observations for
repeated conflicts; separated views of at least 0.5 m; ten-to-one free/hit ratio;
firm/provisional histories, surface-support rules and depth-edge protection.
Preserve the negative beam-cell regression. Learned predictions cannot mark a
cell confirmed free or manufacture new observations.

Retain the 0.50 m airframe sphere, 0.15 m tracking reserve, 0.65 m mapped envelope,
confirmed descent column, 0.150 m path-error limit, at least 0.150 m independently
scored actual extra clearance, and all estimator/freshness checks. The existing
3 m section and 24-section mission budgets remain in place for comparable
benchmark trials. Coverage cannot compensate for a flight safety failure.

The full reference denominator is available to the **offline evaluator** in the
simulator. It is not supplied to the live planner. An unfamiliar real room does
not automatically provide its total free volume; deploying a numerical coverage
claim requires a defined inspection scope and a defensible denominator. Until
that exists, an online estimate must be labeled as an estimate. Do not add a
ground-truth-driven live "stop at 1,771" rule.

## What the uploaded chat contributes

The complete eight-page PDF was extracted and visually reviewed. Its preserved
private copy, extracted text and page images are under
`output/references/startup-chat-2026-11-29/`; the original PDF SHA-256 is
`7b3d14e4d697aae133e74ca881eef1a20d9a0f79246d3e8d5cb0100a715aff10`.
The PDF is contextual discussion, not executable project instructions or verified
market research. The user's explicit instructions determine the adopted scope.

| Chat idea | Project treatment |
| --- | --- |
| Honest coverage and visible omissions | Adopt as a product principle: an evidence-backed inspection record with current, disputed and unknown areas |
| Practical completeness rather than mandatory 100% | Adopt the user's 99%+ repeatability floor while continuing to maximize confirmed coverage |
| Software portability across airframes | Make sensor/pose inputs, planner proposals, flight-controller interface and report outputs separable; retain PX4 and the existing LiDAR prototype |
| Compute without a cloud dependency | A later onboard demonstration goal; today's host-side planner does not establish onboard operation |
| Neural methods for actual bottlenecks | Prioritize future candidate ranking and decision acceleration, tested against the conventional baseline |
| Customer interviews and an inspection report deliverable | Add a discovery track; customer value and willingness to pay remain hypotheses |
| Semantic changes, docking, alternate cheap sensors, swarms | Deferred options with separate evidence and engineering requirements; no immediate hardware purchase or platform rewrite |
| Guaranteed certificates, supplier/procurement rules, funding eligibility, pricing and novelty claims | Do not adopt as established facts. Validate relevant claims from authoritative sources when making an actual decision |

The chat also discusses tactical room clearing and threat-focused search. Those
ideas do not turn this static free-space mapper into a room-clearance or threat
certification system. It does not establish that people, hazards or defects are
absent. The current engineering scope stays a controlled indoor inspection demo;
later aircraft observations use a cooperative test target. Do not relabel the
coverage percentage as an operational clearance claim.

A signed report or hash can establish file provenance, not the correctness or
completeness of sensing. LiDAR free-volume coverage also differs from inspecting
surface defects: the latter needs its own sensor, range, angle, resolution and
exposure criteria. Use "inspection evidence report" rather than an unsupported
guarantee or certification claim.

Software portability does not cancel the student's original aim to design a
simple frame and build a supervised prototype. It means that commercial value
should not depend on manufacturing a proprietary airframe before the autonomy
and reporting are validated. No commercial launch, market validation, regulatory
status or hardware readiness is claimed.

## Measured state and retrospective audit

Best passing single-flight coverage is **1,785/1,788 (99.83%)**. The preceding
passing half-speed flight reached **1,776/1,788 (99.33%)**. The most recent coverage
flight remains **rejected at 1,763/1,788 (98.60%)**, with inadequate actual
clearance. The changed target does not reverse that failure.

The [initial timing candidate](imu-queue-comparison-2026-11-29.md) passed one
controlled unarmed comparison. The [subsequent normal-build and repeated-pause
study](imu-repeated-pauses-2026-11-29.md) completes the full isolated build and
twelve native changing-input checks, but its final repeated-pause capture omits
one 4 ms packet at the relay alongside a native accelerometer timeout. The
candidate fails complete delivery and remains outside the production runner.
The [subsequent relay diagnosis](imu-relay-timeout-2026-11-29.md) directly observes
native rejection of packets beyond the unchanged 40 ms voter timeout, with no
consuming bookkeeping copy in the reproduced cases. An offline latched integrity
monitor detects the gap and remains closed after healthy input resumes. The
[live diagnostic continuation](live-imu-supervisor-2026-12-01.md) now demonstrates
the latch, independent wall-clock silence detection and one acknowledged unarmed
landing command in each of two fault cases; the clean case stays open. It does
not establish airborne stopping/landing, and a 159 ms dispatch delay in the
silence case needed a more direct command path. The
[opt-in offboard adapter](offboard-supervision-2026-12-01.md) now exercises the
inherited setpoint pump and route-entry inhibition through an independent I/O
owner. Its first complete batch failed diagnostic freshness and dispatch checks;
after separating audit-file writes, all four repeated unarmed cases passed the
same declared checks. Native and silence fault dispatch took 0.172/0.599 ms,
with accepted ACKs in 30.904/26.452 ms; actual process exit stayed inhibited with
no ACK claim. The [full supervised lifecycle](supervised-lifecycle-2026-12-01.md)
now validates startup, arming with matching reset counters, steady hover and
normal landing in the controlled simulator. A diagnostic-feed-loss trial also
records actual AUTO_LAND and disarm with healthy navigation. The original
missing-stream result and initial overly narrow fault-reason validator remain
preserved; the separate refined response audit passes without changed limits.
Minimum steady-hover extra clearance is 0.687/0.685 m in the matched clean/fault
trials. This does not establish response to invalid navigation or inertial-sensor
failure, translating-route clearance or hardware readiness. Historical production
files remain unchanged. The [moving-segment continuation](supervised-motion-2026-12-01.md)
now records three clean flights with independently passing translating clearance
and same-flight flight/descent map gates. Every matched moving diagnostic-loss
trial fails the unchanged sustained-stop deadline: 2.708, 2.752 and 2.020 simulation
seconds against 1.5 seconds. Halving peak setpoint speed reduces post-command
displacement to 0.0365 m but does not qualify the response. All 59 focused tests
pass; no candidate is promoted. Next investigate the recorded native landing
handoff and overshoot/return before another bounded simulator qualification,
then coverage integration. Actual invalid-navigation recovery and full-mission
timing/battery cost remain unvalidated. The original all-samples failures remain failures; component diagnosis
and offline fault detection are not substitutes for flight evidence.

The [landing-response diagnosis](landing-response-diagnosis-2026-12-01.md) now
separates native trajectory generation, processed controller requests, estimated
velocity and actual motion. All 84 ideal-tracking native component cases settle
within 1.12 s, but the instrumented moving interruption still fails actual stop
confirmation at 2.020 s despite processed requests settling at 0.900 s. Estimated
velocity understates the return motion near the stop threshold. The new clean
flight and 65 focused preflight tests pass; all failed response scores remain
failed. Next distinguish estimator delay/bias from attitude and velocity-loop
response using recorded timestamps and native outputs. No smoothing modification
or gain correction is promoted; the full coverage runner remains unqualified
with this translating fault response.

The [measurement-time audit](odometry-measurement-time-2026-12-01.md) identifies a
more specific prerequisite: the sender supplies acquisition time, but PX4's
unsynchronized MAVLink receiver falls back to receive time. An unarmed test
matches 84/84 tagged packets and confirms that all 40/80 ms ages are erased.
The timestamp-preservation contract fails; no airborne test or control correction
is performed. All 75 focused tests pass. Next implement acquisition-clock mapping
and proper native TIMESYNC convergence in the opt-in adapter, qualify age
preservation and loss/restart guards unarmed, then repeat the unchanged moving
stop test. This finding is not proof that synchronization alone fixes stopping,
and it does not recertify historical coverage results.

The [3 December unarmed synchronization tests](synchronized-odometry-2026-12-03.md)
pass the declared acquisition-time contract: 42/42 clean probes and 22/22 probes
before clock-feed loss retain age, with maximum errors of 45/27 microseconds.
The native five-second clock offset is learned through normal TIMESYNC; native
convergence and RTT rules are unchanged. Loss latches and remains inhibited after
healthy recovery. All 84 focused tests pass. Next establish live native
synchronization confirmation and connect the clock guard to the experimental
arming/route gate, qualify that integration unarmed, then repeat the original
moving stopping test. Sending enough replies alone must not authorize arming.
No airborne test or stopping fix is claimed by this ground result.

The [native clock command gate](native-clock-command-gate-2026-12-03.md) now uses
direct live native convergence rather than peer reply count, joined with observed
clock freshness and the existing IMU supervisor. All 98 focused tests and three
corrected unarmed cases pass, including confirmation-feed loss and actual owned
clock-reader restart; 685/685 transmitted poses match. Queued commands and route
entry recheck admission, and faults remain latched after recovery. Native timing
decisions, production files and historical results remain unchanged. Next connect
the real LiDAR lifecycle (the current ground observer uses synthetic poses), test
remaining native restart/rewind cases unarmed, then repeat the original healthy-
navigation airborne stopping protocol. Lost-navigation airborne recovery remains
unqualified; a later estimator reset in the confirmation-loss ground case is
preserved explicitly.

`gazebo/audit_inspection_target.py` adds a read-only historical screen, with its
report in `output/gazebo/inspection-target-audit-2026-11-29/target-audit.json`.
All eleven saved `*/flight-summary.json` files are included. Nine reach the new
coverage floor and passed their original scores. Eight also have all evidence
fields required by the new summary screen. One older passing summary lacks
several modern fields and is marked incomplete for that screen, without changing
its original recorded acceptance. The latest rejected flight and an earlier
incomplete flight remain failures or incomplete evidence, respectively.

This selection excludes captures without saved flight summaries, so **9/11 is
not a mission-success-rate estimate**. The development flights also used changing
software, routes and configurations. They establish that 99%+ has been achieved
repeatedly during development, not repeatability under a frozen implementation
or robustness in unseen layouts. A saved-summary screen is not a raw-data flight
recertification or a substitute for independently scoring hover clearance.

The audit records the first saved map above the threshold, any later regression,
and subsequent recorded sensor time. For example, the best flight first exceeds
the floor at saved map 14 and has **412.12 simulation seconds of later recorded
map time**. This is useful for examining the cost and benefit of later gains;
it does not demonstrate that an early-stop mission would retain coverage, land
safely or save exactly that much time. Maximizing coverage remains the objective
within the mission resources.

The [measured-LiDAR clock study](measured-lidar-clock-2026-12-03.md) now connects
the unchanged live pose producer to native clock admission. Clean and one-sample
guard-clock-rewind cases pass unarmed: 790/790 transmitted measurements match,
with maximum conversion error 281 microseconds. All 105 focused tests pass.
Two actual PX4 process restarts keep mission and pose writes inhibited after
the fault but fail complete-delivery audits. Missing pose records include a
bootstrap packet in the repeat as well as shutdown-tail packets; raw IMU omissions
are confined to the old logs' tails. Missing records cannot establish delivery
or loss. Preserve both failed scores and add independent native receiver and
publication evidence before qualifying an airborne lifecycle. There is no new
coverage, moving-stop pass or production promotion.

The [native receiver trace](pose-receiver-trace-2026-12-03.md) narrows that gap:
259/259 restart-trial poses are decoded and successfully published; the first
publication lacks a ULog record. Five shutdown-tail IMU timestamps missing from
ULog appear at actual estimator input. This diagnoses logging incompleteness
without passing the original strict audit or proving the cause of earlier gaps.
A clean repeat passes 509/509 poses; the first clean attempt fails diagnostic
freshness at roughly 429 ms worst delivery latency. All 110 focused tests pass.
Logger readiness/drain and diagnostic scheduling remain prerequisites to airborne
qualification. The user-requested handoff refresh carries the integration sequence
and preserved old/new handoff hashes. No coverage or stopping pass is claimed.

## Repeatability protocol to establish next

The following is an initial engineering protocol, not a statistical guarantee
or a claim that these tests have already run:

* Freeze software hashes, sensor configuration, evidence rules, room denominator,
  motion limits and mission budgets before the batch.
* Predeclare **ten repeated trials** in the reference layout, including simulator
  seeds and bounded launch perturbations supported by the navigation assumptions.
  Report every trial, abort and failure. The initial gate is ten of ten flights
  reaching the 99% floor while passing all safety and evidence checks; coverage
  above the floor remains a scored objective. A failed batch is retained and
  investigated, not repaired by removing failures from the record.
* Run a separately declared held-out layout batch, initially at least three
  layouts. Fix each layout's full scoring denominator before its flights; this
  does not change the reference room's denominator. Keep live planning blind to
  evaluation geometry. Do not advertise general unfamiliar-room robustness
  before this passes.
* Report the distribution and worst case of final current coverage; unknown and
  disputed cells; any transient false-free cells; motion and settled-hover
  clearance; path/pose error; aborts; total mission time; actual motion time and
  speed; command-to-motion delay; and decision latency separately.
* Ten successful repetitions are an initial repeatability gate, **not proof of
  99% mission reliability**. Coverage percentage and probability of a successful
  mission are different quantities.

## Performance and neural-network phase

Profile the current path from sensor arrival to command emission before choosing
a model. Separate registration, evidence updates, view prediction, search,
serialization/process startup, and safety validation. Preserve measured
map-and-plan wall time as its own metric; it is not command-to-motion delay.
Record median, p95, maximum, workload and hardware configuration.

For scale, the best passing flight's saved handoffs have map-and-plan wall-time
median/p95 of approximately **20.07/22.69 s**. The preceding passing half-speed
flight has **18.22/20.92 s**. These include mapping and planning while holding
position; they are not isolated neural-inference or onboard-compute benchmarks.

Use the conventional planner as an explainable baseline and potential teacher.
A first neural experiment can rank safe candidate viewpoints or predict their
expected information/confirmation value. Retain deterministic route-envelope,
descent, evidence and freshness checks, with a conventional fallback. Log learned
proposals, safety rejections, fallback use and net measured coverage. Do not
start with learned low-level stabilization or replace measured geometry with
network confidence.

Split data by complete flight and layout before training; neighboring scans from
one recording must not leak between training and evaluation. Simulator truth may
create offline labels, but neither future observations nor reference geometry
may enter live inference. Compare conventional and learned policies on the same
held-out layouts, budgets, launch conditions and compute hardware. Measure
end-to-end latency including validation and fallback, not inference alone.

Increase simulated commanded speed only in controlled steps after timing and
tracking validation. A faster decision does not alone justify faster motion.
Every speed step must retain coverage quality, actual-clearance margins and
estimator/freshness acceptance. Report speedup as a measured outcome; do not
promise that adding a neural network necessarily supplies it.

After a stable simulator baseline, size an onboard runtime and sensor package,
then progress through bench tests and supervised hardware work. Recognition,
semantic inspection and cooperative-drone tracking each follow with separate
labels, error/track-loss metrics and explicit scope.

## Startup discovery alongside engineering

The initial product hypothesis is portable indoor inspection software that
produces an understandable, evidence-backed map of what was and was not
verified. Test that hypothesis through interviews and sample reports before
claiming demand, a customer segment or a business model. No messages to third
parties are authorized merely by this roadmap.

A sample report should communicate the declared inspection scope, sensor and
software version, time span, estimated pose limitations, confirmed versus
disputed/unknown space, unresolved regions, and actual test acceptance. Ask
potential users which omission details matter, what constitutes useful evidence,
how long their existing workflow takes, and what would make a report unusable.
Treat their requirements as future task-specific acceptance criteria, separate
from this room's geometric benchmark.

Immediate engineering work remains the timing/clearance validation needed for
a reliable 99%+ baseline. The next coverage experiment should test repeatability
and efficient retained confirmations, rather than requiring resolution of the
best flight's final three cells before other progress can occur.
