# Clock admission evidence and return to coverage flight

Declared before the new unarmed captures on 4 December 2026. Reuse the
first-pose PX4 build, runtime, models, world and half-speed settings. Use the
existing measured LiDAR controller and its original unarmed limits and 40 s
study. The opt-in transport records the clock views checked by the single I/O
owner immediately before invoking the guarded send, plus separate send-entry
and completion times. Evaluate admission against that same recorded view.
Retain the original thresholds and scorer and preserve all earlier verdicts.
Use ordinary simulator teardown.

Run two clean attempts in fresh directories and score them independently. After
a clean pass, repeat the established one-observation clock-guard rewind case.
Require the original strict score, complete receiver lineage, first-pose
startup evidence and an admission proof for every transmitted pose and setpoint.
The independent proof audit checks native observation identity and timing,
clock age at final admission and API entry, pose age, transport counts, and
inhibition order. Unit controls exercise a newer clock update during the send,
stale or future evidence, and missing proof. The fault must keep the adapter
latched after clock observations recover. The rewind changes only one guard
observation. Controller loss and planned logger draining keep their separate
protocols and earlier results.

The coverage milestone remains a simulated flight driven by its own live LiDAR
map and estimated pose. Before attempting it, finish ground startup, clock
admission, planned shutdown and controller-loss evidence. Then qualify the
clock-aware airborne hover and landing lifecycle, followed by the moving
fault-response test with the original 1.5 simulation-second stop criterion.
Replay the fixed coverage and route regressions before the new coverage flight.
Keep the 1,788-cell denominator, 24 sections, 0.65 m mapped envelope and
0.150 m tracked clearance and path-error requirements. Score and report current
confirmations against the 99% floor of 1,771 cells. No new flight score follows
from an unarmed pass.
