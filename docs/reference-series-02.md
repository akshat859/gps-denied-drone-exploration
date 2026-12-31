# Stage 4 reference layout, Series 02

**Zero of ten flights qualified.** Seven completed all 24 sections.
Those seven passed every qualification check except confirmed coverage.
The other three stopped early. Keep [Series 01](reference-series-01.md)
as the reference configuration. Its four passes remain the better result.

| Seed | Sections | Confirmed | Blocked | Unknown | Reason for failure |
|---|---:|---:|---:|---:|---|
| 4101 | — | — | — | — | Lost tracking or progress during steady hover |
| 4102 | 24 | 1,756 | 26 | 6 | 15 cells short |
| 4103 | 18 | 1,761 | 27 | 0 | Stale diagnostic delivery at 112.4 ms |
| 4104 | 24 | 1,765 | 16 | 7 | 6 cells short |
| 4105 | 12 | 1,747 | 21 | 20 | Clock transport returned to warmup |
| 4106 | 24 | 1,761 | 27 | 0 | 10 cells short |
| 4107 | 24 | 1,754 | 32 | 2 | 17 cells short |
| 4108 | 24 | 1,768 | 15 | 5 | 3 cells short |
| 4109 | 24 | 1,751 | 30 | 7 | 20 cells short |
| 4110 | 24 | 1,768 | 17 | 3 | 3 cells short |

Blocked and unknown counts refer to reference free cells missing from
the final confirmed map. Seed 4101 produced no coverage score. All ten
captures confirmed disarm during cleanup. The nine coverage reports
recorded landing and disarm, no GPS fusion, zero false-free cells and
zero unsafe proposals. On 4105 a 115.47 ms gap between native clock
receipts coincided with the clock transport leaving the open state.
The separate IMU supervisor recorded no fault.

## What changed

The simulator used floor-junction mapping, above-floor targets, buffered
LiDAR processing, the 1 ms interpreter switch interval, late-view and
distant-first planning, and the [retained shortcut](nearby-exploration.md#retained-shortcut-in-simulation).
The launcher froze the commands, source hashes, replay evidence and
simulator configuration before launch. Seeds 4101 through 4110 ran
once each in ascending order. The layout, 1,788-cell reference, 1,771-cell
minimum, 24 sections and independent qualification checks stayed fixed.
The goal remains ten passes in ten flights.

Only 4103 used the shortcut. At checkpoint 18 the planned distance
fell from 5.002 m to 2.002 m. The next map confirmed four of five
predicted targets including the extra cell (13, 1, 1). It marked the
fifth blocked. The flight later failed supervision. The two series
differ in several settings and host scheduling can vary between runs.
These data cannot attribute the regression to one change.

Across the seven complete flights, 163 of 193 missing cell observations
were marked blocked and 30 were unknown, counting each flight separately.
Even resolving every unknown would leave 4102, 4106, 4107 and 4109
below the minimum. The next comparison should replay the same scans
with the two mapping configurations and trace which blocked cells
remain unresolved after verification. Keep independent false-free
and clearance checks in that comparison.

## Verification

From the repository root with the local archives available, run

```bash
python3 -m gazebo.report_repeatability output/gazebo/reference-series-02
python3 -m gazebo.inspect_clock_gap output/gazebo/reference-series-02/4105/flight
```

The report checks launch seeds and stored results against qualification
files. The local archive contains the plan, raw simulator captures,
sampler logs and independent scores. The simulation launcher
`PYTHONPATH=. python3 -m gazebo.repeat_shortcut` requires the archived
Series 01 commands, matching motion evidence, simulator build and
completed shortcut replay. It skips completed seeds and refuses to
overwrite interrupted attempts or change the frozen plan.
