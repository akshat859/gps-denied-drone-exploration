# Series 03 — calibrated LiDAR repeatability

**Four of ten flights qualified.** This recovers the pass count from
[Series 01](reference-series-01.md) after [Series 02](reference-series-02.md)
had no passes. All three series completed 24 sections on seven flights.
The ten-pass requirement remains open.

The runner verified the [qualifying pilot](inspection-pixel-calibration.md)
and its 92 pinned inputs before freezing the plan. It launched Gazebo once
per seed in ascending order with the pilot's calibrated projection, corner
matching, planner, 1 ms interpreter switch interval and unchanged scoring
rules. The original 4108 pilot is excluded. A simulator seed does not
control host scheduling, so these comparisons cannot isolate the effect
of one change.

| Seed | Sections | Confirmed | Blocked | Unknown | Outcome |
|---|---:|---:|---:|---:|---|
| 4101 | — | — | — | — | Clock interruption in steady hover |
| 4102 | 24 | 1,772 | 16 | 0 | Pass |
| 4103 | 24 | 1,776 | 11 | 1 | Pass |
| 4104 | 0 | 967 | 16 | 805 | Clock interruption after initial map |
| 4105 | 24 | 1,776 | 12 | 0 | Pass |
| 4106 | 24 | 1,728 | 40 | 20 | 43 cells short |
| 4107 | 24 | 1,766 | 22 | 0 | 5 cells short |
| 4108 | 24 | 1,777 | 11 | 0 | Pass |
| 4109 | 24 | 1,770 | 13 | 5 | 1 cell short |
| 4110 | 3 | 1,407 | 51 | 330 | Route entry rejected on clock age |

Blocked and unknown counts refer to the 1,788 reference free cells.
All ten captures confirmed disarm. The nine flights with a coverage
report recorded landing and disarm, no GPS fusion, zero false-free cells
and zero unsafe proposals. Seed 4101 stopped before its first map.

## Where the failures diverged

| Seed | Native receipt gap (ms) | Longest Gazebo tick (ms) | Clock event |
|---|---:|---:|---|
| 4101 | 110.70 | 102.03 | Transport returned to warmup |
| 4104 | 130.70 | 108.33 | Transport returned to warmup before the later odometry silence |
| 4110 | 126.49 | 8.41 | Last clock advance was 100.99 ms old at route entry |

On 4110 the simulator continued ticking while clock receipts stalled.
Compare native reader scheduling with the PX4 and supervisor traces
separately from the two long simulator steps. Keep the 100 ms limit.

On 4106, checkpoint 10 gained seven cells and moved 28 from confirmed
to blocked. Twenty of the lost cells had pending grazing returns.
Replay checkpoints 9–10 to test whether a different observation height
could resolve those conflicts. On 4107, every reference cell was already
known, so looking for unknown cells alone could not close the gap.

## Recheck the archive

From the repository root with the local captures available, run

```bash
series=output/gazebo/reference-series-03
python3 -m gazebo.report_repeatability "$series"
for seed in 4101 4104 4110; do
  python3 -m gazebo.inspect_clock_gap "$series/$seed/flight"
done
```

The WSL launcher is `PYTHONPATH=. python3 -m gazebo.repeat_calibrated`.
It verifies the pilot inputs and frozen plan, checks completed scores
against the qualification reports and refuses to overwrite an unfinished
attempt. Raw evidence and the plan remain under the local series directory.
