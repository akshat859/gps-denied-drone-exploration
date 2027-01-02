# Series 03 timing and coverage follow-up

All three [Series 03](reference-series-03.md) clock stops coincided
with extended periods of unchanged CPU 0 counters. The first two
included a slow Gazebo tick. On 4110 Gazebo kept stepping, but the
clock reader fell behind. The owner thread accumulated less than
0.1 ms of runnable wait in each sampled window.

CPU 0 had at least one interval of 80 ms or longer with unchanged
counters on each stopped flight and one of the seven completed flights.
The sampler excludes gaps between reads longer than 20 ms. These
are Linux tick observations, not a measurement of host CPU starvation.

## Isolated placement experiment

The opt-in wrapper `gazebo.capture_without_cpu0` runs Gazebo and the
bulk recorders on CPUs 1 and 2 instead of 0, 1 and 2. PX4 stays on
5 and 6, supervision on 3 and 7, and mapping on 4. The wrapper only
accepts the eight-CPU dual-supervisor layout. It records its own source
hash and a protocol flag. The normal launcher and Series 03 remain
unchanged.

Clean motion and diagnostic-silence motion both passed the motion,
clock, braking and heading checks before the three coverage launches.
The comparisons retained the calibrated mapper and 100 ms clock limit.

| Seed | Peak clock age | Sections | Confirmed | Result |
|---|---:|---:|---:|---|
| 4101 | 62.70 ms | 24 | 1,773 | Qualified |
| 4104 | 71.98 ms | 23 | 1,779 | No frontier within budget |
| 4110 | 71.93 ms | 24 | 1,752 | 19 cells short |

All three landed and disarmed without GPS fusion, false-free cells or
unsafe proposals. No repeat recorded an unchanged CPU 0 interval
of 50 ms or longer. The original condition did not recur, so the
experiment cannot establish whether placement prevented a timing stop.
The default CPU layout stays unchanged.

## Coverage evidence

At comparison 4104 checkpoint 23 the only conflict with a predicted
verification view within the remaining 5.001 m was (13, 0, 3).
The nearest view for a different conflict was 7.001 m away.
Checkpoint 24 had no predicted verification view among 76 reachable
unvisited stops within 2.501 m, or among 78 including visited stops.
An earlier planning decision would be needed to reserve another useful
observation. On comparison 4110 the final map had 21 blocked reference
cells and 15 unknowns.

## Recheck local evidence

From the repository root with the saved captures, run

```bash
root=output/gazebo
python3 -m gazebo.inspect_cpu_placement "$root"/reference-series-03/41{01..10}/flight \
  "$root"/without-cpu0-audit/coverage-{4101,4104,4110}/flight
python3 -m gazebo.report_repeatability "$root/reference-series-03"
```

The local comparison folder contains the motion pair, score files,
per-flight plans and raw captures. For new experiments use
`python3 -m gazebo.capture_without_cpu0 motion` with the short-switch
motion arguments and `python3 -m gazebo.capture_without_cpu0 coverage`
with the corresponding calibrated coverage arguments. Use fresh output
paths and the matching motion evidence for this placement.
