# GPS-Denied Autonomous Drone Exploration

An autonomous quadcopter navigation and mapping project for
indoor environments where GPS is unavailable.

The system uses LiDAR measurements, estimated vehicle pose,
3D occupancy mapping, and coverage-driven route planning to
explore unfamiliar indoor spaces.

Development currently focuses on simulation using PX4 and Gazebo,
with the long-term goal of building a supervised physical prototype.

## Project objectives

- Explore unfamiliar indoor environments without GPS.
- Construct a three-dimensional map from LiDAR observations.
- Select viewpoints that increase confirmed coverage.
- Avoid obstacles and maintain verified flight clearance.
- Minimize redundant movement and mapping delays.
- Validate navigation and fault handling before hardware testing.

## Current results

The primary simulation benchmark contains 1,788 reference
free-space voxels, each measuring 0.5 m along each axis.

**Stage 4 remains open.** [Series 03](docs/reference-series-03.md)
qualified 4/10 flights, up from 0/10 in [Series 02](docs/reference-series-02.md)
and tied with [Series 01](docs/reference-series-01.md). Seven flights
completed all 24 sections. Three missed the 1,771-cell minimum and
three others stopped on clock checks. The goal is 10/10.

All three initial [CPU placement comparisons](docs/series-03-placement.md)
passed the clock checks. Only 4101 qualified overall. A later 4104
comparison stopped on a clock gap with the same placement.

The [final verification experiment](docs/final-cross-check.md) recovered
a useful last route in one archived flight. Neither new simulation
exercised it. These comparisons are separate from the frozen score.

A fresh [calibrated LiDAR comparison](docs/inspection-pixel-calibration.md)
on seed 4108 qualified with 24/24 sections and 1,776 confirmed cells
(99.33%). It recorded zero false-free cells and zero unsafe proposals.
This pilot is separate from the fresh 4108 flight in Series 03.

The flight metrics below describe the first qualifying simulation.

| Metric | Result |
|---|---:|
| Historical confirmed coverage | 99.83% |
| Confirmed coverage with current clock checks | 99.22% (1,774 of 1,788 cells) |
| Route sections completed | 24 / 24 |
| False-free cells on that flight | 0 |
| Minimum extra clearance | 0.236 m |
| Maximum path error | 0.017 m |
| Median mapping and planning time | 26.71 s |
| Regression tests passing | 500 |

The [first qualifying simulation](docs/route-cost-2026-12-20.md)
completed all 24 sections and passed the sensing, timing, clearance
and landing checks. Its final map exceeded the 1,771-cell minimum by
three cells. In the [ten-trial repeatability study](docs/reference-series-01.md),
four flights qualified and seven completed all 24 sections. All ten
landed and disarmed with zero false-free cells and zero unsafe proposals.
The ten-of-ten repeatability requirement remains open.
Run `python3 -m gazebo.report_repeatability output/gazebo/reference-series-03`
to [check the planned trials and separate experiments](docs/reference-series-01.md#reading-the-score).

An [experimental wall–floor correction](docs/floor-junction.md) recovered
two blocked routes in replay. With below-floor exploration targets
excluded, both follow-up flights finished all 24 sections but missed
the coverage minimum by four cells and one cell. With buffered LiDAR
processing, one 4108 flight stopped on a clock check and the repeat
qualified at 99.11% with a 7.38 s median mapping and planning time.
In three further buffered flights, two stopped on clock checks and
one completed all sections seven cells short. With temporary logs in
RAM, both follow-up flights passed timing. Seed 4104 qualified at
99.33% and seed 4106 finished one section short at 99.38%. These
experiments remain separate from the baseline. Two more RAM-backed
comparisons missed different requirements. Seed 4103 completed 24
sections five cells short. Seed 4105 reached 99.33% but stopped after
21 sections. The [late route analysis](docs/floor-junction.md#late-route-budget-comparison)
compares the short stops with alternative verification viewpoints.
The [frontier replay](docs/floor-junction.md#frontier-access-on-4103)
traces why five floor cells stayed unknown on 4103.
The [visibility warning study](docs/frontier-risk.md) tested whether
the planner could anticipate those losses across seven recordings.
The [verification replay](docs/verification-access.md) found one
recorded stop where clearing a disputed cell opened predicted views
of two previously inaccessible frontiers.
An [optional verification viewpoint change](docs/verification-view.md)
found extra predicted views at four replay checkpoints. It did not
trigger on either fresh flight. Seed 4110 qualified at 99.11% and
4103 finished at 96.09%. The option remains experimental.
The [nearby waypoint experiment](docs/nearby-exploration.md) changed
nine replay decisions. Neither initial flight selected a substitute.
Seed 4103 finished one cell short and 4105 stopped on a clock check.
A [traced repeat of 4105](docs/nearby-exploration.md#traced-repeat-of-4105)
used two nearby waypoints and qualified with 1,777/1,788 cells (99.38%).
This passing comparison flight is outside the frozen series.
The [buffered control](docs/nearby-exploration.md#traced-buffered-control)
confirmed all 13 forecast additions before a clock rejection in section 22.
Nearby exploration remains opt-in.
The [TIMESYNC audit](docs/nearby-exploration.md#timesync-reply-timing)
places PX4's confirmation 78.24 ms after the control's reply decision.
Two [instrumented motion trials](docs/nearby-exploration.md#instrumented-motion-trials)
passed all checks and matched 7,257 replies to PX4 records.
The [instrumented buffered flight](docs/nearby-exploration.md#instrumented-coverage)
qualified at 99.38% with nearby exploration disabled. Peak clock age
reached 97.21 ms against the unchanged 100 ms limit.
The [instrumented follow-ups](docs/nearby-exploration.md#instrumented-follow-ups)
stopped on clearance at seed 4103 and clock age at 4107. The three
instrumented attempts are separate from the frozen series.
The [clock and clearance follow-up](docs/nearby-exploration.md#clock-notification-trials)
tested a shorter Python thread switching interval in motion trials
and found an equal-distance route around the disputed 4103 cell in replay.
The [1 ms coverage trial](docs/nearby-exploration.md#short-switch-coverage-on-4107)
passed clock checks and reached 99.38% on 4107. It stopped after 22 of
24 sections when no frontier fit the remaining travel budget.
An [offline route replay](docs/nearby-exploration.md#late-exploration-ties)
found a first stop that kept both final targets within reach on 4107.
The [opt-in simulation](docs/nearby-exploration.md#late-view-simulation)
reproduced that stop in replay. A fresh 4107 flight stopped on a clock
gap after 19 sections, before the planner could use the rule.
A [repeat with PX4 queue sampling](docs/nearby-exploration.md#px4-queue-timing-on-4107)
passed all 24 sections with 1,774 confirmed cells. The late-view rule
was unused. This comparison is outside the frozen series.
The [full-flight timing analysis](docs/nearby-exploration.md#voter-pauses-across-4107-flights)
found substantial CPU wait in two of the repeat's 12 long voter pauses.
The [CPU timing comparison](docs/nearby-exploration.md#cpu-timing-on-4107)
stopped after 21 sections. PX4 voter updates continued while the
supervisor rejected stale clock evidence.
Two [supervisor timing trials](docs/nearby-exploration.md#supervisor-thread-timing-on-4107)
recorded a clock stop during hover and a separate flight that passed
clock checks but ran out of reachable targets after 22 sections.
An [offline target-order replay](docs/nearby-exploration.md#seeing-the-near-target-in-motion)
found a route to the distant cell with a predicted view of the nearer
cell along the way. The [distant-first trial](docs/nearby-exploration.md#distant-first-simulation)
completed all 24 sections with 1,770 confirmed cells, one short of
qualification. The rule triggered only in replay.
A [checkpoint 10 replay](docs/nearby-exploration.md#shortening-a-retained-exploration-route)
found an earlier view that could save one section and bring three
missed floor cells within reach.
The [offline follow-up](docs/nearby-exploration.md#isolating-the-half-gain-rule)
found eight more candidate routes and traced the 4105 rejection to
stale native and peer timestamps. The live limits remain unchanged.
The [clock delivery trace](docs/nearby-exploration.md#clock-delivery-across-processes)
shows that the independent Gazebo clock reader paused alongside PX4
on 4105 and continued receiving updates on two other clock stops.

## System architecture

```mermaid
flowchart TD
    A[3D LiDAR] --> B[Pose Estimation]
    B --> C[Registered Point Measurements]
    C --> D[3D Occupancy Map]
    D --> E[Viewpoint Selection]
    E --> F[Route Planning]
    F --> G[Clearance Validation]
    G --> H[Flight Supervision]
    H --> I[PX4 Flight Controller]
    I --> J[Gazebo Simulation]
    J --> A
```

## Technical approach

### Mapping

LiDAR observations are projected into a three-dimensional
voxel grid. The mapper maintains separate evidence for
free, occupied, disputed, and unknown regions.

Repeated measurements and spatially separated observations
are used to resolve conflicting evidence.

### Exploration

The planner selects viewpoints based on expected information
gain, travel distance, and remaining route budget.

### Flight safety

Proposed routes must satisfy clearance constraints for the
aircraft's swept volume and potential descent paths.

The flight supervisor monitors measurement freshness,
clock synchronization, estimator state, and command admission.

## Technology

| Component | Technology |
|---|---|
| Core algorithms | Python |
| Performance optimization | C, C++ |
| Flight controller | PX4 |
| Simulation | Gazebo |
| Communication | MAVLink |
| Development environment | Ubuntu 24.04 / WSL 2 |
| Testing | Python unittest |
| Visualization | SVG, ParaView |

## Repository structure

| Directory | Purpose |
|---|---|
| `drone_inspection/` | Mapping, planning, sensing, and evaluation |
| `gazebo/` | Simulator integration and flight experiments |
| `gazebo/worlds/` | Simulation environments |
| `tests/` | Automated regression tests |
| `docs/` | Technical documentation and experiment reports |

## Getting started

The introductory Python experiments require Python 3.10
or newer.

Clone the repository.

```bash
git clone https://github.com/akshat859/gps-denied-drone-exploration.git
cd gps-denied-drone-exploration
```

Run the introductory mapping experiments.

```bash
python3 -m drone_inspection.stage1
python3 -m drone_inspection.frontier
python3 -m drone_inspection.multilevel
```

Run the regression tests in the configured development environment.

```bash
python3 -m unittest discover -s tests -v
```

Generated reports are written to the `output/` directory.

PX4/Gazebo experiments require additional software,
simulator models, and build artifacts. Archived flight logs
and generated binaries are excluded from this repository.

## Development roadmap

- [x] Basic LiDAR simulation
- [x] Fixed-height coverage mapping
- [x] Three-dimensional voxel mapping
- [x] PX4 and Gazebo integration
- [x] GPS-denied simulated flight
- [x] Autonomous viewpoint selection
- [x] Clock synchronization and fault-response testing
- [x] Complete a qualifying 99%+ coverage mission
- [ ] Demonstrate repeatability across ten trials
- [ ] Validate unfamiliar simulation layouts
- [ ] Reduce mapping and planning latency
- [ ] Evaluate learned viewpoint ranking
- [ ] Develop a supervised physical prototype

## Limitations

Current results are from controlled simulation environments.
Physical flight, arbitrary indoor environments, and
general-purpose SLAM remain unvalidated.
