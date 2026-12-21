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

| Metric | Result |
|---|---:|
| Historical confirmed coverage | 99.83% |
| Best coverage with current clock checks | 98.71% (1,765 of 1,788 cells) |
| Longest clock-aware route completion | 24 / 24 |
| Confirmed coverage on that flight | 98.27% (1,757 of 1,788 cells) |
| False-free cells on that flight | 0 |
| Minimum extra clearance | 0.236 m |
| Maximum path error | 0.023 m |
| Median mapping and planning time | 12.50 s |
| Regression tests passing | 339 |

The highest-coverage run under current clock checks completed 22 of
24 sections. It landed after the planner found no further viewpoint
within the remaining route budget. The flight passed the clock, pose
and IMU checks with zero false-free cells. The clearance, path error
and planning time in the table refer to the 24-section flight.

The current qualification target is at least 99% confirmed
coverage while completing all 24 route sections and satisfying
the sensing, timing, and flight safety checks.

The [24-section simulation](docs/shared-verification-2026-12-19.md)
passed every qualification check except final coverage. It finished
14 cells short of the 1,771-cell minimum.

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
- [ ] Complete a qualifying 99%+ coverage mission
- [ ] Demonstrate repeatability across ten trials
- [ ] Validate unfamiliar simulation layouts
- [ ] Reduce mapping and planning latency
- [ ] Evaluate learned viewpoint ranking
- [ ] Develop a supervised physical prototype

## Limitations

Current results are from controlled simulation environments.
Physical flight, arbitrary indoor environments, and
general-purpose SLAM remain unvalidated.
