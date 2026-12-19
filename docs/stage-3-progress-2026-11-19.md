# Project progress — 19 November 2026

Stage 3 has a working GPS-free mapping-and-planning loop in a controlled 3D simulation. It remains in progress: the latest flight passed its flight checks but did not reach 100% confirmed coverage or improve the previous single-flight record.

## Latest completed experiment

Run: `output/gazebo/lidar-east-wall-confirmation-rate`.

Verification goals now favor the number of cells that can plausibly be confirmed per estimated travel-and-hover time. The planner chooses a bounded observation duration from the measured scan deficit and commits to achievable targets. Exploration retains its view-count objective. Classification thresholds, depth-edge protection, flight clearance, and descent checks are unchanged. This trial also increased the route budget from twenty to 24 sections, so it cannot isolate the effect of goal ranking alone.

| Measure | Result |
| --- | ---: |
| Final currently confirmed modeled-free cells | **1,776 / 1,788 — 99.33%** |
| Final confirmed volume | **222.0 / 223.5 m³** |
| Best checkpoint in this flight | 1,780 / 1,788 — 99.55% |
| Prior best fully passing single flight, unchanged | 1,782 / 1,788 — 99.66% |
| Remaining modeled-free cells | 12 blocked, 0 unknown |
| Modeled-free cells with any free observation | 1,788 / 1,788 |
| Modeled-free cells confirmed at least once during this flight | 1,787 / 1,788 |
| Occupied or outside cells ever classified free | **0** |
| Route proposals failing independent checks | **0** |
| Completed route sections / moving segments | 24 / 64 |
| Selected goals reached | 11 / 11: eight exploration, three verification |
| Accepted mapping scans | 4,543 |
| Commanded distance across registered moving segments | 46.959 m |
| Maximum measured deviation from a commanded leg | 0.085 m, below the 0.150 m limit |
| Minimum sampled clearance beyond the airframe | 0.176 m |
| Maximum scored LiDAR / PX4 3D position error | 0.032 / 0.060 m |
| Mapping plus planning wall time per handoff, min / median / max | 19.97 / 30.07 / 41.07 s |
| Full flight score | Passed; GPS not fused; continuous LiDAR fusion in scored motion and survey windows; landed and disarmed |

The coverage denominator stays fixed at all 1,788 modeled-free 0.5 m cubes, including missed and disputed cells. Each cube is 0.125 m³. Coverage measures sensed space rather than the volume physically traversed by the quad. A free observation means a LiDAR ray supplied free-space evidence; confirmation requires the classifier's actual evidence rules to pass. Thus 100% observation coverage does **not** mean a currently complete free map. Nor do confirmations accumulated across different times or flights demonstrate one complete current map.

Clearance here is the distance remaining between modeled obstacles and the conservative airframe envelope along sampled motion. The 0.176 m value is extra room beyond the airframe, not distance from the quad's center. The route audit additionally checks the mapped flight/descent envelope and independent room geometry. These measurements support this simulation trial; they are not hardware clearance guarantees.

## Why the last cells remain unresolved

The last map update dropped from 1,780 to 1,776 confirmed cells. Four previously confirmed cells, `(0,0,0)`, `(0,0,4)`, `(10,0,0)`, and `(10,9,1)`, each acquired one additional hit and lost enough recent evidence or viewpoint support to become blocked again. No new cells became confirmed in that update. These locations are near boundaries or obstacle edges in the scoring room. The saved before/after evidence establishes the resets; the raw rays still need inspection to establish the geometric cause of each hit.

Other remaining conflicts include insufficient recent clear scans, insufficient separated viewpoints, and inadequate free-to-hit ratios. These conditions overlap. More observation time alone will not reliably resolve cells that repeatedly receive conflicting returns. The classifier correctly preserves uncertainty under its present rules; changing those rules requires evidence that real obstacles remain blocked.

All 126 Python tests pass. All 97 proposals from recorded maps pass the mapped-envelope, independent geometry-clearance, and remaining-distance checks. Recorded-map checks preserve the observations and do not establish additional flown coverage. Both extended hovers selected in the live flight completed: eight and six seconds.

## Stage 3: demonstrated and remaining

Demonstrated in the partitioned simulation room:

- Estimated 3D position supports mapping and planner-selected motion with GPS disabled, including altitude changes.
- The quad chooses later exploration and verification goals from the same flight's accumulated LiDAR map, retains goals across bounded route sections, and reaches them.
- Clearance and descent checks gate proposed routes; independent scoring checks tracking, pose error, LiDAR continuity, and map correctness.
- Complete recordings, map snapshots, route decisions, coverage graphics, tests, and reproduction instructions are organized in the repository.

Still required before treating Stage 3 as complete:

- Resolve the remaining conflicts and demonstrate stable full confirmed coverage without false-free classifications, rather than only accumulating observations.
- Repeat validation across launches and unseen layouts; test pose ambiguity, drift, sensor interruptions, and recovery.
- Address the current roughly 30-second median mapping/planning handoff on the host. This is a stop-and-plan prototype, not continuous fast obstacle reaction. This timing is separate from command-to-motion latency.
- Reduce dependence on the known launch origin and grid-aligned surface assumptions. General SLAM and loop closure have not been demonstrated.

The initial launch/climb/sweep is scripted. Later survey goals and their paths are selected automatically from estimated pose and measured map evidence. Planning runs on the host through Windows/WSL while PX4 controls the simulated vehicle. Ground-truth geometry and pose are used for independent scoring, not supplied as the live planner's room map. Onboard compute integration and hardware autonomy remain future work.

## Overall project status

| Project area | Current status |
| --- | --- |
| Stage 1: sensing, coverage metrics, and exploration baseline | Verified in idealized experiments, including a 100% modeled-floor baseline and occlusion/revisit checks. |
| Stage 2: 3D flight simulation and visualization | Demonstrated in PX4/Gazebo: altitude changes, obstacle/clearance checks, recorded trajectories, and ParaView/video workflow. |
| Stage 3: GPS-free estimated-pose mapping and planning | Working controlled-room simulation prototype; coverage reliability and broader robustness validation remain open. |
| Hardware design, integration, and flight | Frame/sensor/compute/battery and mass budget, bench validation, manual hover, and supervised autonomous indoor flight remain. |
| Cooperative flying-device recognition and tracking | Not implemented; begin with labeled simulation data and a cooperative test quad, then evaluate position error and track loss/recovery. |
| Multiple quad exploration | Separate stretch objective after reliable single-quad operation. |

This is an advanced simulation prototype, not a completed GPS-free hardware drone. A whole-project percentage would disguise the substantial untested hardware and perception work.

## Immediate next step

Trace the raw measured rays and registration around the four cells that became blocked in the final update. Test whether the late hits belong to supported wall/floor/platform surfaces or actual occupied interiors, retaining the conservative depth-edge guard. Replay any proposed fix over the failed beam-edge recording and successful flights, checking every scan for false-free cells and auditing all route envelopes. Only after those checks pass, run a fresh same-flight mapping/planning trial and assess the final current map again. Simply adding route sections did not improve the record in this experiment.

## Saved evidence

- [Flight summary](../output/gazebo/lidar-east-wall-confirmation-rate/flight-summary.json)
- [Remaining conflicts](../output/gazebo/lidar-east-wall-confirmation-rate/remaining-conflicts.json)
- [Last-update evidence comparison](../output/gazebo/lidar-east-wall-confirmation-rate/final-update-comparison.json)
- [Route audit](../output/gazebo/lidar-east-wall-confirmation-rate/map-route-audit.json)
- [Measured survey holds](../output/gazebo/lidar-east-wall-confirmation-rate/survey-holds.json)
- [Final coverage slices](../output/gazebo/lidar-east-wall-confirmation-rate/handoff_coverage-25.svg)
- [Recorded-map proposal checks](../output/gazebo/confirmation-rate-checks/summary.json)
- [Runbook and reproduction command](px4-gazebo.md#ranking-attainable-confirmations-against-travel-and-hover-time)

The small progress report and source files can be uploaded to GitHub; large recordings remain under ignored `output/`. Artifact links require keeping the corresponding local recording folder or publishing it separately.
