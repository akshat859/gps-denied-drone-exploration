# PX4 and Gazebo setup

Gazebo supplies the environment, LiDAR measurements, and vehicle dynamics. PX4 runs the autopilot in software-in-the-loop (SITL) mode and stabilizes the simulated quad. This project's Python code turns a scan and a pose into a coverage map and chooses where to inspect next. The first integration checks test the sensor and autopilot independently.

## Install the simulation toolchain

On Windows, use Ubuntu 24.04 under WSL 2. If needed, install it from **Windows PowerShell** and create a Linux user and password when prompted. Run the second command from PowerShell to reopen the distribution later. [PX4 Windows setup](https://docs.px4.io/main/en/dev_setup/dev_env_windows_wsl#install-wsl2) · [Microsoft WSL installation](https://learn.microsoft.com/en-us/windows/wsl/install#ways-to-run-multiple-linux-distributions-with-wsl)

```powershell
wsl --install -d Ubuntu-24.04
wsl -d Ubuntu-24.04
```

Inside **Ubuntu 24.04**, check `cat /etc/os-release` for `VERSION_ID="24.04"`. Keep the PX4 checkout under your Linux home directory for the build. If `~/PX4-Autopilot` already contains the v1.17.0 checkout with its submodules, start at `cd ~/PX4-Autopilot` and run the installer. It will ask for your Ubuntu password if `sudo` needs authentication. [PX4 release](https://github.com/PX4/PX4-Autopilot/releases/tag/v1.17.0) · [PX4 WSL toolchain instructions](https://docs.px4.io/main/en/dev_setup/dev_env_windows_wsl#install-px4-toolchain)

```bash
cd ~
git clone --branch v1.17.0 --recurse-submodules https://github.com/PX4/PX4-Autopilot.git
cd ~/PX4-Autopilot
bash Tools/setup/ubuntu.sh --no-nuttx
```

After setup completes, exit Ubuntu. Restart WSL from PowerShell once you have saved work in any open WSL sessions, then reopen 24.04. [Microsoft WSL shutdown command](https://learn.microsoft.com/en-us/windows/wsl/basic-commands#shutdown)

```powershell
wsl --shutdown
wsl -d Ubuntu-24.04
```

## Measure a known wall

Open two Ubuntu 24.04 terminals and navigate to the root of this project in each one. A Windows checkout is visible under `/mnt/c/` in Ubuntu. In the first terminal, launch the test world. The stationary LiDAR is 1 m above the floor, 1.50 m from the wall face, and rotated 30 degrees to exercise the sensor-to-world transform. [Gazebo LiDAR documentation](https://gazebosim.org/docs/harmonic/sensors/#lidar-sensor)

```bash
gz sim -r gazebo/worlds/known_wall.sdf
```

In the second, capture a scan and run the check. It verifies that three beams project to the known wall plane within 3 cm, checks a beam that faces away from the wall, and feeds the scan into the same coverage mapper used by the frontier planner. The perpendicular range should be 1.500 m. [Gazebo LaserScan message](https://github.com/gazebosim/gz-msgs/blob/gz-msgs10/proto/gz/msgs/laserscan.proto)

```bash
mkdir -p output/gazebo
timeout 20s gz topic -e -t /known_wall/scan -n 1 --json-output > output/gazebo/scan.json && \
  python3 -m drone_inspection.known_wall output/gazebo/scan.json
```

The live check passed in Gazebo Sim 8.15.0 at 1.500 m. The scan's `worldPose` field was sensor-relative in this run, so the check uses the surveyed static pose from the SDF. The flight replay uses a separately timestamped Gazebo model pose.

## Launch the quad

Stop the known-wall world with `Ctrl+C` in its terminal. In Ubuntu, launch the stock X500 with a horizontal LiDAR. The flight check is a steady hover followed by landing. A stock flight is a simulator and autopilot check. Later runs will use GPS-free pose estimates. [PX4 Gazebo vehicle targets](https://docs.px4.io/v1.17/en/sim_gazebo_gz/#running-the-simulation)

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500_lidar_2d
```

At the `pxh>` prompt, set a 1 m takeoff target, check preflight status, and request takeoff after the check passes. [PX4 takeoff mode](https://docs.px4.io/main/en/flight_modes_mc/takeoff)

```text
param set MIS_TAKEOFF_ALT 1
commander check
commander takeoff
```

Once the simulated quad has settled, run `listener vehicle_local_position` twice a few seconds apart. PX4's local frame uses positive down, so `z` should be near −1 m relative to the ground origin and should stay roughly steady. Then run `commander land` and confirm that the simulated quad lands. [PX4 commander implementation](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp)

## Launch the 3D test room

The room uses the same geometry as the Python variable-height survey. After verifying the stock hover, stop the stock simulation. To preview the room, run the following from this project's root in Ubuntu. The resource path lets Gazebo resolve the stock X500 model and its LiDAR when PX4 spawns it.

```bash
export GZ_SIM_RESOURCE_PATH="$HOME/PX4-Autopilot/Tools/simulation/gz/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -r gazebo/worlds/multilevel_inspection.sdf
```

In a second Ubuntu terminal, launch the autopilot in standalone mode against that running world. The spawn point is over the first XY scan location in the Python survey. [PX4 standalone mode and model pose](https://docs.px4.io/v1.17/en/sim_gazebo_gz/#standalone-mode)

```bash
cd ~/PX4-Autopilot
PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=multilevel_inspection \
  PX4_GZ_MODEL_POSE=1.25,1.25,0.2,0,0,0 make px4_sitl gz_x500_lidar_2d
```

## Record and replay a hover

Both worlds passed `gz sdf -k`. The stock X500 reached 0.984 m in PX4 local altitude on a 1 m target, landed, and disarmed. In the 3D room, separate takeoff and landing runs used targets of 1 m and 1.75 m. These checks used simulated GNSS. Connect a ground station before checking preflight. For headless verification, a loopback MAVLink heartbeat can supply the ground-station connection while PX4's normal checks remain enabled.

While the quad holds position, record both streams concurrently from the project root. These commands assume the default X500 model name and the same Gazebo transport partition as the simulator.

```bash
mkdir -p output/gazebo
timeout 15s gz topic -e -t /world/multilevel_inspection/pose/info \
  -n 80 --json-output > output/gazebo/hover_poses.jsonl &
pose_capture=$!
timeout 15s gz topic -e \
  -t /world/multilevel_inspection/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan \
  -n 12 --json-output > output/gazebo/hover_scans.jsonl &
scan_capture=$!
wait "$pose_capture"
wait "$scan_capture"
python3 -m drone_inspection.replay output/gazebo/hover_poses.jsonl \
  output/gazebo/hover_scans.jsonl --output output/gazebo/hover_beams.csv
```

Replay matches each scan to the nearest model pose within 30 ms of simulation time and applies the X500 LiDAR mount offset and model attitude. Each of the two recorded flights paired all 12 scans, with a maximum timestamp difference of 24 ms. Mean LiDAR height was 1.159 m and 1.802 m. At the lower height, projected returns hit the platform's near face. At the higher height, the beam plane cleared the platform and the captures had no returns from that face.

## Fly a continuous route and map the room

From the project root in Ubuntu, close any existing PX4 simulation and ground station using UDP port 14550, then run the experiment. The runner starts its own Gazebo transport partition and uses the PX4 setup's `pymavlink` package. Set `PX4_DIR` if the PX4 checkout lives outside `~/PX4-Autopilot`.

```bash
bash gazebo/run_route.sh
```

PX4 takes off to 1 m, switches to Offboard control, and follows a scripted route in north/east/up offsets from its starting point. It moves 1.5 m east, climbs to 1.75 m, moves 1.75 m north, then lands. Offboard setpoints stream at 20 Hz with a nominal 0.4 m/s speed between waypoints. Waypoint arrival is evaluated against the PX4 local position estimate with a 0.20 m tolerance. The mapper uses Gazebo ground truth and the full vehicle attitude to project rays. [PX4 Offboard mode](https://docs.px4.io/v1.17/en/flight_modes/offboard)

Both flights reached all four waypoints, landed, and disarmed. Replay paired all 1,152 scans on the first flight and 1,156 on the repeat within 8 ms. In each flight, 618 scans qualified after applying a 0.8 m minimum LiDAR height. With the original rule, both maps marked three occupied voxels free. Several contributing beams grazed obstacle edges before returning from farther surfaces. The mapper now requires a ray to cross the interior of a 0.5 m voxel at least 5 cm from its faces to contribute free-space evidence. The return location rule still samples 2 cm past the measured hit along the ray.

| Flight | Original coverage | Interior-only coverage | Occupied voxels marked free, original → interior | Min. side-wall clearance | Min. obstacle clearance |
| --- | ---: | ---: | ---: | ---: | ---: |
| First | 894/1,824 (49.0%) | 850/1,824 (46.6%) | 3 → 0 | 1.178 m | 0.694 m |
| Repeat | 916/1,824 (50.2%) | 836/1,824 (45.8%) | 3 → 0 | 1.186 m | 0.718 m |

Clearance uses sampled Gazebo model positions above 0.4 m and measures centerline distance to modeled surfaces. The largest gap between airborne poses was 24 ms in both runs. Full airframe clearance and simulator contact events require additional measurements. Returns still appeared in 75 and 84 reference free voxels, respectively. Test the mapping rule on additional layouts before using it to choose routes.

Each run writes to its own ignored `output/gazebo/` folder. Outputs include raw `poses.jsonl` and `scans.jsonl`, projected `beams.csv`, `voxels.csv`, `coverage.svg`, `coverage_summary.csv`, `trajectory.csv`, `clearance.json`, and simulator logs. Recompute the map with `python3 -m drone_inspection.voxel_coverage BEAMS --min-sensor-height 0.8 --output DIRECTORY`. Pass `--free-margin 0` to reproduce the original free-space rule.

## Test a second layout

The partitioned layout lowers the platform, moves the overhead beam, and adds a full-height divider with an opening at its north end. The established route stays on the spawn side of the divider, giving the mapper new occlusions while preserving the same commanded path. Pass a new output directory and the world name to run it.

```bash
bash gazebo/run_route.sh output/gazebo/partitioned-trial partitioned_inspection
```

For manual replays, pass `--world gazebo/worlds/partitioned_inspection.sdf` to `drone_inspection.clearance` and `drone_inspection.voxel_coverage` so they score against the correct layout.

The clearance scorer also reports a full-airframe lower bound at each recorded airborne pose. It subtracts a 0.50 m spherical envelope around the model origin from the measured centerline distance. The stock X500 rotor centers are 0.174 m off-axis in X and Y and 0.30 m above the model origin, including the base-link offset. The swept blade radius is about 0.14 m. The resulting farthest rotor point is about 0.49 m from the origin. The LiDAR and skids fit inside the same envelope. This estimate is conservative at the sampled poses. Continuous clearance and contact detection remain separate measurements.

Both partitioned runs reached all four waypoints, landed, and disarmed. The same commanded route gave different recorded paths and coverage. The mapper classified zero occupied voxels as free in both captures.

| Partitioned run | Free volume observed | Reference free voxels with returns | Min. sampled airframe obstacle bound | Max. scan/pose skew |
| --- | ---: | ---: | ---: | ---: |
| First | 677/1,788 (37.9%) | 58 | 0.221 m | 12 ms |
| Repeat | 594/1,788 (33.2%) | 49 | 0.145 m | 8 ms |

## Replay 3D frontier decisions

Run the offline planner from the project root with the projected beam CSV and the original Gazebo pose stream. For example, use the repeat run in the partitioned room.

```bash
run=output/gazebo/partitioned-repeat
python3 -m drone_inspection.frontier_3d "$run/beams.csv" "$run/poses.jsonl" \
  --output "$run/frontier-3d"
```

The replay accumulates ray evidence in scan order and evaluates one checkpoint per second of simulation time while the LiDAR is at least 0.8 m above the floor. It uses the recorded model pose, a 3 m budget for each proposal, and a 0.50 m spherical airframe envelope. For each leg, every voxel touched by that envelope must have free-space evidence and no LiDAR return evidence. Unknown space blocks a leg. The planner searches along the three grid axes for the nearest reachable vantage point within one voxel of unknown space beyond the clearance envelope. A diagonal connector from the recorded pose to the grid center uses a conservative bounding box. The planner reads scans and poses. Room geometry is used only for independent scoring. The proposals are computed offline and saved to CSV.

| Replay | Checkpoints | Start envelope not established as free | Routes proposed |
| --- | ---: | ---: | ---: |
| Original room repeat | 21 | 21 | 0 |
| Partitioned room repeat | 21 | 20 | 1 |

The partitioned replay proposed a 0.69 m route. A separate geometry check gave a 0.223 m conservative airframe clearance bound for its two legs. Most checkpoints lacked enough mapped free volume around the model origin, even when the prior scripted flight had clearance in the reference world. The current horizontal LiDAR leaves gaps above and below its scan plane, and the mounted sensor sits above the model origin. The next sensor trial should capture vertically resolved observations and compare the share of checkpoints that can produce a proposal at the same clearance requirement.

## Compare vertical sensing in replay

Both sensor models use the same recorded Gazebo poses, LiDAR mount, 270° horizontal field of view, 3° azimuth spacing, 30 m maximum range, and first-return ray casting against the room geometry. The multi-elevation model adds channels from −75° to +75° in 15° increments, including the same 0° channel as the horizontal model. Both evaluate 101 scan poses and 21 planner checkpoints per room. The trial matches poses and scan timing, so it measures the effect of adding elevation channels and the extra rays they provide. The planner still receives ray evidence and pose. Room geometry generates synthetic measurements and independently scores proposed paths.

| Layout | Free volume observed, horizontal → multi-elevation | Proposals, horizontal → multi-elevation | Multi-elevation proposals with 15 cm tracking reserve |
| --- | ---: | ---: | ---: |
| Original room repeat | 49.9% → 75.6% | 1/21 → 14/21 | 13/21 |
| Partitioned room repeat | 35.0% → 65.5% | 1/21 → 14/21 | 12/21 |

Both synthetic models marked zero occupied voxels free in these layouts. With the 0.50 m airframe envelope alone, the tightest proposed route left a 0.035 m clearance bound. With an extra 0.15 m reserve in the planner, the minimum geometry bounds beyond the airframe were 0.224 m and 0.211 m in the original and partitioned rooms. The 15 cm is an experimental reserve. The trial uses ideal ranges and exact pose, ignores airframe self-occlusion, and evaluates proposals offline. The horizontal figures here come from the matched synthetic model. The earlier replay used Gazebo's recorded horizontal sensor messages.

```bash
run=output/gazebo/partitioned-repeat
python3 -m drone_inspection.vertical_trial "$run/poses.jsonl" \
  --world gazebo/worlds/partitioned_inspection.sdf --output "$run/vertical-trial"
```

The run saves `summary.csv`, `checkpoints.csv`, and `proposals.csv` under the ignored output folder.

## Capture multi-elevation LiDAR in Gazebo

The launcher creates a run-local X500 variant using the stock sensor mount and adds a second GPU LiDAR to the same link. The inspection topic `/inspection/lidar_3d` has 91 azimuth samples, 11 elevation rows from −75° to +75°, and a 5 Hz update rate. PX4 uses its stock horizontal sensor topic. The room ceiling has render geometry so upward beams can see it. [Gazebo LiDAR sensor guide](https://gazebosim.org/docs/harmonic/sensors/#lidar-sensor)

```bash
run=output/gazebo/live-elevation-example
bash gazebo/run_route.sh "$run" partitioned_inspection multi-elevation
bash gazebo/compare_elevations.sh "$run" partitioned_inspection
```

The comparison extracts the zero-elevation row from the same captured scans and uses it as the horizontal baseline. The planner runs offline on both inputs with the 0.50 m airframe envelope, an extra 0.15 m reserve, and a 3 m proposal budget. The two replays share timestamps, poses, sensor mounting, and horizontal sample spacing. The 11-row replay uses additional rays. Its map is scored against the world SDF after accumulation.

Both flights completed all four waypoints and landed. Replay matched all 183 and 192 scans, respectively, with at most 8 ms of scan-to-pose skew. The map and planner use scans above the 0.8 m LiDAR height cutoff.

| Layout | Free volume observed, horizontal → all rows | Route proposals with 15 cm reserve, horizontal → all rows | Reference free voxels with returns, horizontal → all rows |
| --- | ---: | ---: | ---: |
| Original | 48.2% → 51.2% | 0/20 → 0/20 | 52 → 479 |
| Partitioned | 33.8% → 46.9% | 1/18 → 0/18 | 49 → 354 |

No occupied room voxels were marked free in either replay. Comparing downward returns with room-only ray intersections found 3,951 and 3,468 returns under 0.45 m that arrived more than 0.06 m before the predicted room surface. That pattern is consistent with the sensor seeing parts of the X500, which the idealized trial omitted. The occupancy map retains return evidence, so these near returns can mark part of the starting envelope as blocked. The next test should identify aircraft returns using the sensor mount and airframe geometry, account for blind directions, and replay both captures before commanding any planner-generated route.

## Filter likely aircraft returns

The opt-in `--filter-self-returns` replay flag discards a measured ray when its endpoint falls within approximate body-frame bounds for the X500 frame, skids, or rotor sweep. The discarded ray contributes no map evidence. Space behind the return stays unknown unless another ray observes it. The bounds are approximations of the simulated aircraft, so a genuine nearby return inside a bound could also be discarded. The planner continues to require observed free space throughout the 0.65 m radius that includes the airframe envelope and tracking reserve.

| Layout | Free volume observed, unfiltered → filtered | Proposals, unfiltered → filtered | Minimum checked proposal clearance beyond the airframe |
| --- | ---: | ---: | ---: |
| Original | 51.2% → 52.4% | 0/20 → 1/20 | 0.229 m |
| Partitioned | 46.9% → 47.9% | 0/18 → 4/18 | 0.250 m |

Both filtered maps marked zero occupied room voxels as free. At 14 checkpoints across the two runs, the start envelope still contained unknown voxels. At 19 it contained return voxels. A checkpoint can have both. Two additional checkpoints had enough clearance at the start, but the connector to the voxel grid center was blocked. The five proposed routes passed an independent geometry check and remain offline proposals.

```bash
world=partitioned_inspection
run=output/gazebo/live-3d-$world
filtered=$run/self-filter
python3 -m drone_inspection.replay "$run/poses.jsonl" "$run/scans.jsonl" \
  --require-multielevation --filter-self-returns --output "$filtered/beams.csv"
python3 -m drone_inspection.voxel_coverage "$filtered/beams.csv" \
  --world "gazebo/worlds/$world.sdf" --min-sensor-height 0.8 --output "$filtered"
python3 -m drone_inspection.frontier_3d "$filtered/beams.csv" "$run/poses.jsonl" \
  --tracking-reserve 0.15 --output "$filtered/planner"
```

Free-volume coverage is the share of reference empty 0.5 m cubes for which the map established free space. It measures spatial evidence, including areas the aircraft can see from a distance. A route proposal is a short candidate path to another viewing position. A proposal requires mapped free space along the full swept airframe envelope and reserve. The next live trial should test a sensor placement or additional near-field view that clears blind areas around the quad while preserving the same clearance requirement.

## Compare two LiDAR viewpoints

The `dual-view` option adds a second 11-row inspection sensor at `(0.32, 0, 0.14)` m in X500 model coordinates. The upper sensor sits at `(0.12, 0, 0.315)` m. The lower viewpoint sits ahead of the skids and below the rotor plane. It uses an experimental Gazebo sensor mount with no added mass model. The comparison uses the upper capture alone, then combines upper and lower evidence at shared simulation timestamps on the same flight. It uses the same self-return filter, 0.50 m airframe radius, 0.15 m tracking reserve, and 3 m proposal budget in both cases. Return evidence continues to take precedence over free evidence.

```bash
bash gazebo/run_route.sh output/gazebo/dual-view-example partitioned_inspection dual-view
```

The runner writes maps and planner logs to `upper/`, `dual/`, and `dual-forward/` inside the run folder. The forward-sector replay keeps lower beams from −90° to +90° in azimuth and from −75° to 0° in elevation. Rerun the comparison with `bash gazebo/compare_views.sh RUN_DIR WORLD`.

Both scripted flights completed and landed. The two LiDAR streams shared 187 timestamps in the original room and 192 in the partitioned room. Both comparisons used 88 qualifying airborne scans and 18 planner checkpoints per room.

| Layout | Upper only, coverage / proposals | Both full views, coverage / proposals | Upper plus forward/downward lower sector, coverage / proposals |
| --- | ---: | ---: | ---: |
| Original | 52.2% / 3 of 18 | 50.2% / 0 of 18 | 51.9% / 2 of 18 |
| Partitioned | 47.9% / 2 of 18 | 44.6% / 0 of 18 | 47.0% / 2 of 18 |

No replay labeled an occupied interior cube free. Full dual-view fusion labeled two cubes outside the room free in each run. Restricting the lower sector eliminated those errors in these captures. The full lower view added returns to reference-free voxels that the upper sensor had cleared. In the original room, spot checks against room-only ray intersections found both unexpectedly short returns and returns close to a room surface that landed in an adjacent free voxel. The mapping rule currently retains return evidence indefinitely. Test a mapper that tracks repeated and conflicting observations before adding further viewpoints or allowing the planner to command a flight. Use the existing recordings to measure whether the rule improves local clearance decisions without increasing false-free classifications.

## Replay conflicting observations

The offline conflict trial evaluates three rules for a voxel with a single LiDAR return. The baseline retains every return. Two alternatives clear a single return after three or five later scan timestamps provide free-space evidence. Two returns continue to block the voxel. A return wins over free evidence at the same timestamp. The trial also checks a minimum of three free observations before classifying any voxel as free. Every rule uses the same 15 cm tracking reserve and 3 m proposal budget.

```bash
world=partitioned_inspection
run=output/gazebo/dual-view-$world
python3 -m drone_inspection.conflict_trial "$run/upper/beams.csv" "$run/poses.jsonl" \
  --world "gazebo/worlds/$world.sdf" --output "$run/conflict-trial/upper"
```

Add `--lower-beams "$run/lower/forward_beams.csv"` or `--lower-beams "$run/lower/beams.csv"` to evaluate the two fused views. Use a separate output directory for each comparison. The summary counts false-free voxels that appeared at any scan, including transient errors. The checkpoint CSV records the start envelope and the proposed path's geometry bound. Scoring uses the room SDF after each map update and does not feed geometry into the planner.

| Capture | Baseline free volume / proposals | Three later free scans / proposals |
| --- | ---: | ---: |
| Original, upper | 52.2% / 3 of 18 | 54.2% / 3 of 18 |
| Original, upper + forward lower | 51.9% / 2 of 18 | 53.2% / 2 of 18 |
| Original, both full | 50.2% / 0 of 18 | 51.0% / 0 of 18 |
| Partitioned, upper | 47.9% / 2 of 18 | 49.8% / 3 of 18 |
| Partitioned, upper + forward lower | 47.0% / 2 of 18 | 48.9% / 3 of 18 |
| Partitioned, both full | 44.6% / 0 of 18 | 46.2% / 0 of 18 |

No rule labeled an occupied interior voxel as free during these replays. The partitioned upper and forward-sector runs each went from two to three distinct outside voxels labeled free at some point in the replay. The extra proposal in each replay had a geometry clearance bound of at least 0.25 m beyond the airframe. Five free confirmations gave the same proposal counts, and requiring at least three free observations per voxel also gave the same proposal counts. In each full dual-view replay, 17 of 18 checkpoints had a voxel inside the starting envelope that was empty in the reference geometry and had at least two LiDAR returns. This trial remains offline. The next experiment should classify those persistent returns using the raw ray directions and the simulated airframe and wall surfaces, then replay before choosing a flight configuration.

## Validate clearance corrections

The clearance replay removes likely airframe returns and rays whose two largest direction components tie. Those rays lie on the boundaries between the six depth cameras used by Gazebo's Ogre2 GPU LiDAR. On the recorded flights, the rays that cleared space beyond a wall clustered at these directions. The replay also assigns returns within 3 cm of a single non-grazing voxel face to the far side of that face and leaves a 3 cm range uncertainty band. This treatment assumes the grid-aligned test rooms. The mapper still derives free space from LiDAR observations. The room geometry is used for scoring. [Gazebo Ogre2 GPU LiDAR source](https://github.com/gazebosim/gz-rendering/blob/gz-rendering8/ogre2/src/Ogre2GpuRays.cc)

```bash
world=partitioned_inspection
run=output/gazebo/clearance-example
bash gazebo/run_route.sh "$run" "$world" multi-elevation
bash gazebo/check_clearance.sh "$run" "$world"
```

The replay tests the same 0.50 m airframe envelope and 0.15 m tracking reserve. Unknown voxels still block a route. With three later free confirmations for a single return, four saved captures and two fresh flights had zero occupied or outside voxels marked free at any point in replay. Minimum geometry clearance beyond the airframe was at least 0.199 m across the proposed paths. The two fresh flights produced 8 of 20 and 11 of 18 route proposals. A refusal during takeoff or landing can reflect real proximity to the floor or an obstacle. Other refusals came from gaps behind the sensor during the initial hover.

To test startup visibility, add `survey-start` as a fourth argument to the route launcher. This raises the first scripted hover target to 1.25 m and turns the quad in place before horizontal motion. The planner remains offline for this test. The table uses three later free confirmations to clear a single return and at least three free scans before calling a voxel free. This stricter rule prevented one transient outside-voxel error that appeared with the one-scan rule during the original-room survey.

| Startup survey | Free volume observed | Checkpoints with a proposal | Checkpoints with verified start envelope | Minimum proposal clearance beyond airframe |
| --- | ---: | ---: | ---: | ---: |
| Original room | 981/1,824 (53.8%) | 9/29 | 21/29 | 0.250 m |
| Partitioned room | 899/1,788 (50.3%) | 16/30 | 21/30 | 0.234 m |

Both survey maps had zero occupied or outside voxels classified free at any scan with this rule. The last checkpoint before leaving the startup area had a verified start envelope in both rooms. The original-room planner found no frontier within the 3 m budget at that checkpoint. The partitioned-room planner proposed a route. Late descent and early climb still produced clearance refusals. The corrected pipeline has passed offline geometry scoring in both grid-aligned rooms. Closed-loop tracking error and continuous clearance along a flown planner route remain unmeasured.

## Check the startup handoff

The scripted survey now logs a PX4 simulation timestamp at the end of the turn, before horizontal motion. The offline check replays only scans whose projection poses can fall before that timestamp. It uses the latest recorded Gazebo pose at or before the handoff and requires a scan from the previous 250 ms. The acceptance check uses the three-scan occupancy rule, the 0.65 m combined radius, and the 3 m route budget. It passes only if the map produces a candidate path, no false-free voxels appeared before the handoff, and the independently scored path leaves at least 0.15 m beyond the airframe. The candidate and decision are saved in `handoff/handoff.json`.

```bash
world=partitioned_inspection
run=output/gazebo/handoff-example
bash gazebo/run_route.sh "$run" "$world" multi-elevation survey-start
bash gazebo/check_clearance.sh "$run" "$world" handoff
```

**Clearance** is the distance between the aircraft and nearby solid geometry. The simulator model origin is our center reference. We surround it with a conservative 0.50 m sphere that contains the swept propellers and the airframe. If the center is 0.75 m from the nearest surface, the conservative airframe clearance is 0.25 m. The planner additionally requires a 0.15 m tracking reserve. It must observe the space swept by the resulting 0.65 m envelope as free along the whole candidate route. A missing observation prevents the map from establishing clearance even when the room geometry shows that the space is physically empty.

Both repeat flights completed and landed. The three-scan map established clearance at both handoffs with zero false-free classifications before handoff. The original proximity rule proposed a 1.64 m path in the original room. In the partitioned room it held because none of the reachable positions met its criterion for proximity to unknown space.

The `handoff-view` comparison ranks reachable positions by the number of new frontier voxels they could see within 5 m. A frontier is an unknown voxel next to observed free space. The visibility estimate assumes a level hover, the height of the upper sensor, and the ability to turn to face a target. It requires known free space on the sight line to the frontier. The 3 m motion budget and 0.65 m clearance envelope apply independently to every flight segment. A geometry check verifies the path and tests whether the modeled room allows a sight line to the proposed unknown free voxels.

```bash
bash gazebo/check_clearance.sh "$run" "$world" handoff-view
```

| Layout | Free voxels at handoff | Candidate distance | Minimum clearance beyond airframe | Predicted frontier voxels visible from the goal and free in the reference |
| --- | ---: | ---: | ---: | ---: |
| Original | 988/1,824 (54.2%) | 2.64 m | 0.750 m | 15 |
| Partitioned | 767/1,788 (42.9%) | 2.71 m | 0.590 m | 14 |

Both view-based handoff checks passed on the recorded data. Visibility is an estimate from the map and ideal room geometry. A fresh flight must still confirm the expected scan gain and tracking clearance. The unfiltered route reports use a different mapping rule and still contained false-free classifications. Use the corrected handoff output to evaluate planner readiness.

## Fly one planner-selected leg

```bash
run=output/gazebo/planned-leg-example
bash gazebo/run_route.sh "$run" multilevel_inspection multi-elevation planned-leg
```

After the startup turn, the runner keeps PX4 in a fixed hover while it builds a map from timestamped captures from the current flight. The planner uses the corrected three-scan occupancy rule and keeps the connector to the voxel grid and the first straight leg. It verifies the 0.65 m swept envelope from the actual departure estimate. A separate simulator guard checks room geometry and the vertical landing corridor. If clearance is unconfirmed, the runner lands from the hover. If clearance passes, PX4 follows the selected leg at a nominal 0.25 m/s, surveys the destination by turning in place, then lands.

`planner_leg.json` records the decision, commanded path, and simulation timestamps. `planner_leg_score.json` compares that path with recorded Gazebo poses and compares the corrected maps at departure and after the destination survey. `trajectory.csv` is the trajectory for ParaView. The mapper uses Gazebo poses to project LiDAR scans. It aligns the map to PX4's local position estimate after the planning hover and checks the departure connector against the map. PX4 uses its simulated navigation sensors to track the leg.

`planner_leg_coverage.svg` shows the final map by altitude and overlays voxels crossed by the vehicle center during the leg. `planner_leg_voxels.csv` gives the center and final state of each in-room voxel, its free and return scan counts, and whether the vehicle crossed it. A free scan is counted once per voxel even when multiple rays cross it. The summary counts additional free observations of confirmed reference voxels separately from unique coverage. Coverage uses all modeled free voxels as the denominator, including occluded areas. The summary's scan-to-leg-start interval includes map processing, planning, and departure alignment in simulation time. The start timestamp marks the beginning of the setpoint sequence.

The original-room trial in `output/gazebo/planned-leg-original` flew 0.531 m of commanded path and landed. Across 183 flight-leg poses, with gaps of at most 20 ms, the maximum cross-track error was 0.118 m and the arrival error was 0.144 m. The minimum sampled gap beyond the 0.50 m aircraft envelope was 0.701 m. The run passed the 0.15 m tracking and clearance criteria.

The leg and destination survey confirmed 2 new free voxels and removed the free classification from 57 previously confirmed voxels after LiDAR returns conflicted with earlier evidence. Confirmed free volume fell from 946 to 891 of 1,824 reference voxels. Each voxel is 0.125 m³. Zero occupied or outside voxels were classified as free through the destination survey.

### Correct LiDAR projection and scan selection

Gazebo Rendering 8.3 implements GPU LiDAR with six cubemap depth views. The inspection sensor samples 128 × 128 depth textures. The mapper now projects each range along the center of the sampled pixel. At the original flight's steady hover, the median absolute range residual against the known room decreased from 3.4 mm to 0.7 mm. Some erroneous returns clustered during rapid turns even after the pixel correction, so this trial uses scans with attitude changes below 15°/s over the previous 100 ms. It commands holds of 6 simulation seconds at each survey heading to provide scans after the turn settles. [Gazebo Rendering 8.3 LiDAR implementation](https://github.com/gazebosim/gz-rendering/blob/gz-rendering8_8.3.0/ogre2/src/Ogre2GpuRays.cc#L658-L836)

With the pixel correction alone, one occupied voxel was briefly classified as free in a saved flight. The revised mapper requires free-space rays to cross at least 8 cm inside a voxel's faces. It still requires at least three free scans and treats new conflicting returns as blocking. The room geometry is used for evaluation and the simulator's independent flight guard.

On the same original recording, the revised mapper classified 1,198 reference voxels as free at departure and 1,205 after the destination survey. It added 10 free voxels and withdrew 3 classifications. The original leg and two archived scripted survey flights had zero occupied or outside voxels marked free in the corrected replays. The archived handoff timestamps predated the new steady survey holds and failed the existing 250 ms scan-age check.

The first fresh flight with the mapping corrections flew a 2.53 m leg and gained 44 net free voxels with zero false-free classifications. Its minimum sampled airframe clearance was 0.736 m. Its 0.160 m maximum path error exceeded the 0.15 m reserve. The departure transform was then moved to the end of the planning hover to reduce the effect of PX4 estimator drift on the commanded path.

The repeat in `output/gazebo/planned-leg-mapping-aligned` passed. PX4 flew a 2.58 m leg and landed, with 0.667 m minimum sampled airframe clearance, 0.084 m maximum path error, and 0.064 m arrival error. The map confirmed 42 new free voxels and withdrew 26 classifications, gaining 16 net free voxels (2.0 m³). Confirmed free volume increased from 66.4% to 67.3%. Zero occupied or outside voxels were classified free through the destination survey. Most returns behind the remaining withdrawals came from the nearly horizontal LiDAR row near the top of the floor platform. The map conservatively withdrew conflicting classifications.

The partitioned-room repeat in `output/gazebo/planned-leg-mapping-partitioned` passed with a 2.56 m commanded leg, 0.543 m minimum sampled airframe clearance, and 0.095 m maximum path error. From the latest scan used at handoff to the start of the leg setpoint sequence, 6.80 simulation seconds elapsed. Confirmed free volume increased from 961 to 1,031 of 1,788 free voxels (53.7% to 57.7%). The map gained 75 classifications and withdrew 5, with zero false-free voxels. All 420 free voxels east of the divider and within its north-south span remained unknown. The vehicle center crossed six voxels during the leg. LiDAR had confirmed 1,025 other free voxels by the end of the survey.

An offline handoff check at the end of each destination survey produced a candidate for a second leg. In the partitioned room the candidate turned east before continuing north, with at least 0.250 m geometry clearance beyond the airframe along the full candidate. Its first straight leg had a clear landing corridor and at least 0.505 m geometry clearance beyond the airframe. The final candidate waypoint had a reference-verified view of 13 previously unknown free voxels. These second routes were evaluated in replay. To reproduce the partitioned handoff, use the completed run's `scan_end_ns` converted to milliseconds.

```bash
run=output/gazebo/planned-leg-mapping-partitioned
python3 -m drone_inspection.conflict_trial "$run/beams.csv" "$run/poses.jsonl" \
  --world gazebo/worlds/partitioned_inspection.sdf --grid-faces --free-margin 0.08 \
  --handoff-ms 74596 --look-ahead --output "$run/destination-handoff"
```

To apply the mapping corrections to an existing capture and evaluate against the room, use a separate output directory.

```bash
world=multilevel_inspection
run=output/gazebo/planned-leg-original
check="$run/steady-pixel-replay"
python3 -m drone_inspection.replay "$run/poses.jsonl" "$run/scans.jsonl" \
  --require-multielevation --filter-self-returns --omit-diagonal-channels \
  --ogre2-pixel-centers --steady-poses --output "$check/beams.csv"
python3 -m drone_inspection.conflict_trial "$check/beams.csv" "$run/poses.jsonl" \
  --world "gazebo/worlds/$world.sdf" --grid-faces --free-margin 0.08 --output "$check"
```

## Fly two planner-selected legs in one sortie

```bash
run=output/gazebo/planned-sortie-example
bash gazebo/run_route.sh "$run" partitioned_inspection multi-elevation planned-sortie
```

The quad holds at the first destination while a separate process updates the LiDAR map through the end of the destination survey. The process carries the accumulated voxel evidence and capture offsets between legs. It keeps enough recent pose history to pair new scans with poses and filter fast turns across a handoff. Each leg must pass the swept-envelope, geometry, and landing-corridor checks before motion. The runner checks the remaining segment after the short move onto the grid and uses recent Gazebo pose samples to align the commanded world positions with PX4's local estimates during motion. The sortie ends with a landing after two legs or after a held decision.

The first two attempts entered PX4's failsafe during the second planning hover. The ULogs showed loss of the Offboard control signal. Battery charge stayed above its warning threshold. Running map replay in a separate process keeps the setpoint loop independent of the map computation. The new mode uses a run-local PX4 working directory and a 300 s simulated battery discharge interval. PX4's failsafes remain active. [PX4 simulation failsafes](https://docs.px4.io/v1.17/en/simulation/failsafes)

`planner_sortie_score.json` checks that the second plan used a scan taken after arrival on the first leg. It also compares each incremental handoff's free and blocked voxel sets and accepted scan count with a full replay. `legs/01` and `legs/02` each contain the candidate route, the portion sent to PX4, and the post-survey coverage map. Each `handoff_beams.csv` contains the projected rays added at that handoff. The raw captures and ParaView trajectory cover the full sortie.

The successful run is in `output/gazebo/planned-sortie-partitioned-live`. It flew north on the first leg and east on the second, then landed and disarmed. Minimum sampled clearance beyond the airframe was 0.556 m and 0.541 m. Maximum path error was 0.041 m and 0.043 m, within the 0.15 m reserve. Neither map classified an occupied or outside voxel as free.

Confirmed free volume increased from 967 to 1,099 of 1,788 reference voxels from the first departure to the final survey. The first leg and survey gained 64 net voxels. The second planning hover added 55 net voxels at the first destination, and the second leg and survey added another 13. The second planner handoff used 224 scans, including a scan 17.904 simulation seconds after the first leg ended. Scan-to-setpoint time grew from 5.99 to 14.70 simulation seconds as the mapper replayed more of the capture. The second candidate included a descent after the east and north segments. This trial flew through the first east segment of that candidate.

### Reuse evidence at the second handoff

On the same saved flight, the incremental update reused 67 accepted scans and processed 157 new accepted scans for the second handoff. A full replay processed all 224 accepted scans. Both gave identical free and blocked voxel sets and identical route waypoints. In one sequential benchmark, the second update and plan took 16.5 s of wall time with reuse and 26.5 s with a full replay. Simulation time during flight depends on Gazebo's execution speed.

The first live incremental attempt landed when PX4 and Gazebo pose timestamps could not be matched briefly during the leg. The controller now holds the last setpoint and pauses path progress during short pose gaps. It resumes with a fresh match and lands if it cannot recover within one wall-clock second.

The repeat in `output/gazebo/planned-sortie-partitioned-incremental-repeat` completed both legs and landed. It reused 70 accepted scans and processed 141 new accepted scans at the second handoff. Both live maps matched the full replay. The second scan-to-setpoint interval was 8.29 simulation seconds, compared with 14.70 s in the earlier sortie, which followed a different path. The second leg maintained 0.285 m of sampled airframe clearance with 0.022 m maximum path error. Confirmed free volume rose from 966 to 1,116 of 1,788 reference voxels with zero occupied or outside voxels marked free.

## Fly a planner-selected altitude change

```bash
run=output/gazebo/planned-vertical-example
bash gazebo/run_route.sh "$run" partitioned_inspection multi-elevation planned-vertical
```

The first leg uses the standard frontier planner. The second handoff searches only higher and lower viewpoints in the current grid column. It still needs a new estimated view of unknown space and a fully observed 0.65 m swept envelope. The planner selects the direction and altitude from the current LiDAR map. PX4 flies the short connector onto the voxel grid before starting the vertical segment.

The second leg report records the first changing setpoint in the vertical ramp and the first Gazebo pose showing at least 2 cm of motion in the commanded direction for at least 0.15 simulation seconds. The difference estimates setpoint-to-motion delay, including the slow ramp and the measurement threshold. The command timestamp uses the latest PX4 simulation time available at transmission. The report also gives the sampled altitude change, clearance, tracking error, and newly confirmed free voxels by altitude layer.

The `output/gazebo/planned-vertical-partitioned` flight passed both legs and landed. The planner selected a climb from the 1.25 m grid level to 1.75 m after a northbound first leg. Gazebo measured a 0.488 m climb from the first changing vertical setpoint to the settled pose. Sustained motion began 0.544 simulation seconds after that setpoint. Maximum path error across the second leg was 0.031 m. Minimum sampled clearance beyond the airframe was 0.329 m during the leg and 0.274 m during the destination survey. Both met the 0.15 m reserve.

The second leg and destination survey gained 55 net confirmed free voxels (6.875 m³), raising coverage from 1,039 to 1,094 of 1,788 reference free voxels. Of the 57 newly confirmed voxels, 52 were in the bottom meter of the room. The planner predicted one new frontier within its look-ahead model. The measured gain includes all accepted LiDAR rays during the leg and survey. No occupied or outside voxel was classified as free, and both live maps matched the full replay.

## Render a flight video

The stage 2 video is saved at `output/stage2-video/stage-2-gazebo-replay.mp4`. It condenses two recorded sorties and shows the planned and measured paths in the partitioned room, the altitude traces, and the free-volume checkpoints. The source runs are `planned-sortie-partitioned-incremental-repeat` and `planned-vertical-partitioned`. It is a rendered replay of the saved simulator poses.

For a view of the aircraft and room, Gazebo's GUI has a **Video Recorder** plugin. The route runner prints a command to attach the GUI from a second Ubuntu terminal. For a recording that starts before takeoff, launch the world with the GUI and start recording before issuing flight commands. A fixed room view shows the altitude change and clearance around the platform. [Gazebo Video Recorder](https://gazebosim.org/api/sim/8/videorecorder.html)

The [ParaView walkthrough](paraview.md) shows how to open and color the flight path. For an animation of the growing map, a later export can write cumulative voxel states and vehicle pose on the same simulation clock as a VTK time series. ParaView can play the series and export video or numbered frames with **File → Save Animation**. [ParaView time series](https://docs.paraview.org/en/latest/UsersGuide/dataIngestion.html) · [ParaView animation export](https://docs.paraview.org/en/latest/UsersGuide/savingResults.html)

## Replay with pose drift

Stage 3 begins with the completed altitude-change sortie. Reuse its projected LiDAR ranges and inject a linear eastward offset, yaw error, or both into the estimated poses. The ramp starts at the first planner handoff and reaches the requested values at the end of the second survey. Rotate the sensor origin and beam endpoints about the recorded vehicle center so heading drift preserves range. The planner uses the shifted pose and distorted map. Room geometry independently scores the map and the estimated physical clearance of the first executable segment. This clearance estimate freezes the translation error at handoff. The replay issues no flight commands.

```bash
python3 -m drone_inspection.pose_error_trial output/gazebo/planned-vertical-partitioned \
  --world gazebo/worlds/partitioned_inspection.sdf --east-m 0.25 --yaw-deg 5 \
  --output output/gazebo/pose-error-vertical/east-25cm-yaw-5deg.json
```

| Drift by final survey | Confirmed free volume | Occupied voxels ever marked free | Outside voxels ever marked free | Second target altitude |
| --- | ---: | ---: | ---: | ---: |
| None | 61.2% | 0 | 0 | 1.75 m |
| 0.10 m east | 56.0% | 0 | 0 | 1.75 m |
| 3° yaw | 53.5% | 0 | 1 | 1.75 m |
| 0.25 m east and 5° yaw | 52.6% | 0 | 2 | 2.25 m |
| 0.50 m east and 10° yaw | 48.6% | 1 | 9 | 2.25 m |
| 15° yaw | 48.2% | 2 | 12 | 0.75 m |

All six second handoffs produced a candidate whose first segment retained at least 0.25 m of modeled clearance beyond the airframe. The map still lost coverage, and the larger drift cases changed the altitude decision or briefly labeled solid space as free. The test isolates pose-projection error on one capture. Estimator error and closed-loop response need separate evaluation.

## Replay with the recorded PX4 estimate

```bash
python3 -m drone_inspection.px4_pose_trial output/gazebo/planned-vertical-partitioned \
  --world gazebo/worlds/partitioned_inspection.sdf --output output/gazebo/px4-pose-vertical
```

The replay reads `vehicle_local_position` and `vehicle_attitude` from the ULog with `pyulog`. It converts PX4's north/east/down world and forward/right/down body axes to the Gazebo conventions. A two-second interval near the start of the startup survey supplies a single translation to align the local origins. The replay retains the estimator's time-varying errors and uses the estimated attitude for the scan filter. Room geometry and the remaining Gazebo poses provide the scoring reference. This capture used simulated GNSS in PX4.

Across 8,727 matched pose samples from the first handoff through the final survey, the estimate had 0.031 m position RMSE and 4.50° heading RMSE. On the 351 airborne scans both projections accepted, confirmed free volume fell from 1,094 to 670 of 1,788 voxels (61.2% to 37.5%). The estimate-based map marked five occupied voxels and one outside voxel as free at some point. The first handoff still proposed a route. The second held because one modeled free voxel in the starting clearance envelope was marked blocked. The full estimator replay reached the same decision. Check which attitude errors move returns across voxel boundaries before using an estimated map to command a flight.

### Register LiDAR returns to indoor surfaces

Replacing only one Gazebo pose component at a time showed that the PX4 position error and heading error matter differently. Position error alone reproduced the blocked handoff. The blocking returns came from near the overhead beam's edge, where modest projection errors assigned returns to the free voxel below and beside the beam. Applying only PX4 tilt to the Gazebo pose retained 1,089 confirmed free voxels of the 1,094 in the reference replay. Applying only PX4 heading produced 12 transient false-free voxels. A constant opening heading correction removed those false-free claims in a separate replay using the full pose estimate, but the second handoff still held.

The LiDAR registration estimates yaw from the dominant directions of straight returns. It then uses locally flat patches with support across both scan rows and columns to estimate small translations to the nearest 0.50 m grid faces. This assumes an approximately aligned initial pose and axis-aligned room surfaces on the voxel grid. No room SDF is used to fit the correction. The SDF independently scores the corrected map and route. The three-scan occupancy rule and the 0.65 m swept envelope still apply.

```bash
python3 -m drone_inspection.px4_pose_trial output/gazebo/planned-vertical-partitioned \
  --world gazebo/worlds/partitioned_inspection.sdf --component lidar-registration \
  --output output/gazebo/lidar-registration-vertical
```

The climb recording recovered from 670 to 937 confirmed free voxels on 351 matched scans (37.5% to 52.4%). The independent horizontal recording in the same room confirmed 915 free voxels on 365 matched scans (51.2%). Both replays produced second-leg candidates and had zero occupied or outside voxels ever marked free. The climb recording's corrected planner proposed a descent to 0.75 m, with 0.251 m clearance beyond the airframe under the fixed-offset scoring model. The horizontal recording's second proposal retained 0.290 m. These estimates used the recorded PX4 pose as a prior. Neither proposal was flown.

### Advance horizontal position without continuous GPS updates

The `lidar-horizontal` replay seeds east and north from the first airborne estimate, then propagates horizontal position using the previous LiDAR fix. It still uses recorded PX4 attitude and altitude. With grid-face alignment alone, the estimate can fit a surface to a neighboring grid plane and remain offset by one 0.50 m voxel. A route proposal remains possible even after the map shifts relative to the room. Compare against actual scan geometry across frames or add a GPS-independent motion prediction before relying on this estimate for flight. The PX4 external odometry interface provides a path to fuse a validated local pose with the onboard estimator. [PX4 estimator documentation](https://docs.px4.io/v1.17/en/advanced_config/tuning_the_ecl_ekf)

Both saved flights reproduced this ambiguity. At the second handoff the climb and horizontal replays were about 0.50 m south of the reference position. They classified 7 and 9 occupied voxels as free at some point, respectively. Neither replay is accepted for flight. Run the experiment with `--component lidar-horizontal` and use a separate output directory from the prior-based registration.

### Match LiDAR surfaces across scans

```bash
python3 -m drone_inspection.px4_pose_trial output/gazebo/planned-vertical-partitioned \
  --world gazebo/worlds/partitioned_inspection.sdf --component lidar-plane-tracking \
  --output output/gazebo/lidar-planes-verified-vertical
```

This replay aligns scan heading to the dominant indoor axes, then matches flat returns to planes observed earlier in the flight. It uses an opening position seed, recorded PX4 attitude and altitude, and a motion bound based on the low-speed trial. Later horizontal fixes come from LiDAR. Equally supported offsets that differ by more than 0.18 m are ambiguous. The estimator omits a map update when either horizontal axis lacks a fix from the last 250 ms. It can use prior observed planes to reacquire a fix after the scan filter rejects a survey turn. The room SDF is reserved for scoring.

| Recording | Confirmed free volume | Horizontal error at second handoff | Maximum error over scored fixes | Modeled second-leg clearance |
| --- | ---: | ---: | ---: | ---: |
| Climb | 939/1,788 (52.5%) | 0.035 m | 0.064 m | 0.249 m |
| Horizontal | 956/1,788 (53.5%) | 0.052 m | 0.079 m | 0.276 m |

Both recordings produced second-leg candidates with zero occupied or outside voxels ever marked free. Each had a 2.4 s maximum gap between accepted horizontal fixes. These are offline results in one layout with recorded PX4 attitude and altitude from GPS-aided flights. The next experiment should verify that a GPS-free motion estimate can cover the gaps before using LiDAR fixes as external odometry in a GPS-disabled flight.

### Predict horizontal motion between LiDAR fixes

Export `horizontal_fixes.csv` by running the plane-tracking replay above. Then compare predictions through the recorded gaps and a controlled dropout while the quad is moving.

```bash
run=output/gazebo/planned-vertical-partitioned
fixes=output/gazebo/lidar-planes-verified-vertical/lidar-plane-tracking/horizontal_fixes.csv
python3 -m drone_inspection.lidar_gap_trial "$run" "$fixes" --output output/gazebo/lidar-gap-vertical/report.json
python3 -m drone_inspection.lidar_gap_trial "$run" "$fixes" --moving-dropout \
  --output output/gazebo/lidar-gap-vertical/moving-dropout.json
```

At the start of each gap, the replay seeds from the last LiDAR position. It compares holding that position, extrapolating a velocity fit to recent consecutive LiDAR fixes, and integrating the logged accelerometer and gyro from that LiDAR position and velocity. The inertial prediction uses the recorded PX4 attitude at the start of each gap. After that, it propagates attitude using the gyro and uses no GPS-aided horizontal position or velocity inside the gap. The logged attitude seed still comes from a GPS-aided flight. Gazebo position is used for scoring. The next LiDAR fix only bounds the evaluation interval. The JSON reports each gap and the companion CSV gives timestamped predictions and errors.

| Recording and gap type | Longest gap | Worst error holding position | Worst error at constant velocity | Worst IMU prediction error |
| --- | ---: | ---: | ---: | ---: |
| Climb, 13 recorded gaps | 2.4 s | 9.0 cm | 15.2 cm | 8.6 cm |
| Horizontal, 11 recorded gaps | 2.4 s | 11.0 cm | 10.7 cm | 13.5 cm |
| Climb recording, 12 fixes withheld during travel | 2.6 s | 62.6 cm | 4.1 cm | 7.1 cm |
| Horizontal recording, 12 fixes withheld during travel | 2.6 s | 66.8 cm | 12.8 cm | 13.5 cm |

All IMU predictions in these four tests stayed below the 0.15 m comparison threshold. The threshold compares estimation error to the earlier flight tracking reserve. Combined estimation and tracking error still needs live validation. The IMU improved RMSE for both sets of recorded gaps. Constant velocity performed better on the two controlled dropouts, which were centered on straight travel at steady speed.

### Hold position through an external odometry dropout

Run from the project root in Ubuntu with the same PX4 and Gazebo installation. Choose a new output directory for each attempt.

```bash
bash gazebo/run_route.sh output/gazebo/gps-denied-hover-trial \
  partitioned_inspection horizontal gps-denied-hover 2.4
```

The launcher uses a fresh PX4 working directory and disables GPS aiding in EKF2. The hover driver forwards Gazebo's known position over MAVLink `ODOMETRY` in local north-east-down coordinates. PX4 fuses horizontal position and uses the external source for its height reference. The driver waits for two seconds within 0.15 m of the hover target, withholds position updates for 2.4 simulation seconds, and keeps sending the same position setpoint. After resuming the feed and holding for three seconds, it commands a landing. [PX4 estimator documentation](https://docs.px4.io/v1.17/en/advanced_config/tuning_the_ecl_ekf)

The scorer checks the PX4 ULog for GPS fusion, external position updates, estimate validity, and evidence of landing. It compares PX4's position against synchronized Gazebo poses. Physical drift measures how far the quad moves from its position at the start of the gap. Clearance measures the smallest sampled distance from the modeled airframe boundary to a room surface or obstacle during the gap and recovery. The criteria use the existing 0.15 m reserve for estimate error, drift, and clearance. Open `hover_report.json` for the results and `flight.ulg` for the estimator log.

The `output/gazebo/gps-denied-hover-2p4-settled` run passed. One in-flight packet arrived 4 ms after the feed stopped. PX4 then went 2.4 simulation seconds between external position updates and reported valid horizontal and vertical position in all 299 logged samples during the gap. The largest 3D position error against Gazebo during the gap was 3.7 cm. Across the gap and recovery, the quad moved at most 8.3 cm horizontally and 3.4 cm vertically from its starting position. Minimum sampled clearance was 0.689 m. PX4 accepted new position updates and disarmed after the commanded landing.

### Hover on live LiDAR odometry

```bash
bash gazebo/run_route.sh output/gazebo/lidar-hover-trial \
  partitioned_inspection multi-elevation lidar-hover 2.4
```

The live estimator projects 15 Hz multi-elevation LiDAR scans using PX4's IMU-based attitude. The quad starts in a corner facing two nearby walls. The estimator uses the first accepted scan as its local origin and estimates displacement by matching the two walls and tracking the ceiling. It withholds updates when the scan and attitude timestamps are too far apart or surface evidence is missing. PX4 receives the position through MAVLink `ODOMETRY` and uses its onboard IMU to propagate the estimate through the commanded dropout. Gazebo's recorded pose and room geometry are used after the flight to score position error and clearance. [PX4 external position interface](https://docs.px4.io/v1.17/en/ros/external_position_estimation)

This trial assumes a flat, continuously visible ceiling and two nearby walls aligned with the room axes. The first sensor-fed flight faced away from the corner and misidentified a wall reference during climb. The current configuration faces the corner and checks the orientation of neighboring returns to reject apparent wall patches on the floor or ceiling. It keeps the nearer wall on each axis as a fixed reference. Qualifying a moving route will require maintaining or replacing those references as walls enter and leave the field of view.

The `output/gazebo/lidar-hover-planar` run passed. From climb through recovery, 224 matched LiDAR fixes had 1.1 cm 3D RMSE and 3.0 cm maximum 3D error. PX4 received no new position updates for 2.412 simulation seconds and kept its local position valid in all 297 scored samples during the gap. The largest 3D position error during the gap was 4.6 cm. The quad moved at most 9.5 cm from its pre-gap position through recovery, with 0.683 m of minimum sampled airframe clearance. PX4 resumed position fusion, landed on command, and disarmed.

### Fly one horizontal leg on live LiDAR odometry

```bash
bash gazebo/run_route.sh output/gazebo/lidar-leg-trial \
  partitioned_inspection multi-elevation lidar-leg
```

After the same 1.25 m commanded climb and hover, the quad holds its heading and follows a scripted 0.75 m leg north over six simulation seconds. This moves the vehicle away from the south wall while keeping the west wall and ceiling in view. It holds at the endpoint and lands on command. The external position feed continues throughout the leg.

The scorer uses Gazebo poses after the flight to compare the LiDAR and PX4 estimates to the true position. It measures distance to the commanded 3D segment from departure through settling and measures final error at the commanded endpoint. Minimum sampled airframe clearance subtracts the 0.50 m envelope radius from the nearest modeled room surface or obstacle. The report requires valid PX4 local position, external position fusion, errors within 0.15 m, at least 0.15 m of clearance during the leg, and a confirmed landing. See `leg_report.json`.

The `output/gazebo/lidar-leg-north` run passed. The quad moved 0.768 m north, stayed within 0.044 m of the commanded segment, and settled 0.023 m from the endpoint. Minimum sampled airframe clearance was 0.697 m during travel and settling. The largest 3D errors were 0.015 m across 120 LiDAR fixes and 0.026 m across 1,005 PX4 position samples. All PX4 position samples were valid, and the longest interval between received odometry updates was 0.132 simulation seconds. The trial retained the corner references at fixed heading. The next test should turn far enough to remove a reference wall from view and score continuity or reacquisition before handing a route to the planner.

### Fly a climbing diagonal on live LiDAR odometry

```bash
bash gazebo/run_route.sh output/gazebo/lidar-3d-leg-trial \
  partitioned_inspection multi-elevation lidar-3d-leg
```

The quad first settles near the commanded 1.25 m hover height. Over the next six simulation seconds it commands 0.75 m north, 0.50 m east, and 0.45 m up together along one segment. It holds its heading toward the same corner through travel and settling, then lands. The same position and clearance gates apply to the longer diagonal in three dimensions. The report records displacement on each axis and scores the full 3D segment against the flight recorded by Gazebo. The previous hover test covers a planned interruption of odometry. This flight keeps the sensor feed active while changing all three coordinates.

The `output/gazebo/lidar-3d-leg-first` run passed. The quad moved 0.735 m north, 0.521 m east, and 0.494 m up from departure to settling. It stayed within 0.055 m of the commanded 3D segment and settled 0.024 m from the intended endpoint. Minimum sampled clearance was 0.681 m. Across 120 LiDAR fixes and 999 PX4 local position samples, the largest errors were 0.018 m and 0.022 m respectively. PX4 fused the external position throughout, reported zero invalid position samples, and landed and disarmed on command.

### Recover wall tracking during a turn

```bash
bash gazebo/run_route.sh output/gazebo/lidar-turn-trial \
  partitioned_inspection multi-elevation lidar-turn
```

At the end of the climbing diagonal, PX4 holds the same position setpoint and commands a 135° turn over five simulation seconds, followed by a five-second return and a two-second hold. The wall tracker records which axes have a new match on each processed scan. The driver accepts up to 2.5 simulation seconds without a fresh odometry estimate during the turn. It requests a landing if tracking is lost or if its reported position moves more than 0.30 m from the setpoint. The offline scorer requires a wall matching gap of at least 0.40 s to demonstrate that reacquisition was exercised, valid local position, renewed matches on both axes, and error, excursion, and clearance within the existing trial limits.

The `output/gazebo/lidar-turn-135` run passed. PX4 recorded a 134.5° heading change and returned within 1.0° of the starting heading. Each horizontal axis went up to 0.468 simulation seconds between wall matches. The longest gap between received odometry updates was also 0.468 s. Both matches returned, and all 1,497 local position samples remained valid during the turn. The worst PX4 position error was 0.035 m, the quad moved at most 0.053 m from its pre-turn position, and the minimum sampled airframe clearance during the turn was 0.811 m. See `leg_report.json` and `turn_scans.json`.

The turn used the starting corner's wall references when they became available again.

### Build a map from the GPS-free flight

```bash
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-turn-135 \
  --world gazebo/worlds/partitioned_inspection.sdf \
  --output output/gazebo/gps-free-map-replay
```

The replay uses the LiDAR and the GPS-free position and attitude PX4 logged during flight. It places the local origin at the configured launch coordinates, by default east 1.25 m, north 1.25 m, up 0 m on the room grid. It compares direct PX4 attitude with a LiDAR wall-heading correction, using the same scans on both sides. The map requires three free observations and applies the established return-conflict rule. It gives the planner the map and estimated position immediately before and after the turn. Gazebo model poses and the room SDF are loaded afterward to score each map and build a reference map from the same recorded scans. No route is executed by this replay.

Each 0.50 m voxel represents 0.125 m³. Confirmed free volume counts only voxels with enough free evidence. The reference has 1,788 free voxels, including areas outside the observed part of the room. An unknown voxel inside the starting envelope means the scans could not establish clearance there. The planner requires all cells in the 0.65 m envelope around the vehicle center to be confirmed free before proposing motion. The 0.65 m includes the 0.50 m airframe bound and the 0.15 m tracking reserve.

The optional `--include-turn-scans` variant replaces the steady-attitude filter with a requirement that the same scan produce a LiDAR wall heading. Use a separate output directory to compare it with the default. Each variant saves `report.json`, the classified voxel counts, and a map by altitude for each pose source.

| Map after the turn | Scans | Confirmed free voxels | Occupied / outside voxels ever marked free | Unknown voxels in starting envelope | First-leg check |
| --- | ---: | ---: | ---: | ---: | --- |
| LiDAR heading correction, steady scans | 78 | 361 | 0 / 0 | 6 | Held |
| PX4 attitude, including turn scans | 122 | 480 | 1 / 1 | 0 | Failed |
| LiDAR heading correction, including turn scans | 122 | 519 | 0 / 0 | 0 | Passed |
| Gazebo pose reference, same turn scans | 122 | 684 | 0 / 0 | 0 | Passed |

Before the turn, the heading-corrected map confirmed 364 voxels and held because six cells around the vehicle were still unknown. Once the replay included the turning scans, the heading-corrected map confirmed all six and proposed a 0.752 m first leg. The modeled clearance beyond the airframe along that leg was 0.761 m after applying the position error measured at handoff as a fixed offset. The landing-column check passed. The full proposal also includes a later descent, but the clearance and landing checks here apply only to its first leg. The replay confirmed 64.9 m³, or 29.0% of the room's reference free volume. No motion was commanded.

### Add a lower survey viewpoint

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-trial \
  partitioned_inspection multi-elevation lidar-survey
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-trial \
  --world gazebo/worlds/partitioned_inspection.sdf \
  --output output/gazebo/lidar-survey-map-trial --include-turn-scans
```

The scripted coverage flight repeats the climbing diagonal and the first survey turn. It then commands a 0.75 m descent and a 0.35 m move north and east, followed by a turn in the opposite direction. The lower and laterally offset viewpoint changes what the LiDAR sees around obstacles while preserving the launch corner as the position reference. The replay scores the cumulative map at the end of each survey using the same free-evidence and clearance rules as the one-height baseline.

In the completed flight, coverage rose from 537 voxels after the upper survey to 671 after the lower one, a net gain of 134 voxels on the same flight. The final map confirmed 83.875 m³ of the 223.5 m³ modeled free volume, or 37.5%. This is 152 additional voxels compared with the earlier single-survey baseline of 519. No occupied or out-of-room voxel was ever marked free in the heading-corrected map. The Gazebo-pose comparison using the same scans confirmed 885 voxels.

The upper checkpoint's proposed first leg passed the offline checks with 0.763 m of modeled clearance beyond the airframe. At the lower checkpoint, five floor-layer voxels inside the estimated starting envelope were classified as blocked, and the planner held. With the same scans and Gazebo poses, those five voxels did not block the starting envelope. Gazebo measured at least 0.451 m of clearance during the descent and 0.434 m during the lower turn. The flight stayed within its physical clearance limit, while the map still lacked sufficient clearance evidence to start another leg from the lower viewpoint.

The first attempt landed early after a gap in Offboard commands. The completed retry used a 900 s simulated battery discharge interval instead of 300 s. PX4's flight log identified missing Offboard commands on the first attempt, and the battery log showed no low-charge flag. The retry retained the PX4 failsafes. The successful flight and mapping reports are under `output/gazebo/lidar-survey-extended-battery` and `output/gazebo/gps-free-map-two-heights`.

### Align measured planes to the voxel grid

```bash
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-extended-battery \
  --world gazebo/worlds/partitioned_inspection.sdf \
  --output output/gazebo/gps-free-map-two-heights-grid --include-turn-scans --register-grid \
  --reuse-beams output/gazebo/gps-free-map-two-heights
```

On the descent, many floor returns projected 2–3 cm above the floor. Some were assigned to the bottom free layer and blocked the lower checkpoint. The replay now has an optional registration pass that estimates small axis translations from planar LiDAR returns after applying heading correction. It assumes the room's dominant planar surfaces align with the 0.50 m grid. On each axis, it applies a shift only if supported planes lie within 0.06 m of grid faces and their inferred offsets agree within 0.025 m. It shifts every ray origin and endpoint together. The three-scan evidence rule and the 0.65 m clearance envelope remain in effect. Room geometry and Gazebo model poses are used for scoring.

| Recorded flight | Heading correction | Heading and grid alignment | Gazebo poses, same scans |
| --- | ---: | ---: | ---: |
| One-height survey | 519 | 643 | 684 |
| Two-height survey | 671 | 834 | 885 |

Both registered replays reported zero occupied or out-of-room voxels ever marked free. The two-height replay confirmed 104.25 m³, or 46.6% of the 223.5 m³ modeled free volume. At the lower checkpoint all five previously blocked envelope voxels were confirmed free. The proposed first leg was 0.775 m long with a 0.237 m modeled clearance bound beyond the airframe and a clear landing column. The grid correction and the proposal were evaluated offline on two flights in the same grid-aligned room. Further coverage requires collecting scans from new viewpoints, especially behind the partition and other obstructions.

### Survey from north of the partition

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-north-trial \
  partitioned_inspection multi-elevation lidar-survey-north
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-north-trial \
  --world gazebo/worlds/partitioned_inspection.sdf \
  --output output/gazebo/gps-free-map-north-trial --include-turn-scans --register-grid \
  --east-sector-start 6.5
```

After the two-height survey, the quad follows a scripted 3.2 m leg north at the lower survey height. It stays west of the platform and flies north of the partition's end. A survey turn from this third viewpoint takes scans toward the far side of the partition. The replay reports cumulative coverage after each survey and counts confirmed free voxels east of the partition's 6.5 m face. It uses the earlier three-scan confirmation rule and grid registration.

In `output/gazebo/lidar-survey-north-coverage`, PX4 maintained valid local position throughout the northbound leg and northern survey and landed and disarmed. Gazebo measured minimum airframe clearance of 0.435 m on the northbound leg and 0.434 m during the turn.

| Checkpoint on the same flight | Confirmed free voxels | Confirmed east of the partition |
| --- | ---: | ---: |
| Upper survey | 639 / 1,788 | 19 / 672 |
| Lower survey | 838 / 1,788 | 46 / 672 |
| Northern survey | 1,012 / 1,788 | 91 / 672 |

The northbound leg and survey added 174 confirmed voxels, and the full replay confirmed 126.5 m³, or 56.6% of modeled free volume. It recorded zero occupied or outside voxels ever marked free. The Gazebo-pose comparison on the same scans confirmed 1,055 voxels. The first proposed leg from the northern viewpoint was 1.316 m long, with 0.237 m of modeled clearance beyond the airframe and a clear landing column. These are offline proposal checks. The northbound flight and its survey turn followed scripted setpoints.

### Add an eastward view of the partition

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-east-trial \
  partitioned_inspection multi-elevation lidar-survey-east
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-east-trial \
  --world gazebo/worlds/partitioned_inspection.sdf \
  --output output/gazebo/gps-free-map-east-trial --include-turn-scans --register-grid \
  --east-sector-start 6.5
```

After the northern survey, the scripted leg commands 3.3 m east and 0.55 m north. The new survey point is on the north side of the partition, at about 0.95 m altitude. Moving closer to the opening lets the LiDAR see farther past the partition's end. The fourth survey commands a 105° turn and return. An earlier 135° attempt reached the same point but landed after losing the east-axis wall match during the turn. The shorter turn uses the same odometry timeout. The replay uses the same grid alignment, three-scan confirmation rule, and clearance envelope as the northern survey.

| Checkpoint on the completed flight | Confirmed free voxels | Confirmed east of the partition |
| --- | ---: | ---: |
| Upper survey | 643 / 1,788 | 16 / 672 |
| Lower survey | 789 / 1,788 | 40 / 672 |
| Northern survey | 961 / 1,788 | 83 / 672 |
| Eastward survey | 1,161 / 1,788 | 254 / 672 |

The eastward leg and turn added 200 confirmed voxels on this flight. The final map confirmed 145.125 m³ (64.9% of modeled free volume), with zero occupied or out-of-room voxels ever marked free. The Gazebo-pose comparison on the same scans confirmed 1,287 voxels. The eastward survey used scripted setpoints, including a turn that reached 104.4° and recovered both wall references after a gap of up to 1.732 s between odometry updates. PX4's local position stayed valid on the eastward leg and turn. The minimum sampled clearance across those two phases was 0.438 m. The final first-leg proposal through the opening was 1.790 m long and passed the offline landing-column check with 0.237 m of modeled clearance beyond the airframe.

The earlier 135° attempt yielded 1,235 confirmed voxels, including 259 east of the partition, before its early landing. The optional `--allow-incomplete` replay records that coverage separately and withholds a proposal at the interrupted checkpoint. A second attempt landed during the northbound leg after a tracking interruption. The completed flight is `output/gazebo/lidar-survey-east-repeat`. Its mapping report is under `output/gazebo/gps-free-map-east-coverage`.

### Survey from the far side of the partition

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-far-side-trial \
  partitioned_inspection multi-elevation lidar-survey-far-side
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-far-side-trial \
  --world gazebo/worlds/partitioned_inspection.sdf \
  --output output/gazebo/gps-free-map-far-side-trial --include-turn-scans --register-grid \
  --east-sector-start 6.5
```

The fifth survey commands an additional 2.05 m east, 0.30 m north, and 0.20 m up. The leg uses the opening north of the partition and puts the survey point on its east side. The final survey turns 35° and back. The flight uses scripted setpoints and live LiDAR odometry. The replay compares coverage before and after crossing with the same three-scan rule and checks false-free cells against the room geometry.

The first crossing stopped after the LiDAR heading fit became intermittent. During the new crossing, the estimator may reuse its most recent heading correction for up to 1.25 simulation seconds. It still needs current IMU attitude, wall and height evidence, and fresh position updates. The correction must be measured again during each survey turn. In an offline replay of the interrupted crossing, the bounded reuse yielded 65 fixes with 0.0052 m maximum position error and a 0.068 s maximum interval.

The live retry with bounded heading reuse still lost tracking during the crossing and landed. The separate east-launch test starts at a known room coordinate of (8.25, 2.25, 0) m on the east side. It uses the same LiDAR and PX4 system to fly a climbing diagonal and a 70° return turn with GPS fusion disabled. Both maps use their configured launch coordinates to share a room grid.

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-east-launch-trial \
  partitioned_inspection multi-elevation lidar-survey-east-launch
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-east-launch-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 8.25 2.25 0 \
  --output output/gazebo/gps-free-map-east-launch-trial --include-turn-scans --register-grid \
  --east-sector-start 6.5
python3 -m drone_inspection.survey_coverage output/gazebo/gps-free-map-east-coverage \
  output/gazebo/gps-free-map-east-launch-trial --world gazebo/worlds/partitioned_inspection.sdf \
  --output output/gazebo/gps-free-coverage-two-launches-trial
```

The east-launch flight passed with at least 0.684 m of sampled clearance on the diagonal and 0.741 m during the turn. The two maps individually remained free of scored false-free voxels. Their offline union confirmed 1,526 of 1,788 free voxels (190.75 m³, 85.3%). The east-launch map confirmed 648 voxels, of which 283 were shared with the original map and 365 were new. East of the partition, combined coverage rose from 254 to 617 of 672 voxels (91.8%). This result measures coverage across two completed flights registered by their known launch points. The crossing remains open as a continuous-flight milestone.

### Recover brief LiDAR dropouts during transit

During the crossing and final survey, the previous heading correction can guide a new fit on scans with fewer wall returns. Refreshing that correction still requires at least 12 nearby bearing pairs and agreement with the previous estimate. Reusing a correction without new support expires after 1.25 simulation seconds. The simulator's crossing mode also uses a 360° multi-elevation scan in place of the earlier 270° scan. All other survey modes retain their original scan configuration.

During climb or straight travel, the flight driver now stops advancing the setpoint when odometry goes stale. It holds the last commanded position for up to one additional simulation second while waiting for a fresh fix, then either resumes the interrupted ramp or requests a landing. Loss of PX4 Offboard tracking still requests a landing. The mapping replay still requires direct LiDAR heading evidence for each turning scan it uses.

The wider scan exposed the east wall before the west wall disappeared behind the partition. The crossing trial now learns a new reference plane only after three consecutive observations aligned with the original wall on that axis. The wall handoff keeps the original local frame and uses the newly learned plane when the initial wall leaves view. On the first flight with the handoff, the quad completed the crossing with 0.436 m of sampled airframe clearance, valid local position throughout the transit, and 0.0143 m of worst LiDAR position error over 255 fixes. A 70° turn then lost tracking and ended the survey early.

### Verify the crossing and final sweep

```bash
CROSSING_ONLY=1 bash gazebo/run_route.sh output/gazebo/lidar-crossing-trial \
  partitioned_inspection multi-elevation lidar-survey-far-side
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-crossing-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 5.25 6.25 0 \
  --output output/gazebo/gps-free-map-crossing-trial --include-turn-scans --register-grid \
  --east-sector-start 6.5
```

The isolated test launches north of the partition's opening at the configured room coordinate (5.25, 6.25, 0) m. It crosses 2.2 m east at hover altitude on scripted setpoints, then commands a 35° sweep and return. After the sweep, the controller holds position until both wall matches are less than 250 ms old. The hold has a time limit and the test ends with a commanded landing.

The `lidar-survey-crossing-fresh-walls` run passed with GPS fusion disabled. All 2,123 local position samples on the crossing and all 1,499 samples during the sweep were valid. The maximum LiDAR position error on the crossing was 0.0216 m, and minimum sampled airframe clearance was 0.679 m. The sweep reached 34.7°, recovered both wall references, and finished with a commanded landing and disarm. The test isolates the crossing and sweep from the earlier survey legs.

Grid registration confirmed 1,287 free voxels on the isolated flight, with zero occupied or outside voxels ever marked free. Combining it with the two earlier completed surveys added 155 previously unconfirmed voxels, bringing the total to 1,681 of 1,788 (210.125 m³, 94.0%). East of the partition, coverage rose from 617 to 657 of 672 voxels. The combined map uses the configured launch coordinates to place all three flights on the same grid. Of the 107 remaining free voxels, 48 lie in the lowest 0.50 m layer.

```bash
python3 -m drone_inspection.survey_coverage output/gazebo/gps-free-map-east-coverage \
  output/gazebo/gps-free-map-east-launch --additional output/gazebo/gps-free-map-crossing-fresh-walls \
  --world gazebo/worlds/partitioned_inspection.sdf --output output/gazebo/gps-free-coverage-three-surveys
```

### Complete the full crossing and survey the floor layer

The `lidar-survey-full-crossing` flight completed all five survey viewpoints and landed on command after the final sweep. On the crossing, PX4 maintained valid local position, the maximum LiDAR position error was 0.0140 m over 256 fixes, and minimum sampled airframe clearance was 0.435 m. The far-side sweep returned to within 0.29° of its starting heading with both wall matches current. Its longest odometry update interval was 0.132 s. Run the full flight using `lidar-survey-far-side` with the default launch point.

The remaining floor gaps concentrate in the southwest. A simulated line-of-sight check identified (1.25, 3.25) m as a candidate launch point for a separate survey, with potential visibility of 43 of the 48 remaining floor-layer voxel centers. The test starts there, climbs to a commanded height of 0.83 m, moves 0.8 m east and 0.6 m south, and completes a 35° sweep. The line-of-sight check used the room geometry to choose a test viewpoint. Coverage is counted from the recorded LiDAR evidence after flight.

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-low-layer-trial \
  partitioned_inspection multi-elevation lidar-survey-low-layer
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-low-layer-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 1.25 3.25 0 \
  --output output/gazebo/gps-free-map-low-layer-trial --include-turn-scans --register-grid \
  --east-sector-start 6.5
```

The low-layer flight passed and landed on command. Its minimum sampled clearance on the survey leg was 0.265 m. Its registered map confirmed 801 free voxels with zero false-free cells. Added to the previous three flights, these scans contributed 54 unique voxels, including 36 in the lowest 0.50 m layer. Combined coverage reached 1,735 of 1,788 voxels (97.0%) before adding the full-crossing flight.

The full five-viewpoint sortie confirmed 1,370 of 1,788 free voxels (76.6%) on a single flight with no false-free cells. The crossing and final survey added 142 voxels on that flight. In the combined map, the full-flight scan evidence added another 12 unique voxels. The five completed flights now confirm 1,747 of 1,788 free voxels (97.7%, or 218.375 m³), including 664 of 672 east of the partition. Ten of the 41 remaining voxels lie in the 2 m × 2 m area between east 4–6 m and north 0–2 m, south of the platform. The flight used scripted setpoints, and the combined map was built offline using the configured launch coordinates.

### Survey the gap south of the platform

The scripted test launches at (4.35, 0.70) m, climbs to 1.70 m, and moves 0.80 m east and 0.25 m north. The higher viewpoint gives the LiDAR a view toward the floor and over the platform. It uses the 360° sensor configuration and ends with a 35° sweep and commanded landing. The room geometry was used to choose the test viewpoint. The map uses the recorded LiDAR ranges and PX4 estimates, and the ordinary three-scan rule applies.

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-south-platform-trial \
  partitioned_inspection multi-elevation lidar-survey-south-platform
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-south-platform-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 4.35 0.70 0 \
  --output output/gazebo/gps-free-map-south-platform-trial --include-turn-scans --register-grid \
  --east-sector-start 6.5
```

The `lidar-survey-south-platform` flight passed both the travel and turn checks and landed on command. Minimum sampled airframe clearance on the survey leg was 0.207 m. Its final registered map confirmed 750 voxels and added 15 unique voxels to the five-flight map, including six of the ten in the targeted 2 m × 2 m area. The six-flight union confirms 1,762 of 1,788 voxels (98.5%, or 220.25 m³) with no false-free cells. The offline planner held at the survey endpoint because three near-wall cells in its start envelope were marked blocked. The northwest quarter contains 12 of the 26 remaining unconfirmed voxels.

### Survey the northwest quarter

The scripted survey launches at (1.25, 6.75) m and hovers at a commanded 1.05 m. It then moves 0.60 m east, 0.10 m south, and 0.60 m up before a 55° sweep. The line-of-sight check on the room geometry showed potential visibility of all 12 outstanding northwest voxel centers from the launch column. Scoring still requires repeated evidence from actual recorded LiDAR rays. Varying the sensor height gives rays different angles into the floor and ceiling layers.

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-northwest-trial \
  partitioned_inspection multi-elevation lidar-survey-northwest
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-northwest-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 1.25 6.75 0 \
  --output output/gazebo/gps-free-map-northwest-trial --include-turn-scans --register-grid \
  --east-sector-start 6.5
```

The `lidar-survey-northwest` flight completed the travel and sweep with valid PX4 position and landed on command. Minimum sampled airframe clearance was 0.486 m on the climbing leg and 0.705 m during the sweep. The registered map confirmed 980 voxels with no false-free cells. It added 11 unique voxels to the combined map, including six of the 12 outstanding northwest voxels. The seven-flight union confirms 1,773 of 1,788 free voxels (99.2%, or 221.625 m³). Seven of the 15 remaining voxels are in the two southern plots adjoining the partition and the southeast corner.

### Survey both sides of the south wall

Run the same climbing survey from either south-wall launch point. The west launch is at (4.95, 0.76) m, south of the platform. The east launch is at (8.80, 0.85) m, in the southeast room. Both use the 360° LiDAR, a 1.34 m commanded hover, a 0.30 m east and 0.52 m upward leg with a small northward offset, and a 35° sweep. Their maps use the specified launch coordinates on the common grid.

```bash
bash gazebo/run_route.sh output/gazebo/lidar-south-edge-west-trial \
  partitioned_inspection multi-elevation lidar-survey-south-edge
SOUTH_EDGE_SIDE=east bash gazebo/run_route.sh output/gazebo/lidar-south-edge-east-trial \
  partitioned_inspection multi-elevation lidar-survey-south-edge
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-south-edge-west-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 4.95 0.76 0 \
  --output output/gazebo/gps-free-map-south-edge-west-trial --include-turn-scans --register-grid \
  --east-sector-start 6.5
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-south-edge-east-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 8.80 0.85 0 \
  --output output/gazebo/gps-free-map-south-edge-east-trial --include-turn-scans --register-grid \
  --east-sector-start 6.5
```

Both flights passed, maintained valid local position in the survey leg and sweep, and landed on command. Minimum sampled airframe clearance on the legs was 0.229 m west of the partition and 0.336 m east of it. Each survey added three unique voxels. Five of the six additions were in the targeted south-wall areas. The nine-flight map confirms 1,779 of 1,788 free voxels (99.5%, or 222.375 m³), including 671 of 672 east of the partition, with no false-free cells. Six of the nine remaining voxels are in the northwest, including three in the top layer north of the overhead beam. The maps were combined offline using the known launch coordinates.

### Survey the top layer north of the beam

The scripted survey starts at (3.10, 6.40) m with a commanded hover height of 1.82 m. The survey leg moves 0.55 m west, 0.10 m north, and 0.22 m up, then the quad completes a 35° sweep and lands. This keeps it north of the beam and gives the 360° LiDAR an upward view into the top layer from nearby.

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-beam-north-trial \
  partitioned_inspection multi-elevation lidar-survey-beam-north
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-beam-north-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 3.10 6.40 0 \
  --output output/gazebo/gps-free-map-beam-north-trial --include-turn-scans --register-grid \
  --resolve-face-ties --east-sector-start 6.5
```

The first attempt lost its east–west reference during the climb when the partition face left view. The retry learned the opposite wall while both references were visible and used it to finish the leg and sweep. PX4 fused LiDAR position throughout the leg and landed on command. Minimum sampled airframe clearance was 0.401 m on the leg and 0.473 m during the sweep.

The optional `--resolve-face-ties` uses LiDAR surface normals to assign returns that land near multiple grid faces. A nearby planar patch can support the assignment when two normal estimates agree along a single axis. The replay still requires three free scans and applies the same return-conflict rule. The registered beam-north replay confirmed 1,184 free voxels with zero false-free cells. The ten-flight union reached 1,782 of 1,788 voxels. Three cells were new to the union, including one of the three targeted ceiling cells. Returns near the beam face kept the other two ceiling cells blocked.

### Survey the east wall

The quad launches at (8.65, 6.10) m, holds at 1.25 m, then moves 0.35 m north, 0.25 m east, and 0.35 m up. It sweeps 25° and returns to the initial heading before landing. The higher viewpoint surveys the last unconfirmed east-sector voxel, centered at (9.75, 6.25, 1.75) m.

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-east-wall-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-east-wall-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 8.65 6.10 0 \
  --output output/gazebo/gps-free-map-east-wall-trial --include-turn-scans --register-grid \
  --resolve-face-ties --east-sector-start 6.5
```

The initial run landed on command but failed the continuous LiDAR fusion check on the climbing leg. With alternate wall references enabled, the second run passed the leg and exceeded the 0.15 m tracking limit during its 35° sweep. The shorter sweep in the opposite direction passed. PX4 fused external position throughout the leg, all sampled local positions on the leg and sweep were valid, and the quad landed and disarmed. Minimum sampled airframe clearance was 0.601 m on the leg and 0.591 m during the sweep. Maximum excursion during the sweep was 0.025 m.

The registered replay confirmed 986 free voxels. The targeted east-wall voxel had 127 free scans and zero return scans. This run also confirmed one of the two remaining ceiling voxels north of the beam. The combined eleven-flight map covers 1,784 of 1,788 free voxels (99.78%, or 223.0 of 223.5 m³) and all 672 east-sector voxels. The union includes only completed, grid-registered maps with zero transient false-free cells. The direct PX4 pose replay of the east-wall flight marked one occupied and eleven outside voxels free at some point.

The four unconfirmed voxel centers are (1.25, 5.25, 2.25) and (3.25, 5.75, 2.75) m near the beam, and (5.75, 0.25, 0.25) and (5.75, 1.75, 0.75) m west of the south partition, in east–north–up coordinates. The registered east-wall replay proposed an onward leg with 0.609 m of reference airframe clearance and a clear landing column. That proposal was evaluated offline.

### Survey lower beside the south partition

The quad launches at (5.00, 0.81) m and holds at 1.25 m. The survey leg moves 0.22 m east and 0.06 m south while descending 0.28 m. It then sweeps 25° and back. The lower viewpoint gives the LiDAR a different angle into the two cells west of the partition while the airframe stays south of the platform.

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-south-partition-trial \
  partitioned_inspection multi-elevation lidar-survey-south-partition
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-south-partition-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 5.00 0.81 0 \
  --output output/gazebo/gps-free-map-south-partition-trial --include-turn-scans --register-grid \
  --resolve-face-ties --east-sector-start 6.5
```

The flight briefly held its setpoint to reacquire LiDAR during takeoff, then finished the leg and sweep and landed on command. Minimum sampled airframe clearance was 0.168 m on the leg and 0.243 m during the sweep. The registered map confirmed 654 free voxels with zero false-free cells. The floor-level target at (5.75, 0.25, 0.25) m had free evidence in all 126 accepted scans and no returns. The target at (5.75, 1.75, 0.75) m remained blocked with 87 free scans and three return scans.

The registered replay withheld an onward route because voxel (9, 2, 1) was blocked inside the required clearance envelope at the starting position. The same scans replayed with Gazebo poses left the starting envelope clear and proposed a leg with 0.243 m of reference airframe clearance. The flown survey and the offline route proposal measure different parts of the experiment.

### Survey the beam from the west

The quad launches at (0.89, 5.91) m and holds at 1.25 m. It moves 0.35 m north, 0.06 m east, and 0.34 m up before a 25° sweep and return. The viewpoint gives the LiDAR a more direct view of the west end of the beam and a longer view along its north side.

```bash
bash gazebo/run_route.sh output/gazebo/lidar-survey-beam-west-trial \
  partitioned_inspection multi-elevation lidar-survey-beam-west
python3 -m drone_inspection.gps_free_map output/gazebo/lidar-survey-beam-west-trial \
  --world gazebo/worlds/partitioned_inspection.sdf --origin-enu 0.89 5.91 0 \
  --output output/gazebo/gps-free-map-beam-west-trial --include-turn-scans --register-grid \
  --resolve-face-ties --east-sector-start 6.5
```

PX4 continuously fused LiDAR position on the leg, retained valid local position during the sweep, and landed on command. Minimum sampled airframe clearance was 0.372 m on the leg and 0.439 m during the sweep. The registered map confirmed 997 free voxels with zero false-free cells. The two beam targets remained blocked with 125 free scans and two returns at the west end, and 95 free scans and eleven returns north of the beam. The replay proposed an onward leg with 0.247 m of reference airframe clearance and a clear landing column.

The initial combined 13-flight map confirms 1,785 of 1,788 free voxels (99.83%, or 223.125 of 223.5 m³). The new voxel closes the last gap in the floor layer. One cell remains beside the south partition at (5.75, 1.75, 0.75) m, and two remain near the beam at (1.25, 5.25, 2.25) and (3.25, 5.75, 2.75) m.

### Resolve edge returns across scans

The optional `--track-surface-patches` records grid-aligned face tiles supported by planar patches or by three adjacent returns along a horizontal wall segment. An edge or grazing return can use a tile only after at least three earlier scans have observed that tile from the same side. The mapper compares the ray's intersection with supported tiles near the measured range. It leaves conflicting surfaces unresolved and still requires the established free-scan confirmations. Gazebo geometry and model poses enter only during scoring.

Run a registered replay with both `--resolve-face-ties` and `--track-surface-patches`. For a recorded flight, `--reuse-beams` takes the raw and heading-corrected beam files from the initial replay directory.

```bash
replay_patches() {
  local flight=$1 source=$2
  shift 2
  python3 -m drone_inspection.gps_free_map "output/gazebo/lidar-survey-$flight" \
    --world gazebo/worlds/partitioned_inspection.sdf --origin-enu "$@" \
    --output "output/gazebo/gps-free-map-$source-surface-history" \
    --include-turn-scans --register-grid --resolve-face-ties --track-surface-patches \
    --reuse-beams "output/gazebo/gps-free-map-$source" --east-sector-start 6.5
}
replay_patches beam-north-handoff beam-north 3.10 6.40 0
replay_patches south-edge-west south-edge-west 4.95 0.76 0
replay_patches south-partition south-partition 5.00 0.81 0
replay_patches beam-west beam-west 0.89 5.91 0
```

The beam-north replay confirmed both beam cells, and the west south-edge replay confirmed the remaining cell beside the platform. Replacing the four registered maps in the 13-flight union with the four updated versions confirmed all 1,788 modeled free voxels (223.5 m³), with zero transient false-free cells in the maps used for the union. See `output/gazebo/gps-free-coverage-surface-history/report.json` for the input list.

Two additional replays with the new option confirmed 993 cells on the east-wall flight and 1,465 on the full five-viewpoint crossing, up from 986 and 1,370 respectively. Both had zero transient false-free cells.

In the south-partition replay, the blocked cell in the start envelope went from two return scans to zero and had free evidence across all 126 accepted scans. The planner proposed a first leg with 0.238 m of reference airframe clearance and a clear landing column. That leg was evaluated offline. A live GPS-disabled test should verify the mapping-to-planner handoff and flight execution.

### Fly a leg selected from the same flight's GPS-free map

The first trial uses the east-wall survey at (8.65, 6.10, 0) m east–north–up. A separate process builds the registered map from scans and PX4 telemetry captured before the handoff while the quad holds position. The planner requires LiDAR-confirmed space around the leg and in the descent envelope to the nominal floor. The controller checks the envelope again from its latest estimated position before each segment. The Gazebo pose recording and room geometry are used for scoring after landing.

```bash
bash gazebo/run_route.sh output/gazebo/lidar-east-wall-registered-onward-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

`handoff_map.json` records the accepted scan count, candidate path, and per-cell map. `leg_report.json` records the survey and each executed segment under `registered_leg`, including measured airframe clearance and tracking error.

The first trial landed on command after the mapping worker reached its 45 s deadline. Replaying that capture with Linux temporary files took 9.6 s and showed one unconfirmed floor-layer cell beneath the proposed route. The planner now checks the descent envelope while searching for a route. It can select a shorter leg when the map confirms its flight and descent envelopes.

The retry in `output/gazebo/lidar-east-wall-registered-onward-descent` passed. From 124 airborne scans, the handoff map confirmed 973 of 1,788 modeled free voxels (121.625 m³) with zero transient false-free cells. Mapping and planning took 13.9 wall-clock seconds while the quad held position. The quad then flew the connector to (8.75, 6.25, 1.75) m and continued west to (7.75, 6.25, 1.75) m. PX4 fused LiDAR position throughout both segments, the minimum sampled airframe clearance was 0.598 m, and the final position was 0.038 m from the commanded endpoint. It landed on command and disarmed. The map used a known launch location and nominal floor in this layout.

### Extend coverage across a single GPS-disabled sortie

Set `REGISTERED_LEGS` to the maximum number of planner-selected legs. After each arrival, the quad holds its heading and collects four seconds of 360° LiDAR scans. Each update reads the new scans from the preceding handoff onward and carries forward the prior free, return, and surface counts. The planner can pass through earlier viewpoints while choosing a new survey target. It uses the same flight and descent clearance checks as the one-leg trial. After the last planned survey, the worker updates the map without proposing another leg.

The live mapper accepts a larger vertical grid correction only when supported floor and upper plane returns agree. It withholds scans whose detected floor still disagrees with the nominal floor after registration. A handoff whose newest usable scan exceeds the freshness limit holds position and can retry twice with new observations.

```bash
REGISTERED_LEGS=6 bash gazebo/run_route.sh output/gazebo/lidar-east-wall-six-leg-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

Each numbered `handoff_map-*.json` records the cumulative map and scan count at that point in the flight. The numbered `handoff_coverage-*.svg` files show the maps by altitude. The `registered_sortie` section of `leg_report.json` scores the legs and the surveys, including how many of the requested legs completed.

The six-leg sortie in `output/gazebo/lidar-east-wall-registered-sortie-resample` passed. Across its seven maps, the confirmed counts were 973, 1,205, 1,246, 1,364, 1,391, 1,417, and 1,521. The final map used 861 scans and confirmed 190.125 of 223.5 m³ (85.07%) with zero transient false-free cells. The planner selected a 0.50 m descent and then continued west and south. The six legs totaled 8.78 m of commanded motion across 12 segments. Minimum sampled airframe clearance across those segments and the survey holds was 0.260 m. PX4 continuously fused LiDAR position during each scored segment and survey, then landed and disarmed.

At the six-leg limit, 241 of the 267 unconfirmed cells were south of the opening. The final map still supported a planner-selected descent from (2.25, 4.75, 1.25) m to (2.25, 4.75, 0.75) m, checked offline with the same flight and descent envelope rules.

The longer sortie in `output/gazebo/lidar-east-wall-registered-sortie-ten` completed ten legs and landed after surveying the west side of the platform. From 1,274 scans, its final map confirmed 1,602 of 1,788 modeled free cells (89.60%, or 200.25 of 223.5 m³), with zero transient false-free cells. One segment on leg six missed the continuous LiDAR fusion criterion during a 0.464 s receipt gap. The controller held until odometry recovered. PX4 reported valid local position throughout that segment, which stayed within 0.017 m of the planned line and had 0.262 m of minimum sampled airframe clearance. The ten-leg flight scored as a failure because of the fusion interruption.

The ten-leg map has 186 unconfirmed reference cells. It classified 123 as blocked by conflicting returns and left 63 unknown. Replay through the interrupted interval produced usable LiDAR fixes with the recorded attitude paired to each scan timestamp. The live controller now retains a short PX4 telemetry history and pairs scans by timestamp. It rejects scans more than 0.18 s old and requires attitude within 0.03 s of the scan. The ULog scoring still requires continuous LiDAR fusion on each leg.

### Reobserve cells with conflicting returns

After ten legs, the planner can also propose viewpoints for blocked cells that have at least three free observations. Those cells remain blocked for flight and descent. On the recorded ten-leg map, the revised planner predicts a viewpoint with sight lines to 28 additional conflict cells, compared with seven from the goal selected using unknown cells alone.

```bash
REGISTERED_LEGS=13 bash gazebo/run_route.sh output/gazebo/lidar-east-wall-reobserve-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

The 13-leg sortie in `output/gazebo/lidar-east-wall-registered-sortie-reobserve` passed all segment and survey checks with GPS disabled and landed on command. On the segment that previously had a 0.464 s LiDAR receipt gap, the longest gap was 0.168 s. Minimum sampled airframe clearance was 0.236 m on the moving segments and 0.196 m across segments and survey holds. The map peaked at 1,592 of 1,788 confirmed free cells (89.04%) and ended at 1,550 (86.69%) from 1,710 scans, with zero transient false-free cells.

The final map has 185 blocked reference-free cells and 53 unknown cells. At the first west-wall viewpoint, 33 previously confirmed cells received a return. Reprojecting the same 120 scans with Gazebo reference poses still assigned returns to 28 of those 33 cells. The next mapping test is to improve the placement of returns near room and obstacle faces before attempting further coverage gains.

### Match returns to previously measured surfaces

The optional range-aware matcher considers one additional face when the existing grid-face and patch rules cannot resolve a return. A candidate must have support from at least eight earlier scans from the same side. The endpoint can be farther from the face at longer range, up to a 0.10 m normal offset. Its tangential coordinates must fall inside the supported tile. Competing supported faces leave the original evidence in place. Free evidence still ends before the measured return.

Replay the 13-leg recording into a separate map folder. Each checkpoint uses the candidate map from the preceding checkpoint and the original PX4 telemetry and LiDAR scans. The original capture and maps are read-only inputs.

```bash
run=output/gazebo/lidar-east-wall-registered-sortie-reobserve
maps=output/gazebo/return-placement-reobserve
scratch=$(mktemp -d)
for checkpoint in {1..14}; do
  python3 -m drone_inspection.registered_handoff "$run" "$scratch" \
    --checkpoint "$checkpoint" --map-dir "$maps" --range-aware || break
done
```

The replay recovered 39 cells in the final map, from 1,550 to 1,589 of 1,788 (88.87%). Peak coverage increased from 1,592 to 1,630 cells (91.16%). The candidate preserved every free cell in the original final map and every modeled occupied cell previously classified as blocked at any checkpoint. Neither map marked a modeled occupied or outside cell free. These replays used the recorded flight path.

The separate ten-leg recording finished at 1,637 of 1,788 confirmed cells (91.55%), up from 1,602 on the same 1,274 scans. It also retained the original final free cells and the modeled occupied cells blocked at every checkpoint, with zero false-free cells throughout.

To use the optional matcher for planning during a simulator flight, set `REGISTERED_RANGE_AWARE=1`.

```bash
REGISTERED_LEGS=8 REGISTERED_RANGE_AWARE=1 bash gazebo/run_route.sh \
  output/gazebo/lidar-range-aware-trial partitioned_inspection multi-elevation \
  lidar-survey-east-wall-planned
```

The eight-leg flight in `output/gazebo/lidar-east-wall-registered-sortie-range-aware` passed, continuously fused LiDAR position during all scored legs and surveys, and landed on command. Its own 1,097 scans confirmed 1,572 of 1,788 cells (87.92%, or 196.5 m³), with zero false-free cells. The minimum sampled airframe clearance across the legs and survey holds was 0.255 m.

The last two handoffs proposed full routes ending at 0.75 m, while the flight executor took only the first axis-aligned leg and held at 1.25 m. Both proposed routes passed the offline map and room checks with 0.249 m of modeled airframe clearance and clear descent.

### Fly to the selected survey viewpoint

Set `REGISTERED_FULL_ROUTE=1` to fly the complete route at each handoff. The executor combines straight runs along the grid and keeps each turn and the final waypoint. The worker checks the route's flight and descent envelopes before departure. Before each segment, the controller repeats both checks from the latest estimated position. The next survey starts at the final waypoint.

```bash
REGISTERED_LEGS=10 REGISTERED_RANGE_AWARE=1 REGISTERED_FULL_ROUTE=1 \
  bash gazebo/run_route.sh output/gazebo/lidar-full-route-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

The first trial finished four complete routes and descended to a planner-selected 0.75 m viewpoint. It confirmed 1,534 free cells at the fourth handoff and landed on command after losing live LiDAR updates during the fifth mapping hold. The recorded scan timestamps remained at approximately 15 Hz through that interval. Registered trials now capture scans and reference poses on the Linux filesystem, then archive the unchanged streams to the project output folder after landing. Both the controller and the planning worker read the local scan capture during the flight.

The retry in `output/gazebo/lidar-east-wall-full-route-linux-capture` completed eight full routes out of the ten requested. It reached every selected endpoint, including a climb from 0.75 to 2.25 m beside the platform. All completed segments and surveys maintained continuous LiDAR fusion. Minimum sampled airframe clearance was 0.189 m. The final map confirmed 1,630 of 1,788 free cells (91.16%, or 203.75 m³) from 1,470 scans, with zero false-free cells. The planner reached the end of its reachable unknown viewpoints and landed on command. The final map had 138 blocked reference-free cells and 20 unknown cells.

Full-route planning now falls back to viewing cells with conflicting scan evidence when no new unknown cells are visible from reachable viewpoints. The flight and descent envelopes still require confirmed free cells. A replay of the final handoff kept the same occupancy classifications and proposed a route to (2.75, 3.25, 1.75) m with 0.243 m modeled clearance, a clear descent column, and predicted views of 21 additional conflict cells. The fallback route was checked offline.

### Test conflict reobservation during flight

```bash
REGISTERED_LEGS=12 REGISTERED_RANGE_AWARE=1 REGISTERED_FULL_ROUTE=1 \
  bash gazebo/run_route.sh output/gazebo/lidar-full-route-conflict-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

A handoff's `conflict_reobservation` field records when conflicting cells were included in the viewpoint search. The mapper still blocks a cell when at least two scans placed returns in it. On the previous 91.16% map, this rule applied to 135 of the 138 blocked cells that the room model scores as free. Compare the next map's free-space observations and its classifications separately when evaluating a revisit.

The sortie in `output/gazebo/lidar-east-wall-full-route-conflict` completed 12 routes, including three conflict reobservation routes. It maintained continuous LiDAR fusion on every scored segment and survey and landed on command. Minimum sampled airframe clearance was 0.195 m. The map peaked at 1,636 of 1,788 free cells (91.50%) and ended at 1,623 (90.77%) after 1,961 scans. No modeled occupied or outside cell was ever marked free. At landing, 148 modeled free cells were blocked and 17 remained unknown.

The three conflict routes provided fresh free-space evidence for 41 distinct predicted conflict targets. One cell at the southwest floor corner recovered after additional observations. It had a single earlier return. The same three updates withdrew 13 free classifications after new returns. See `conflict_reobservation_report.json` in the run folder for the per-route counts.

### Trace blocked returns and check nearby surface tiles

The registered replay can write a trace of the individual returns assigned to blocked cells. Each row includes its scan time, beam angles and range, registered origin and endpoint, occupied voxel, and any assigned surface. Pass the final map as `--trace-returns` and write the replay maps to a separate directory. Each checkpoint starts with the preceding replay map.

```bash
run=output/gazebo/lidar-east-wall-full-route-conflict
maps=output/gazebo/return-placement-neighboring-tiles
scratch=$(mktemp -d)
for checkpoint in {1..13}; do
  python3 -m drone_inspection.registered_handoff "$run" "$scratch" \
    --checkpoint "$checkpoint" --map-dir "$maps" --neighboring-tiles \
    --trace-returns "$run/handoff_map-13.json" || break
done
```

The optional matcher can assign a return just past the edge of a measured face tile to that tile. It requires support from at least eight earlier scans from the same side and a unique supported match. The normal offset is limited to 0.10 m and the tangential offset to 0.08 m, both with tighter limits at shorter range. The existing rule for marking cells free still applies.

The baseline trace in `output/gazebo/return-placement-neighboring-tiles/baseline-return-trace.csv` contains 2,796 returns assigned to the 148 blocked free-space cells in the 12-route map. Replaying the survey raised the final count from 1,623 to 1,666 of 1,788 modeled free cells (93.18%). Peak coverage rose from 1,636 to 1,673 cells (93.57%). A separate ten-leg recording increased from 1,602 to 1,670 final cells (93.40%). Both replays retained the original final free cells, kept every previously blocked model-occupied cell blocked, and had zero false-free cells across all checkpoints.

```bash
REGISTERED_LEGS=10 REGISTERED_FULL_ROUTE=1 REGISTERED_NEIGHBORING_TILES=1 \
  bash gazebo/run_route.sh output/gazebo/lidar-neighboring-tiles-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

The first live trial stopped after three routes. Its fourth handoff had a projected scan 0.116 s old, but the latest scan that passed the global wall-heading check was 1.716 s old. Neighboring-tile mode now accepts a local heading match near the previous correction if the current scan contributes sufficient wall evidence and the previous correction is at most 1.25 s old. The startup sweep in this mode was reduced from 25° to 15° after its first trial exceeded the tracking limit.

The next flight completed ten routes and ended with 1,663 confirmed free cells (93.01%) and zero false-free cells. All its scored positions remained valid and LiDAR fusion stayed continuous. A segment on its sixth route exceeded the 0.15 m tracking limit by 0.007 m. Its peak error came about one second after departure. At departure, the PX4 altitude estimate and most recent LiDAR fix differed by about 0.052 m. The registered controller now requires the waypoint estimate to remain within 0.06 m of the setpoint and 0.04 m of a fresh LiDAR fix for two seconds before advancing.

The ten-route retry in `output/gazebo/lidar-east-wall-neighboring-tiles-settled` passed and landed on command. Across 32 moving segments, the maximum PX4–LiDAR disagreement at departure was 0.026 m and the largest deviation from a commanded segment was 0.089 m. Minimum sampled airframe clearance across the segments and survey holds was 0.198 m. LiDAR fusion stayed continuous. The final map from 2,073 scans confirmed 1,656 of 1,788 cells (92.62%, or 207.0 m³) with zero false-free cells across the sortie.

Of the 132 remaining modeled free cells, 112 are blocked and 20 are unknown. The lowest layer immediately above the platform accounts for 24 of the blocked cells. A future survey should target that layer and check which returns can be assigned to the measured platform surface.

### Autonomous route selection and the platform top

The east-wall test configures the launch pose, climb, first move, and opening sweep. After that sweep, the Python controller holds position and starts the planner with the LiDAR scans and PX4 poses available at that handoff. The planner picks the next viewpoint and can change altitude when the map confirms space for the full airframe envelope and a descent. The controller sends that route to PX4, scans at the new viewpoint, and repeats. The planner runs in WSL alongside Gazebo. The room model is used after flight to score coverage and physical clearance.

The two low passes introduced the platform conflicts. In the first pass, 124 traced returns landed in the layer immediately above the platform. The second added 497. Every one came from the nominally horizontal beam row. Later scans measured the top face in 23 of its 24 tiles. The replay associates a near-horizontal return with a raised top tile only when the return is close to the face and at least eight independent scans measured that tile from above. An associated ray contributes occupied evidence for the surface tile. Only other rays can supply free-space evidence.

The replay uses surface observations from the completed flight to reprocess earlier handoffs. It kept the flown path and increased the final map from 1,656 to 1,681 of 1,788 modeled free cells (94.02%). Of the 25 cells recovered, 17 were directly above the platform. The live result on this flight remains 1,656 cells (92.62%). A second recording improved from 1,666 to 1,685 cells (94.24%) compared with its neighboring-tile replay. Every checkpoint in both replays had zero false-free cells and retained all modeled occupied cells previously marked blocked.

```bash
run=output/gazebo/lidar-east-wall-neighboring-tiles-settled
maps=output/gazebo/platform-surface-replay
scratch=$(mktemp -d)
for checkpoint in {1..11}; do
  python3 -m drone_inspection.registered_handoff "$run" "$scratch" \
    --checkpoint "$checkpoint" --map-dir "$maps" \
    --grazing-surface-map "$run/handoff_map-11.json" || break
done
```

During conflict reobservation in neighboring-tile mode, the planner now favors viewpoints that offer a steeper sightline to conflicted cells above already measured top faces. Rebuilding the last handoff from its 2,073 recorded scans reproduced the free and blocked sets and selected a 2.00 m route to (2.75, 2.25, 1.25) m. It predicted views of four additional top tiles from the destination. The previous scoring selected a viewpoint with zero additional top tiles visible from above. The new route passed the map's flight and descent checks and had 0.291 m of modeled clearance beyond the airframe. The next flight test should let the planner choose and fly this type of revisit, then check whether the expected top returns appear in the new scans.

### Same-flight repair for grazing returns

The same-flight mode retains a provisional hit when all the returns to a voxel in that scan are nearly horizontal grazing candidates. The voxel remains blocked while that evidence is pending. A grazing candidate can account for a hit one voxel to the side on the same layer. At a subsequent handoff, the mapper can retire the provisional hit if at least eight independent downward scans confirmed each corresponding top tile and at least three firm occupancy scans still block each tile. Confirming the volume above the tile requires free-space evidence from other rays. The mapper uses the current and prior scans from that flight and feeds the resulting map to the planner.

The ten-route replay ended with 1,681 of 1,788 cells confirmed free (94.02%), up from 1,656 (92.62%) with the original mapper. It recovered the same 25 cells as the earlier replay that used the completed map, including 17 directly above the platform. These cells became free after the top was measured during the recorded flight. The second replay rose from 1,666 to 1,685 cells (94.24%) using only the observations available at each checkpoint. Both replays kept every originally confirmed free cell and every previously blocked modeled occupied cell, with zero transient false-free cells.

The gap audit for the ten-route replay used room geometry to estimate sightlines to 97 of the remaining 107 voxel centers from hovers allowed by the map. At least three scans put free-space evidence in 86 of the 107 missing cells. The first eight handoffs had 902 scan-voxel pairs with returns in cells still blocked in the final map. Of those pairs, 898 included an endpoint within 0.10 m of a modeled solid, most commonly the platform, partition, or a wall. This gives the next mapper trial a specific set of surface boundary cases to check.

To replay the ten-route capture, run the checkpoints in order into a separate replay directory.

```bash
run=output/gazebo/lidar-east-wall-neighboring-tiles-settled
maps=output/gazebo/same-flight-boundary-replay
scratch=$(mktemp -d)
for checkpoint in {1..11}; do
  python3 -m drone_inspection.registered_handoff "$run" "$scratch" \
    --checkpoint "$checkpoint" --map-dir "$maps" --repair-grazing || break
done
```

To run the same mapper and planner in a fresh GPS-disabled flight, give the simulator a new output directory.

```bash
REGISTERED_LEGS=12 REGISTERED_FULL_ROUTE=1 REGISTERED_NEIGHBORING_TILES=1 \
  REGISTERED_REPAIR_GRAZING=1 bash gazebo/run_route.sh \
  output/gazebo/lidar-east-wall-same-flight-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

The live run in `output/gazebo/lidar-east-wall-same-flight-coverage` flew all 12 planner-selected routes without GPS and landed on command. Coverage peaked at 1,674 of 1,788 cells (93.62%) and ended at 1,671 (93.46%) after 2,130 scans. It retired 295 provisional scan-level hits, and every handoff had zero false-free cells. Minimum sampled airframe clearance was 0.172 m across the 32 moving segments.

The flight failed the tracking acceptance check on route 12. Midway through a level 1.5 m leg at 2.25 m, the aircraft dipped and reached 0.165 m from the commanded path against a 0.150 m limit. LiDAR tracked the dip while the PX4 height estimate lagged. Fusion stayed continuous and clearance on that segment stayed above 0.234 m. The prior 92.62% run remains the latest full flight pass.

The final live map has 117 gaps, with 101 cells blocked and 16 still unknown. Of the 117, 99 already received free-space evidence in at least three scans. The next coverage trial should test whether earlier returns can be associated with independently measured wall and partition faces, preserving the firm obstacle hits and the independent free-space requirement.

### Same-flight repair for wall and partition returns

The wall repair keeps a provisional hit when a return lands just before a plausible vertical face of the 0.50 m grid and the original mapping rules found no surface assignment. The endpoint must be within the existing range-dependent tolerance, and the ray must meet the face from the same side at a sufficient angle. At a handoff, each return behind a provisional hit must have exactly one matching tile supported by at least eight scans from the same side and at least three firm occupancy scans. A scan that also hit a voxel with an unexplained return keeps its occupied evidence. A newly unblocked voxel still needs independent free-space observations before the mapper confirms it as free.

The ten-route replay rose from 1,681 to 1,704 of 1,788 free cells (95.30%). Two separate captures gained 15 and 26 cells and finished at 1,700 (95.08%) and 1,697 (94.91%). The replay evaluated each handoff with the observations available by that time and preserved the recorded routes. Across 37 checkpoints the correction caused zero false-free cells and preserved every confirmed free cell and blocked modeled obstacle from the corresponding baseline. The 34 planner proposals passed the flight and descent checks. Independent room geometry scoring put the lowest proposed airframe clearance at 0.228 m.

```bash
run=output/gazebo/lidar-east-wall-neighboring-tiles-settled
maps=output/gazebo/same-flight-wall-replay
scratch=$(mktemp -d)
for checkpoint in {1..11}; do
  python3 -m drone_inspection.registered_handoff "$run" "$scratch" \
    --checkpoint "$checkpoint" --map-dir "$maps" \
    --repair-grazing --repair-wall-returns || break
done
```

Run an independent simulation with the wall repair and a ten-route budget.

```bash
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=10 REGISTERED_FULL_ROUTE=1 REGISTERED_NEIGHBORING_TILES=1 \
  REGISTERED_REPAIR_GRAZING=1 REGISTERED_REPAIR_WALLS=1 bash gazebo/run_route.sh \
  output/gazebo/lidar-east-wall-wall-repair-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

The ten-route live run in `output/gazebo/lidar-east-wall-wall-repair` ended at 1,692 cells (94.63%) after 2,155 scans. It retired 733 wall-hit counts and 181 grazing-hit counts, maintained continuous LiDAR fusion, and landed on command. It had zero false-free cells and minimum sampled airframe clearance of 0.197 m. A segment on the last route exceeded the 0.150 m tracking limit at 0.157 m, so the full flight scored a fail.

PX4's installed `src/modules/ekf2/params_external_vision.yaml` defines `EKF2_EVP_NOISE` as a lower bound on reported position uncertainty in its default noise mode. In `EKF2.cpp`, the estimator applies the maximum of the squared parameter and the reported variance to each position axis. The test feeds a position standard deviation of 0.03 m, while PX4's default lower bound is 0.10 m. A retry sets `PX4_PARAM_EKF2_EVP_NOISE=0.03` in the simulator process environment.

The retry in `output/gazebo/lidar-east-wall-wall-repair-vision-noise` passed the full flight score. It completed ten routes and 31 moving segments with GPS disabled, continuous LiDAR fusion, and landing confirmed. Its final map from 2,104 scans confirmed 1,699 of 1,788 free cells (95.02%, or 212.4 m³), with zero false-free cells throughout the flight. Maximum path deviation was 0.112 m against the 0.150 m limit. Minimum sampled airframe clearance across segments and survey holds was 0.211 m. The log confirmed a 0.03 m position-noise floor. The final coverage is 43 cells above the earlier fully passing ten-route run.

Replaying the first wall-repair flight with the wall repair disabled ended at 1,669 cells. Its live map with wall repair confirmed 1,692. The 23-cell gain used the same scans and flown path. The complete archived map from each of the three earlier wall-repair replays also reproduced identically when the last handoff was retried from its previous saved snapshot.

The passing flight has 89 remaining cells, with 71 blocked and 18 unknown. Seventy of those cells already have free-space evidence from at least three scans. The next mapping experiment should examine how to reconcile their remaining returns and collect views of the unknown cells. In the three earlier replay maps, 63, 70, and 73 blocked modeled-free cells each had at least 30 free-space scans. The occupied and outside control cells had at most four free-space scans. Those counts are saved in `output/gazebo/same-flight-wall-replay/remaining-evidence-audit.json` for evaluating a future confidence rule.

### Reconfirming space after repeated conflicting hits

The optional confidence rule keeps the original free and occupied counts. A blocked cell can be reconfirmed as free after at least 30 free observations since its most recent hit, with viewing positions separated by at least 0.50 m and at least ten times as many free observations as hits across the capture. Every new hit clears the recent observation count and viewpoint evidence, blocking the cell again immediately. Saved handoffs retain the recent counts and viewpoints for the next update. The thresholds are experimental choices tested in the grid-aligned simulated room.

Surface matching discards historical tiles in cells currently known free before processing the next batch, and skips relearning them during that batch. Both the wall and platform matchers require their supporting tile to remain occupied before they can retire another hit. The first live trial was intentionally landed after six completed routes to incorporate this consistency correction.

Three corrected recorded-flight replays gained 51, 51, and 56 cells. Their final counts were 1,755 (98.15%), 1,751 (97.93%), and 1,755 (98.15%) of 1,788 modeled free cells. Across all 35 handoffs and the intermediate scan updates, no occupied or outside cell was classified free. Every originally confirmed free cell and previously blocked modeled obstacle remained classified correctly. All 31 proposed routes passed map and independent room-geometry checks for flight clearance and descent. Results are in `output/gazebo/same-flight-confidence-surface-replay/comparison.json`.

The latest replay has 33 gaps, with 15 blocked and 18 unknown. Its map permits hovers with a predicted line of sight to 29 of those voxel centers. The full LiDAR recording must supply the observations needed to classify those cells.

```bash
run=output/gazebo/lidar-east-wall-wall-repair-vision-noise
maps=output/gazebo/same-flight-confidence-surface-latest
scratch=$(mktemp -d)
for checkpoint in {1..11}; do
  python3 -m drone_inspection.registered_handoff "$run" "$scratch" \
    --checkpoint "$checkpoint" --map-dir "$maps" \
    --repair-grazing --repair-wall-returns --reconfirm-conflicts || break
done
```

Run a fresh simulation with the confidence rule and a larger route budget.

```bash
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=14 REGISTERED_FULL_ROUTE=1 \
  REGISTERED_NEIGHBORING_TILES=1 REGISTERED_REPAIR_GRAZING=1 \
  REGISTERED_REPAIR_WALLS=1 REGISTERED_RECONFIRM_CONFLICTS=1 bash gazebo/run_route.sh \
  output/gazebo/lidar-east-wall-confidence-surfaces-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

The corrected live trial in `output/gazebo/lidar-east-wall-conflict-confidence-surfaces` passed the complete flight score. It flew all fourteen planner-selected routes and 39 moving segments with GPS disabled, continuous LiDAR fusion, and a confirmed landing. The final map from 2,700 scans confirmed 1,755 of 1,788 free cells (98.15%, or 219.4 m³). No occupied or outside cell was classified free at any scan update. Maximum path deviation was 0.075 m against the 0.150 m limit. Minimum sampled airframe clearance across segments and survey holds was 0.207 m.

The final gap audit found 33 missing cells, with 18 blocked and 15 unknown. Twenty-three lie below 1 m. For the blocked cells, 11 fail the ten-to-one evidence ratio, nine lack 30 free observations after their latest hit, and eight lack sufficiently separated views after that hit. These groups overlap. One single-hit cell still needs three later free observations under the original rule. The next trial should target the lower gaps and the returns responsible for the high remaining hit counts. The detailed causes are saved in `remaining-conflicts.json` in the run folder.

### Calibrated LiDAR views and distant survey goals

The optional global view planner predicts observations from the sensor's eleven elevation rows and three-degree azimuth spacing, including Ogre2 pixel calibration, omitted cubemap seams, and the sensor offset. A frontier cell counts as viewable when a nearby calibrated ray crosses its inner box and the preceding ray segment crosses known free space. Predictions use a level hover at the latest measured heading, corrected into the registered map frame.

The planner searches all reachable cell centers for a useful survey goal. It then executes a route section of at most 3 m and updates the map before proceeding. The goal and intended observation cells persist in the handoff file. The planner releases a goal once it reaches the viewpoint or its intended cells are classified, and checks the next route against the latest map. Flight and descent clearance apply throughout the full search and every executed section.

An audit of the 98.15% map found a view of twelve unseen cells on the east side of the partition. Safe routes to those viewpoints were 10–13 m long. The calibrated view planner selected (8.25, 2.25, 1.75) m as a survey goal, with a modeled airframe clearance of 0.25 m along the proposed full path. The room model was used to score this proposal.

Two complete recorded-flight checks produced 24 route proposals that passed both map clearance and independent room-geometry checks. The replay of the previous fourteen-route flight reproduced its free and blocked maps at every handoff while testing the new goal-selection and route-section logic. Tests cover a cell missed between elevation rows, the effect of changing hover height, an obstructed ray, goal retention across route sections, and cancelling a retained route after a corridor blockage.

```bash
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=16 REGISTERED_FULL_ROUTE=1 \
  REGISTERED_NEIGHBORING_TILES=1 REGISTERED_REPAIR_GRAZING=1 \
  REGISTERED_REPAIR_WALLS=1 REGISTERED_RECONFIRM_CONFLICTS=1 \
  REGISTERED_GLOBAL_VIEWS=1 bash gazebo/run_route.sh \
  output/gazebo/lidar-east-wall-global-views-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

The live run in `output/gazebo/lidar-east-wall-global-views` passed the complete flight score. The planner chose six survey goals and reached them through sixteen route sections, including ten transit sections toward retained goals. Its longest selected full route was 11.0 m. Each planned section stayed within the 3 m budget.

The final map from 3,198 scans confirmed 1,777 of 1,788 modeled free cells (99.38%, or 222.1 m³), an increase of 22 cells over the previous passing flight. All modeled free cells now have free-space observations, with eleven still classified blocked. Across 48 moving segments and sixteen destination surveys, LiDAR fusion stayed continuous. GPS fusion stayed disabled, no modeled occupied or outside cell was ever marked free, and the quad landed and disarmed. Maximum path deviation was 0.090 m against the 0.150 m limit. Minimum sampled clearance beyond the airframe was 0.180 m.

The remaining eleven cells include three that fail the ten-to-one free-to-hit ratio, nine with fewer than 30 free observations since their latest hit, and seven requiring a separated viewpoint after that hit. These groups overlap. One cell is held by the original single-hit confirmation rule after return reassignment. The next mapper check should inspect that confirmation bookkeeping and the late returns that reset the recent evidence. Cell-level counts are saved in `remaining-conflicts.json` in the run folder.

### Confirmation history after surface reassignment

The mapper now counts free observations after the latest hit even while a cell has multiple hits. When independent surface evidence reassigns all but one hit, the single-hit confirmation rule can use those recorded observations immediately. The original rule still blocks repeated unexplained hits.

Reconfirmation also retains a separate record of views collected after the latest unexplained hit. A new provisional hit blocks the cell while its explanation is unresolved. If independent occupied surface tiles later explain every pending hit, the mapper can reuse the valid earlier view evidence. A new unexplained hit resets both histories. Older saved maps initialize the new history from their existing recent evidence.

During conflict reconfirmation, horizontal wall segments can contribute support down to a normal incidence fraction of 0.18. Adjacent returns must still agree on the plane within 0.012 m, and the surface must pass the repeated-scan and occupied-tile checks. This angle matches the existing provisional-wall matcher and makes support possible for shallow views of the platform side.

The global planner now honours the configured verification phase when choosing a new goal. Once ten route sections have completed, it prefers views of conflicting cells. An active survey goal can finish before that priority takes effect. Unknown-space exploration remains available when no conflict viewpoint is reachable.

Three complete recorded-flight checks of these changes ended at 1,778, 1,756, and 1,754 confirmed free cells, gaining one, one, and three cells respectively from the same recorded observations. All 45 handoffs retained every previously confirmed free cell and every previously blocked modeled obstacle. No occupied or outside cell was marked free at any scan update. All 42 proposed routes passed the map and independent room-geometry checks, with minimum modeled clearance beyond the airframe of 0.245 m. Results are saved in `output/gazebo/return-history-wall-replay/comparison.json`. The Python suite passed all 116 tests.

Retrying the final handoff of each replay from its preceding saved snapshot reproduced the complete final JSON map identically, including the new confirmation histories and planner state. The checks are saved alongside the replay comparison in `retry-checks.json`.

The live trial in `output/gazebo/lidar-east-wall-return-history` passed all flight checks after sixteen routes and 51 moving segments. Its 3,318 scans confirmed 1,772 cells (99.11%, or 221.5 m³), with zero false-free cells throughout. GPS stayed disabled, LiDAR fusion was continuous, and landing and disarming were confirmed. Maximum path deviation was 0.085 m and minimum sampled clearance beyond the airframe was 0.179 m. The final coverage is five cells below the previous best passing flight; the mapper changes alone did not improve live coverage in this trial.

Fifteen remaining cells are blocked and one has insufficient free observations. Fourteen have at least three free-space scans. At handoff sixteen, the planner selected a conflict viewpoint across the room even though only one route section remained. The saved goal could not be reached before the route budget expired. The detailed gap and route audits are in `remaining-conflicts.json`, `coverage-gap.json`, and `map-route-audit.json` in the run folder.

### Selecting goals within the remaining route budget

Live handoff requests now include the number of route sections remaining. Global goal selection and retained-goal replanning are limited to that count times 2.5 m. Each section still has its existing 3 m maximum; the difference reserves one grid step per section for the measured-position connector and grid quantization. If a retained goal no longer fits, the planner selects a reachable goal within the remaining distance. This is a route-distance bound rather than a battery or elapsed-time guarantee. Older requests without the field retain the previous unlimited goal search.

The planner passed all 58 route proposals from four saved map sequences, including a goal replacement at the final handoff of the latest flight. Every proposal fit its remaining-distance bound and passed both the map envelope and independent room-geometry checks. The minimum modeled clearance beyond the airframe was 0.208 m. The checks are saved in `output/gazebo/lidar-east-wall-return-history/remaining-budget-route-checks.json`. The Python suite passed all 117 tests.

The first live distance-budget trial, `output/gazebo/lidar-east-wall-goal-budget`, stopped after five completed sections at handoff six with `handoff_tracking_lost`. It landed and disarmed. All sixteen flown segments passed their tracking and clearance checks, and its five saved maps had zero false-free cells. The last saved map confirmed 1,631 cells; it is not a completed coverage trial. The controller spent only 0.000642 s in the mapping wait before rejecting tracking, so the failure occurred before waiting for the new map.

The mapping wait now pumps telemetry before evaluating tracking after request preparation and worker startup, and refreshes it again when the worker exits. Previously its loop condition checked the cached position receipt time before the first pump. The existing one-second position freshness guard, Offboard requirement, LiDAR-age guard, recovery hold, and 45-second mapper limit remain. Regression cases cover fresh queued telemetry after stale cached feedback, actual Offboard loss, and continuing LiDAR staleness.

The retry in `output/gazebo/lidar-east-wall-goal-budget-freshness` passed the full flight score. All sixteen route sections and 48 moving segments completed, with continuous LiDAR fusion, GPS disabled, and landing and disarming confirmed. Maximum path deviation was 0.082 m against the 0.150 m limit. Minimum sampled clearance beyond the conservative airframe sphere was 0.178 m. The Python suite passed all 118 tests.

The planner reached all six selected survey goals. Ten sections were transit toward retained goals; the longest selected full route was 12.002 m. Every selected and retained goal fit its remaining-distance bound. The last goal was only 0.504 m away, within the final 2.5 m limit, and was reached before the final map update.

Its 3,244 scans confirmed 1,774 of 1,788 modeled free cells (99.22%, or 221.75 m³). Peak coverage at a handoff was 1,775. No occupied or outside cell was marked free at any scan update. This final count is two cells above the preceding completed return-history trial, but three below the best passing flight. The changes verified the budget and handoff behavior; they have not established an improvement over the best coverage result.

Fourteen cells remain: eleven blocked and three with no free observations, all three in the southwest corner's 0.5–1.0 m layer. Of the blocked cells, three fail the ten-to-one free-to-hit ratio, seven lack 30 free observations after the latest hit, and five lack a separated viewpoint after that hit. These groups overlap. One single-hit cell still needs later confirmations. Every remaining cell center has line of sight from at least one reachable hover in the independent room-geometry audit; that does not guarantee a calibrated LiDAR beam will sample it. The next planner experiment should balance unseen-cell views against conflict review and account for the evidence still needed after late hits.

`flight-summary.json`, `mission-goals.json`, `remaining-conflicts.json`, `coverage-gap.json`, and `map-route-audit.json` in the run folder save the concise flight score, goal completion, and gap analysis. Raw captures and simulator logs remain alongside those reports. Reproduce the current configuration from the repository root in Ubuntu:

```bash
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=16 REGISTERED_FULL_ROUTE=1 \
  REGISTERED_NEIGHBORING_TILES=1 REGISTERED_REPAIR_GRAZING=1 \
  REGISTERED_REPAIR_WALLS=1 REGISTERED_RECONFIRM_CONFLICTS=1 \
  REGISTERED_GLOBAL_VIEWS=1 bash gazebo/run_route.sh \
  output/gazebo/lidar-east-wall-goal-budget-freshness-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

### Alternating late exploration and conflict verification

The verification phase previously preferred conflict views for every new goal after ten route sections. This could leave unseen cells without a planner visit even when the calibrated sensor model predicted a reachable view. On the final decision of the latest completed recording, an exploration-first selection predicted views of all three unseen southwest cells from (1.75, 1.75, 1.75) m, with a 1.004 m full route inside the remaining 2.5 m budget. The room geometry was used only to score that proposal.

The planner now gives exploration the next selection after a conflict goal finishes or its intended cells are resolved. After an exploration goal, conflict verification gets priority again. Active goals retain their existing route and observation targets across handoffs. If the preferred kind has no reachable viewpoint, the other kind remains available. Flight and descent envelopes, calibrated beam predictions, and the remaining-distance limit apply to both kinds. Extended regression checks pass with the full 118-test suite.

All 74 proposed routes from five recorded map sequences passed the map-envelope, independent room-clearance, and remaining-distance checks. Minimum modeled clearance beyond the airframe was 0.208 m. The recorded snapshots retain their original flown observations; these checks evaluate the revised proposals without claiming new coverage. Results are in `output/gazebo/balanced-goal-checks/route-checks.json`.

The first live alternating-goal trial, `output/gazebo/lidar-east-wall-balanced-goals`, was stopped with an explicit local PX4 landing command after independent scoring detected one transient false-free cell inside the overhead beam. The quad landed and disarmed. The map had already blocked the cell again, but the trial is rejected because of the earlier free classification. Its eventual `handoff_tracking_lost` status followed the landing command. `validation-stop.json` records the reason separately from the flight-controller status.

The scan-level replay traced cell (3, 10, 4) becoming free at 69.6 s after three free observations and zero hits, then becoming blocked at 70.0 s. Conflict reconfirmation was not involved. One contributing ray had an 8.600 m far-wall return next to a 4.561 m return from the beam. Heading correction rotated the projected far ray across the beam's interior near its lower edge. The trace is saved in `output/gazebo/balanced-goal-checks/beam-trace/rays.json`.

During conflict-reconfirmation mapping, a conservative depth-edge guard now limits free-space clearing on a ray when an immediate horizontal neighbor has a return shorter by more than the larger of one grid cell (0.5 m) or ten percent of that ray's range. Clearing stops 0.03 m before the nearer return's distance. The measured occupied endpoint stays unchanged. Other rays and other viewpoints can supply evidence beyond that limit. The guard uses measured ranges and scan adjacency; it receives no room geometry. The full 120-test suite includes the recorded beam-edge geometry and verifies that the limit cannot extend free evidence or move the occupied endpoint.

Three complete guarded replays, covering all five saved updates of the failed flight and seventeen updates each from two successful flights, produced zero false-free cells at any scan update. Previously blocked modeled obstacles remained blocked. All 37 proposed routes passed map and independent geometry checks, with minimum modeled clearance beyond the airframe of 0.250 m. The full recordings finished at 1,769 and 1,772 confirmed free cells, each five below its original result. The five-update recording finished 27 cells below its original map. Early coverage loss is larger and is partly recovered by later views. Results are in `output/gazebo/depth-edge-failure-replay/comparison.json`.

The guarded live retry used twenty route sections to allow additional exploration and verification views. The battery model and all safety limits remained unchanged. The preceding completed sixteen-section run ended with a simulated battery indicator near 80%; this indicator is not a hardware endurance measurement.

The retry in `output/gazebo/lidar-east-wall-balanced-depth-guard` passed the complete flight score. All twenty route sections and sixty moving segments completed with GPS disabled, continuous LiDAR fusion, and landing and disarming confirmed. Maximum path deviation was 0.092 m against the 0.150 m limit. Minimum sampled clearance beyond the conservative airframe sphere was 0.176 m.

Its 4,127 accepted scans confirmed 1,782 of 1,788 modeled free cells (99.66%, or 222.75 m³), five cells above the previous fully passing best. No occupied or outside cell was marked free at any scan update. All modeled free cells have observations, with six still blocked by conflicting returns. The planner reached all eight selected survey goals: six exploration goals and two verification goals. After completing the first verification goal, it selected a new exploration view; the following update had no remaining unknown modeled-free cells. Its final verification move raised confirmed coverage from 1,780 to 1,782.

This result combines the alternating goal policy, conservative depth-edge clearing, and four additional route sections compared with the sixteen-section baseline. It does not isolate a coverage improvement from the scheduling change alone. `flight-summary.json`, `map-route-audit.json`, and `remaining-conflicts.json` in the run folder preserve the independent score and cell-level evidence. `analyze.py` can regenerate those summaries from the saved maps and full flight report.

The six remaining cells are (0, 2, 0), (7, 2, 0), (11, 3, 0), (11, 3, 1), (11, 4, 1), and (11, 5, 1). Five are near the platform and one is near the west floor boundary. One single-hit cell has only one later free confirmation. Four cells fail the ten-to-one free-to-hit ratio, four lack 30 recent free observations, and three lack separated recent viewpoints; these groups overlap. The next experiment should collect targeted views and sufficient confirmation evidence for these cells while retaining the current obstacle and clearance checks.

```bash
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=20 REGISTERED_FULL_ROUTE=1 \
  REGISTERED_NEIGHBORING_TILES=1 REGISTERED_REPAIR_GRAZING=1 \
  REGISTERED_REPAIR_WALLS=1 REGISTERED_RECONFIRM_CONFLICTS=1 \
  REGISTERED_GLOBAL_VIEWS=1 bash gazebo/run_route.sh \
  output/gazebo/lidar-east-wall-balanced-depth-guard-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

### Evidence-aware verification views and survey duration

The remaining conflicts have different evidence deficits. In the 99.66% map, cell (7, 2, 0) had 196 free observations and 29 hits, requiring another 94 free observations to reach the existing ten-to-one rule. A four-second hover supplies at most twenty scans at the 5 Hz mapping rate. Other cells still require a viewpoint at least 0.5 m from their first recent free observation.

Verification goals now use a stricter prediction: alongside a ray through the target's interior, its adjacent horizontal bearings must cross known free space to just beyond the target sampling distance. The target cell itself is exempt because its status is under review; omitted cubemap-seam bearings supply no neighbor constraint. This conservative check reduces reliance on rays beside occlusion edges where the mapper's depth-edge guard may truncate clearing. Exploration retains its existing calibrated-ray predictor.

The planner filters verification targets whose required viewpoint separation is not met, and checks retained verification goals against the current predictor before continuing their route. At a verification destination, the requested hover estimates the largest remaining scan-count deficit among its intended cells, adds two scan intervals, and clamps the result between four and 24 seconds. Transit stops retain four seconds. The estimate cannot guarantee every scan will observe every intended cell; classification still requires the actual measured evidence. Mapping and flight timeouts, tracking limits, and confirmation thresholds remain unchanged.

The full 123-test suite passes, covering adjacent occlusion, viewpoint separation, unresolved provisional returns, scan-count deficits, hover limits, and transit stops. Across 57 stored map snapshots, all new route proposals passed the map envelope, independent room-clearance, and remaining-distance checks. The minimum modeled clearance beyond the airframe was 0.248 m. Five proposals requested a longer verification hover. These checks preserved the stored classifications and do not claim additional coverage. Results are saved in `output/gazebo/evidence-view-checks/proposals.json` and `summary.json`.

The live run in `output/gazebo/lidar-east-wall-evidence-views` passed the full flight score after twenty sections and 57 moving segments. GPS remained disabled, LiDAR fusion was continuous, and the quad landed and disarmed. Its 4,051 accepted scans confirmed 1,778 cells (99.44%, or 222.25 m³), with zero false-free cells and no unknown modeled-free cells. Maximum path deviation was 0.109 m and minimum sampled clearance beyond the airframe was 0.207 m. The requested 24-second final verification hover completed in 24.0 simulation seconds.

Three of the preceding best run's six gaps became confirmed: (0, 2, 0), (7, 2, 0), and (11, 5, 1). Three remained blocked, and seven other cells became gaps, leaving ten blocked cells. This trial did not improve the best coverage of 99.66%. Seven of its eight selected survey goals were reached. Its final verification goal had a 658-scan deficit at selection, exceeding what one capped hover could collect. The next goal-ranking experiment should consider how much evidence can be collected within the available travel and hover time.

The saved `baseline-comparison.json` exposed a separate budget error at handoff nineteen. Its retained verification goal remained viewable and met the separation test, but its shortest full route measured 5.005774 m. That consisted of a 5 m grid route plus a 0.005774 m position-to-grid connector, and exceeded the old two-section allowance of exactly 5 m. Two actual sections of at most 3 m could have completed it.

The remaining-distance allowance now includes the current measured connector in addition to 2.5 m per remaining section. Each executed section still has its 3 m limit. A grid step per section remains reserved for connectors and grid quantization, and all flight and descent checks still apply. The regression test completes the formerly rejected route in two bounded sections and rejects a goal when no sections remain. The full 124-test suite passes.

All 77 proposals from five saved map sequences passed after the connector correction. The previously rejected handoff-nineteen route was retained at its exact 5.005774 m allowance. No stored map classification changed. Minimum modeled clearance beyond the airframe was 0.234 m, and requested verification hovers remained bounded at 24 seconds. Results are in `output/gazebo/evidence-connector-checks/proposals.json` and `summary.json`.

The retry in `output/gazebo/lidar-east-wall-evidence-connector` passed the complete flight score. All twenty route sections and 59 moving segments completed with GPS disabled, continuous LiDAR fusion, and a confirmed landing and disarming. All six selected survey goals were reached, including the retained verification goal. Maximum path deviation was 0.078 m against the 0.150 m limit. Minimum sampled clearance beyond the airframe was 0.236 m. The final requested verification hover was 4.4 seconds and completed; its scan deficit had decreased during transit. All requested survey holds completed.

The 4,059 accepted scans confirmed 1,776 cells (99.33%, or 222.0 m³), with zero false-free cells at any update and no unsafe route proposals. Eleven modeled-free cells remained blocked and one remained unknown. This is below the best passing result of 1,782 cells (99.66%). The two live trials validated the new view, hover, and connector handling; they did not demonstrate a coverage improvement. The earlier trial's 24-second cap also could not cover its final 658-scan deficit in one hover. The next planner experiment should rank goals by confirmation attainable within the available travel and observation time, reserve opportunities for remaining unseen cells, and inspect the late returns that reset recent evidence.

`flight-summary.json`, `survey-holds.json`, `map-route-audit.json`, and `remaining-conflicts.json` in each run folder preserve the flight score, actual hover durations, route checks, and cell evidence. Regenerate the latest summaries from the repository root with:

```bash
python3 output/gazebo/lidar-east-wall-evidence-connector/analyze.py
```

Reproduce the current flight configuration in Ubuntu:

```bash
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=20 REGISTERED_FULL_ROUTE=1 \
  REGISTERED_NEIGHBORING_TILES=1 REGISTERED_REPAIR_GRAZING=1 \
  REGISTERED_REPAIR_WALLS=1 REGISTERED_RECONFIRM_CONFLICTS=1 \
  REGISTERED_GLOBAL_VIEWS=1 bash gazebo/run_route.sh \
  output/gazebo/lidar-east-wall-evidence-connector-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

### Ranking attainable confirmations against travel and hover time

Verification goal selection now ranks predicted confirmations per estimated travel-and-observation time. The travel estimate is six seconds per metre, matching the registered flight's 0.25 m/s speed and 1.5 ramp-duration factor; it excludes processing and settling overhead. For each visible target set, the planner evaluates four seconds and the scan-deficit breakpoints, up to a 60-second observation limit. It ranks complete estimated confirmations first and fractional evidence progress second. If some cells can be confirmed in the chosen hover, those cells become the goal's retained targets; harder incidental cells do not prolong its commitment.

Exploration keeps its existing view-count objective. Both kinds still require the current flight and descent envelopes, and verification retains adjacent-ray clearance and separated-view checks. The actual classifier and its hit, free-count, freshness, and viewpoint requirements are unchanged. A target is confirmed only when subsequent scans satisfy them.

All 126 tests pass. The tests include preferring a nearer useful view over a distant larger view, collecting achievable confirmations without waiting on an incidental large deficit, retaining bounded transit stops, and choosing a sufficient hover for a 94-scan deficit. On 97 recorded snapshots, all proposed routes passed the independent geometry, map-envelope, and mission-distance checks; classifications were identical to the stored maps. Minimum modeled clearance beyond the airframe was 0.234 m. The longest selected verification hover was 30 seconds. Results are in `output/gazebo/confirmation-rate-checks/summary.json` and `proposals.json`.

The live experiment uses 24 route sections, four more than the preceding trials, with the same room, launch point, battery model, clearance reserve, and GPS-disabled estimator settings. Any coverage gain combines the revised goal objective with this larger route budget.

The completed `output/gazebo/lidar-east-wall-confirmation-rate` flight passed its full score. All 24 route sections and 64 moving segments completed, all eleven selected goals were reached, GPS was not fused, and LiDAR fusion remained continuous in scored motion and survey windows. Landing and disarming were confirmed. All requested survey holds completed, including the eight- and six-second verification holds. Maximum path deviation was 0.085 m, minimum sampled clearance beyond the airframe was 0.176 m, and maximum scored LiDAR/PX4 position errors were 0.032/0.060 m.

The final 4,543-scan map confirmed 1,776 of 1,788 modeled-free cells (99.33%, or 222.0 m³). Twelve cells remained blocked and none remained unknown. No occupied or outside cell was ever classified free, and no proposed route failed the independent audit. Every modeled-free cell had received free-space evidence and 1,787 had been confirmed at least once, but neither cumulative measure means that the final map was complete. The best checkpoint in this trial confirmed 1,780 cells (99.55%). The prior passing single-flight record remains 1,782 (99.66%). The new ranking and larger budget did not improve it.

The final update blocked four previously confirmed cells without confirming any new ones. Each gained one hit: (0,0,0), (0,0,4), (10,0,0), and (10,9,1). Recent evidence and/or viewpoint support no longer met the confirmation requirements. `final-update-comparison.json` preserves the exact before/after counts. This establishes the resets but does not establish whether each raw return was a registration artifact or an unresolved surface assignment. The next work is to trace those rays and validate evidence handling in replay before another flight, retaining the failed beam-edge recording as a false-free regression.

Mapping plus planning took 19.97–41.07 seconds per handoff on the host, with a median of 30.07 seconds. This wall-time measure excludes flight command-to-motion latency. The quad holds while the map and next route are prepared; the present configuration is a controlled stop-and-plan baseline. Known launch origin, grid-aligned room surfaces, unseen-layout robustness, and onboard processing remain Stage 3 limitations. See the [19 November progress report](stage-3-progress-2026-11-19.md) for the full project status.

Recreate this configuration in Ubuntu using a new output directory:

```bash
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=24 REGISTERED_FULL_ROUTE=1 \
  REGISTERED_NEIGHBORING_TILES=1 REGISTERED_REPAIR_GRAZING=1 \
  REGISTERED_REPAIR_WALLS=1 REGISTERED_RECONFIRM_CONFLICTS=1 \
  REGISTERED_GLOBAL_VIEWS=1 bash gazebo/run_route.sh \
  output/gazebo/lidar-east-wall-confirmation-rate-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

Regenerate the saved flight summary and last-update comparison from the repository root:

```bash
python3 output/gazebo/lidar-east-wall-confirmation-rate/analyze.py
python3 output/gazebo/lidar-east-wall-confirmation-rate/compare-final.py
```

### Contiguous coplanar support at a tile seam

Tracing the final update of `lidar-east-wall-confirmation-rate` recovered four individual rays responsible for its four late classification resets. Their registered endpoints were near wall/floor corners or the platform edge. One endpoint was (4.990144, 4.500146, 1.001899) m, beside the platform's top/north edge and a voxel seam at x = 5 m. Top-face tiles (9,8,1) and (10,8,1) both had independent repeated support. The old fallback rejected this attribution because two neighboring tiles were supported, although they belonged to one continuous plane. Other corner rays remain genuinely ambiguous under the current attribution rules. The raw, heading-corrected, and registered coordinates are saved in `output/gazebo/late-conflict-trace/rays.json`.

The neighboring-tile fallback now permits exactly two independently supported tiles when they share an edge on the same plane and side, and both lie within the existing tolerance of the ray-plane intersection. It chooses the nearer tile, with deterministic ordering for a tie. Diagonal or disconnected tiles do not fill a gap, and competing planes remain ambiguous. The existing range/incidence constraints, minimum support count, exclusion of known-free cells from occupied surface support, and conservative depth-edge guard remain. Free evidence is still bounded by the measured return and supported plane; the correction changes surface attribution rather than marking disputed volume free by assumption.

All 127 tests pass, including the recorded platform-edge coordinates, insufficient/diagonal support rejection, and preservation of the occupied top tile. Three chronological replays passed all 51 map checkpoints and 49 route proposals with zero false-free cells at any scan update and minimum independently modeled clearance of 0.245 m beyond the airframe. The stopped beam-edge flight's guarded map gained one cell, the prior best flight's map gained one (1,782 to 1,783), and the confirmation-rate predecessor gained three (1,776 to 1,779). No previously confirmed cells were lost in their final maps. These are replay improvements; the live single-flight record remains separate.

Results are in `output/gazebo/surface-seam-checks/summary.json` and `final-map-changes.json`. The validator stores source hashes and permits cached replay reuse only while those hashes match. Use a new directory after changing production source:

```bash
python3 gazebo/check_surface_seams.py --output output/gazebo/surface-seam-checks-new
```

The live trial uses the same 24-section budget, launch, estimator settings, battery model, and safety rules as the confirmation-rate predecessor. Its new output directory is `output/gazebo/lidar-east-wall-surface-seams`.

The completed flight passed the full score and set a new single-flight record: **1,785/1,788 confirmed cells (99.83%, 223.125 m³)**. It completed all 24 sections and seventy moving segments, reached all eleven selected goals (eight exploration and three verification), and accepted 4,798 mapping scans. GPS was not fused, LiDAR fusion remained continuous in scored motion and survey windows, and the quad landed and disarmed. No occupied or outside cell was classified free at any scan update, and every proposed route passed the independent audit. Maximum path deviation was 0.075 m; minimum sampled clearance beyond the airframe was 0.207 m. Maximum scored LiDAR/PX4 3D position errors were 0.036/0.050 m. All survey holds completed, including a requested 6.4-second verification hold measured at 6.436 seconds.

All 1,788 modeled-free cells received free-space observations, and 1,787 were confirmed at least once. The final current map remains the primary result: three blocked cells and no unknown cells, leaving 0.375 m³ unresolved. The last update gained cells (6,9,0) and (10,8,2), with no previously confirmed cells lost. Both gained the required viewpoint diversity during the final climb. The prior best was 1,782; the immediately preceding 24-section flight ended at 1,776. The source fix changes later planner choices, so the new live result includes the resulting different route; the saved-data replay isolates attribution improvements on fixed observations.

The three remaining cells are (11,3,0), (13,0,1), and (19,0,5). They have respectively 7/3, 45/3, and 346/3 free/hit scan counts, with 0, 11, and 5 recent free observations and no separated recent viewpoints. The first lies in the narrow gap between the platform and partition; the others are near the south partition edge and southeast upper room corner. Their net hit increases occurred in handoff batches twelve, sixteen, and fifteen respectively. `remaining-history.json` indexes these batches, and `remaining-conflicts.json` records final evidence. Use measured surface support and safe remote views; the gap need not be physically traversed to be observed. Keep the full denominator and current classifier thresholds.

Mapping plus planning took 13.59/20.07/22.71 wall-clock seconds per handoff (minimum/median/maximum); commanded distance across registered moving segments was 52.448 m. These timings describe this host and trajectory, not a controlled performance comparison with the preceding flight. Stage 3 remains in progress: full confirmed coverage, broad robustness, and general SLAM/onboard/hardware operation are not established. The [handoff prompt](handoff-prompt.md) includes the current state, retained chat/source archive, and concrete next steps.

```bash
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=24 REGISTERED_FULL_ROUTE=1 \
  REGISTERED_NEIGHBORING_TILES=1 REGISTERED_REPAIR_GRAZING=1 \
  REGISTERED_REPAIR_WALLS=1 REGISTERED_RECONFIRM_CONFLICTS=1 \
  REGISTERED_GLOBAL_VIEWS=1 bash gazebo/run_route.sh \
  output/gazebo/lidar-east-wall-surface-seams-trial \
  partitioned_inspection multi-elevation lidar-survey-east-wall-planned
```

Regenerate saved scoring summaries from the repository root:

```bash
python3 output/gazebo/lidar-east-wall-surface-seams/analyze.py
python3 output/gazebo/lidar-east-wall-surface-seams/compare-final.py
python3 output/gazebo/lidar-east-wall-surface-seams/gap-history.py
```

### Altitude during the stage 2 video

The horizontal sortie used the 1.25 m grid level for both planner legs. Its measured altitude during the legs ranged from 1.246 to 1.262 m. The destination surveys commanded yaw changes of 180° and back with a fixed altitude setpoint. The simulated vehicle briefly reached about 166°/s in yaw, and a motor command reached its normalized limit of 1.0. This is consistent with limited thrust headroom during the turn. The altitude drop began during each turn, followed by recovery and overshoot. In the climb flight's final survey, Gazebo recorded 1.390 to 1.890 m while PX4 held one altitude setpoint. Condensing the survey intervals in the replay makes those excursions appear faster.

### Bounded local verification while retaining a distant goal

The continuation inspected the three gaps in `lidar-east-wall-surface-seams`.
Preceding measured surfaces did not justify relaxing the platform-edge or
partition attribution gates, and the southeast corner remained ambiguous between
wall and ceiling support. The saved-map planner audit instead found a missed local
verification opportunity during transit toward a retained distant goal.

`frontier_3d.py` now permits a one-section verification detour for newly blocked,
previously confirmed cells when its estimated confirmation rate exceeds the
retained verification goal's rate. It preserves the original goal in
`survey_resume`. The detour and onward route must pass the existing flight and
descent checks, and the onward route must fit after reserving a whole section.
Both routes are revalidated at every handoff; infeasible detours are cancelled
and the original goal reassessed. Nested detours are prohibited. The classifier,
view-separation and adjacent-ray requirements, sensor calibration, depth-edge
guard, tracking/freshness limits, and fixed denominator are unchanged.

The first replay version was rejected before flight when the independent audit
caught an unaffordable suspended goal at a later handoff. The corrected version
passes all 128 tests, including the smaller remaining-budget regression. Four
fresh chronological replays pass all **76 map checkpoints and 73 route proposals**,
with zero occupied/outside cells marked free at any scan update. Minimum
independent proposed clearance beyond the airframe is 0.245 m. The preceding
best's 25 maps retain exactly their original free, blocked, ever-free, scan-history,
and reconfirmation evidence. Results are in
`output/gazebo/local-verification-checks-v2/summary.json`; the rejected first
validation is preserved separately.

```bash
python3 -m unittest discover -q
python3 gazebo/check_verification_detours.py --output output/gazebo/NEW-CHECKS
PX4_PARAM_EKF2_EVP_NOISE=0.03 REGISTERED_LEGS=24 REGISTERED_FULL_ROUTE=1 \
  REGISTERED_NEIGHBORING_TILES=1 REGISTERED_REPAIR_GRAZING=1 \
  REGISTERED_REPAIR_WALLS=1 REGISTERED_RECONFIRM_CONFLICTS=1 \
  REGISTERED_GLOBAL_VIEWS=1 bash gazebo/run_route.sh \
  output/gazebo/NEW-TRIAL partitioned_inspection multi-elevation \
  lidar-survey-east-wall-planned
python3 gazebo/analyze_registered_flight.py output/gazebo/NEW-TRIAL \
  --baseline output/gazebo/lidar-east-wall-surface-seams
```

The completed `output/gazebo/lidar-east-wall-local-verification` flight passed all
24 route sections and 65 moving segments, reached all eleven selected goals
(seven exploration, four verification), maintained continuous LiDAR fusion with
GPS disabled, and landed and disarmed. Its 4,566 accepted scans ended at
**1,781/1,788 confirmed cells (99.61%, 222.625/223.5 m³)**, with seven blocked cells
and zero unknown. It peaked at 1,782 cells. No occupied or outside cell was marked
free at any scan update, and all proposed routes passed independent audits.
Minimum sampled clearance beyond the airframe was 0.174 m; maximum path deviation
was 0.083 m against the unchanged 0.150 m limit. Maximum scored LiDAR/PX4 position
errors were 0.029/0.044 m. All observation holds completed, with a maximum requested
hold of 6.4 seconds. Production source remained fixed during flight.

**Coverage did not improve; the best remains 1,785/1,788 (99.83%).** No opportunistic
detour was selected on this trajectory, so this flight does not demonstrate a
flown detour or a coverage benefit from it. The route changed with its measured
map. The original partition-side gap `(13,0,1)` became confirmed, while the other
two original gaps remained and five other final gaps appeared. All 1,788 modeled
free cells were observed and 1,787 were confirmed at some time; neither measure
means a complete final map.

Map-and-plan handoffs took 22.27/31.19/39.01 seconds minimum/median/maximum on the
host. This measure remains separate from command-to-motion delay and hardware
performance. The registered commanded distance was 47.430 m.

The last update blocked `(0,15,2)` after nine new hits, losing one cell without
gaining any. `output/gazebo/local-verification-final-reset-trace/` reconstructs
all nine rays and exactly reproduces the original evidence and classifications.
Endpoints lie near the northwest wall corner; no supported normal/patch was
assigned, and two rays were provisional grazing candidates. Keep these hits
unresolved unless independent occupied surfaces explain them.

At handoff fifteen, the southeast-corner verification waypoint had been reached
but fresh hits left its recent observations without separated views. Alternation
then selected distant west-side exploration. An offline check using that actual
map proposes a safe 0.518 m descent to a separated view, predicts one confirmation
from a four-second hold, and passes independent clearance at 0.747 m beyond the
airframe. `local-followup-proposal-15.json` is an **unflown proposal**, not a gain.
Next, test a bounded second-view task before releasing an unfinished verification
target, preserving exploration fairness and all budgets, evidence thresholds,
and safety checks. Replay failed and successful captures before another flight.

Gazebo required postflight shutdown recovery after PX4 had landed, disarmed,
closed its ULog, and the captures had been archived. Terminating only the hung
simulator PID allowed normal scoring to finish; `shutdown-recovery.json` records
the recovery. No simulator remains running. Original captures and the handoff
archive were preserved.

See the [complete 20 November experiment report](local-verification-2026-11-20.md)
and [latest handoff](handoff-prompt.md) for all seven gaps and the concrete next
experiment. Stage 3 and 100% current confirmed coverage remain unresolved.
