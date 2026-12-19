# Isolating Gazebo from bulk sensor recording

In the previous CPU-partitioned flight, Gazebo's two raw clock messages at
207.168 and 207.172 simulation seconds were 145.57 ms apart on Gazebo's
elapsed-real-time clock. Their arrival at the guard was 146.55 wall ms apart.
Native voter emissions across that same step were 146.35 wall ms apart.
This locates the delay upstream of the Python reader. The installed OGRE log
identifies the headless renderer as llvmpipe, which uses CPU workers.

For this trial, reserve CPUs 0–3 for Gazebo and move the four bulk topic
recorders to CPU 5. Keep the mapper on 4 and the supervisor and live clock
reader on 7. PX4 uses CPU 6. This tests the combined placement change.
Preserve the previous binary, model, half-speed configuration, owner-thread
exchange, motion qualification, map replays, coverage budget and acceptance
limits. Score the entire recording, including a flight that ends early.

Alongside the capture, sample scheduler wakes at 10 ms intervals on CPUs 3
and 7 using the same monotonic raw clock as the flight audit. Accumulated
run-queue wait comes from each sampling thread's own Linux scheduler record.
Wakes inside a long simulator step show those CPUs could schedule other work
during that interval. They cannot identify which internal Gazebo thread was
waiting. The sampler has no connection to the flight controller.

## Coverage result

The simulator armed and began its climb. The controller requested LAND
before the first map handoff, so there is no coverage count for this sortie.
PX4 accepted LAND, detected landing, and disarmed during cleanup. The strict
lifecycle score failed because the controller returned while armed and the
settled-hover and descent evidence was incomplete. All 354 LiDAR poses matched
ULog and all six capture processes exited normally.

Immediately before the first LAND, a single 4 ms Gazebo step took 98.06 wall
ms. During that interval the independent sampler woke ten times on CPU 3 and
nine times on CPU 7. The next check saw a recent Gazebo message (6.77 ms old)
but the native confirmation was already 101.63 ms old and the last PX4 time
request was 101.78 ms old. Consecutive delivered native confirmations were
115.15 ms apart. LAND was acknowledged 26.46 ms after API completion.

Six further steps took 102.93–133.30 wall ms between the first LAND and the
disarm heartbeat. Both probes continued to wake during all six. The evidence
locates a simulator-side slowdown while unrelated work could run on both
sampled CPUs. Timing alone does not distinguish rendering, physics, or another
Gazebo dependency. Giving the four recorders their own CPU did not qualify
this flight. The preceding nine-route result remains the clock-aware high.

## Stationary sensor comparison

The simulator used the same fixed airframe, inspection room and half-speed
physics clock across these comparisons. Over simulation seconds 5 through
12, each run delivered 1,750 consecutive steps and 105 inspection scans.

| Renderer and active LiDAR subscriptions | Steps of at least 100 wall ms | Longest step |
| --- | ---: | ---: |
| OGRE 2 software, inspection only | 0 | 29.58 ms |
| OGRE 2 software, inspection only, second default run | 0 | 61.34 ms |
| OGRE 2 software, inspection plus horizontal | 36 | 240.45 ms |
| OGRE 1 software, inspection plus horizontal | 48 | 216.88 ms |

Each two-sensor run also delivered 210 horizontal scans. Both used the same
fixed 1,080-ray horizontal and 1,331-ray inspection models. Switching to OGRE 1
changed the stationary median range by over 0.15 m at 872 inspection beams.
It is unsuitable as a drop-in replacement. The WSL graphics-backed trial
identified the Intel Arc renderer but advanced only 4.936 simulation seconds
in its 50 wall-second run. Its scored window is incomplete.

With the inspection sensor alone, restricting the software rasterizer to one
or two workers kept all steps below 100 ms in this window, as did the default.
The dual-sensor trial reproduces long Gazebo source-clock steps without a
flight controller or mapper. It adds horizontal rendering, serialization and
a subscriber together, so their individual contributions remain unmeasured.
The [horizontal sensor experiment](sector-lidar-coverage-2026-12-07.md)
tests the consequence for flight.
