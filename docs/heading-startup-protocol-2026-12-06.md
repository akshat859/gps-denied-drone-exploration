# Continuous magnetic heading at Gazebo startup

The first clock-aware coverage attempt reproduced PX4's in-air magnetic
alignment reset as the east-wall opening rose above 1.5 m. This test uses
the inspection world's declared uniform magnetic field to compare the timing
and continuity of the transition to native three-axis magnetic fusion.

In the private SITL build, allow magnetic field-state initialization using
the existing attitude at 1.0–1.4 m estimated height above the floor. Require an
armed flight state, active LiDAR position fusion, healthy native magnetometer
checks, accepted innovations, horizontal speed at or below 0.05 m/s and a
filtered heading innovation at or below 0.035 rad in magnitude. Retain the
existing native alignment path when these conditions are absent. The binary
uses the candidate only in the owned inspection world. The estimator-reset,
clock, transport, and landing limits remain in force.

First fly the unchanged map-authorized 0.5 m clean and diagnostic-loss probe
pair and retain both results. Require a single native magnetic transition
during the vertical launch climb, ULog evidence of three-axis magnetic fusion
before settled hover, zero recorded heading resets during armed motion, and
the original motion, pose, clock, landing, and 1.500 s stop checks on the same
binary. Store all attempts on Ubuntu storage during capture.

If the pair qualifies, retry the existing 24-section reference-layout coverage
sortie with the matched evidence and the 50 retained scan replays. Require the
fresh native startup transition before the first opening move. Independently
score actual flight through landing and its final currently confirmed cells
against the fixed 1,788-cell benchmark, including partial results on abort.
