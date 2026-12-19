# Gazebo coverage with separate CPU groups

The first coverage attempt using owner-thread clock replies aborted during its
first map build. The qualification trace shows a 104.46 wall ms native
confirmation age with a 100 ms limit. The map build and other bulk processing
share the WSL host with the clock path. This trial tests CPU placement as a
way to give that path more consistent scheduling.

Reuse the passing owner-thread motion pair, binary, room, model, fresh
heading gate, and map replays. On the eight-CPU test host, run Gazebo and bulk
capture on four CPUs, the map worker on one, PX4 on two, and the Python
controller, supervisor and live clock reader on one. Preserve all flight and
clock thresholds and independent checks. Record the placement in the capture
and score the 24-section coverage mission through landing, including any
partial result.
