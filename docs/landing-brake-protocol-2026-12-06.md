# Gazebo landing with a zero horizontal velocity target

The previous isolated candidate confirmed the actual stop at 1.504 simulation s.
After the first drop below 0.03 m/s, the model reversed northward velocity and
briefly exceeded the limit again. The native component comparison had already
tested both a position return and a zero-velocity request. This trial compares
the latter against the retained landing-only synchronization candidate in
Gazebo. The change is compiled only into the private SITL candidate and is
applied only in AUTO_LAND for the owned simulator partition.

Keep separate Z timing, all trajectory and controller limits, descent, and
entry state. During AUTO_LAND, pass the existing smoother a zero XY velocity
request with no fixed XY position target. The smoother still generates a
position trajectory from the existing state under its native constraints. Two
native markers verify that both experimental paths ran at landing entry.

Run the same native-storage staged 0.5 m segment with its 12 s ramp and
0.0625 m/s peak setpoint, the same simulator model and all previous clock, pose,
clearance and map admission checks. Score a clean flight first and require both
native markers and the original motion and clock scores. Then inject only the
same diagnostic loss while moving. The criteria remain 1.500 simulation seconds
from native LAND receipt for 0.5 s at actual horizontal speed at or below
0.03 m/s, and no more than 0.15 m of horizontal displacement after the command.
Require confirmed descent and disarm. Preserve all flight attempts, including
aborts before injection. If a qualified fault passes, proceed to the coverage
adapter and replay gates in the handoff before a fresh coverage attempt.
