# Measured clock-aware simulated hover and landing

Declared 4 December 2026 before flight. Use the preserved isolated PX4 build
and model from the two matched passing combined ground audits. Run the
existing supervised stationary lifecycle in the owned local simulator. Begin
with the clean case. Keep GPS fusion disabled, feed actual acquisition-stamped
LiDAR positions, and require the native clock, simulator clock and independent
estimator reset streams to be ready before arming. The final send gate must
check both clocks and verify matching, fresh reset counters again at arming.

Use the previously declared 1.25 m climb, 8 simulation-second settled hold,
normal landing and heartbeat-confirmed disarm. Keep the 0.150 m clearance
and tracking requirements, 100 ms diagnostic freshness, 250 ms silence, and
zero estimator resets during active supervision. Keep the original pose age
and conversion bounds at 180 simulation ms and 8 ms. The existing supervisor
LAND request remains the response to an unexpected fault. Preserve any
aborted attempt. After disarm, close guarded sends and request the planned
logger stop.

Score the capture with the original independent lifecycle analyzer. Also verify
clock admission for all setpoints and mode/arm commands, the final reset check,
and exact native decode, publication and ULog evidence for the LiDAR poses.
Keep the steady-hover and floor-contact phases separate as before. This first
stage is the normal hover and landing case. A deliberate airborne fault run
requires a passing clock-aware clean case under matched controls. Moving stop
and fresh coverage remain later simulator stages.
