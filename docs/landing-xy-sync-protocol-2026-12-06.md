# Landing-only horizontal trajectory synchronization

Declared on 6 December 2026 before simulator capture. In the preceding
clock-aware motion test, the native velocity and reconstructed position-loop
requests settled in under one second. The model still moved past the 1.5 s
deadline. The earlier native component study shows that synchronizing descent
with horizontal motion can stretch the horizontal request. Its ideal tracking
result motivates a focused simulator comparison.

Build one isolated SITL candidate. Keep X and Y synchronized during AUTO_LAND
while running the existing vertical trajectory on its own timing. Retain the
same landing target, gains, velocity, acceleration and jerk limits, command
timing and pose admission. Leave other modes on the original three-axis
timing. Record a native marker during the actual landing transition.

Use the same local world, model, Linux-staged capture, clock-aware controller,
map gate, 0.5 m segment, 12 s ramp and 0.0625 m/s peak setpoint as in the
previous staged pair. Require a passing clean reference with this binary and
original motion, clock and landing checks before the matched intentional
diagnostic loss. The fault remains observer-only during actual translation.
Keep the 1.5 simulation-second stop deadline, 0.03 m/s speed threshold, 0.5 s
dwell, minimum pre-command speed, 0.15 m displacement and clearance checks.
Score truth independently. A faster trajectory request alone does not pass.
Preserve the original failure scores, and compare results without changing
the coverage benchmark or running a map-driven coverage flight yet.
