# Clock-aware hover with a diagnostic-only interruption

Declared before the matched clean and fault captures on 4 December 2026.
Reuse the qualified clean clock-aware simulator controls and independent
reset and pose checks. Freeze one runner, PX4 build, model, world and protocol.
Pass both independent clean flight checks before launching the fault case.

Use the existing stationary hover fault exercise. After four simulation
seconds of settled hover, suppress only the observer's native voter and IMU
diagnostic feed for 450 wall ms. Preserve the raw native console. Leave the
native clock, real LiDAR and PX4 estimator and sensors active. The existing
supervisor must latch, send LAND, and admit no more setpoints or mission
commands. Healthy acquisition-stamped LiDAR updates may continue through
landing. Verify their clock admission and publication exactly as in the clean
flight, and verify external position fusion and local position validity through
touchdown. Require planned logger stop only after disarm.

Keep the original freshness, stop-dispatch, accepted-ACK, mode-transition,
disarm, clearance, tracking and steady-hover limits. Preserve original
independent lifecycle and clocked-pose verdicts and any failed attempt. A
stationary simulated fault landing does not qualify the moving stop test.
