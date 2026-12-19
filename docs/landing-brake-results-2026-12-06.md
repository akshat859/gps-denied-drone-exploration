# Gazebo landing with an integrated stopping position

The previous Gazebo candidate confirmed an actual stop in 1.504 simulation s.
Its last excursion above 0.03 m/s came during a brief reversal. The new
[protocol](landing-brake-protocol-2026-12-06.md) uses the zero-horizontal-velocity
case from the [native component comparison](landing-response-diagnosis-2026-12-01.md).
During AUTO_LAND in the owned simulator, the PX4 smoother generates the stopping
position from the existing trajectory state. The binary retains separate Z
timing, the original descent request and the same trajectory limits.

The simulator build differs from the
[previous candidate](landing-xy-sync-results-2026-12-06.md) in one native source
file, `FlightTaskAuto.cpp`. All 308 tests passed before flight. The test retained
the same room, model, flight configuration, admission limits, 0.5 m segment and
1.500 s stopping deadline. Live capture files were staged on Ubuntu storage.

## Moving-stop qualification

The clean reference passed the original motion and independent clock and pose
scores. It flew 0.5005 m, held at least 0.680 m of extra clearance during mapping
and motion, and matched all 926 LiDAR pose publications to ULog. It landed and
disarmed. Both native markers appeared 12 simulation ms after AUTO_LAND entry.

The matched diagnostic-loss trial reached the planned interruption at
0.05841 m/s. The simulated vehicle confirmed the actual sustained stop in
**1.452 simulation seconds**, 48 ms inside the unchanged 1.500 s limit. Maximum
horizontal displacement after LAND was 0.0265 m. It passed all original motion
checks, including 0.679 m minimum extra clearance and 0.0695 m maximum
time-aligned tracking error. PX4 logged both landing changes 4 simulation ms
after AUTO_LAND entry. All 761 LiDAR pose publications matched ULog, with 87
additional pose updates after mission inhibition. Landing and disarm completed.

The result qualifies this low-speed translating simulator probe and permits
coverage integration. Both recordings and scores remain under
`output/gazebo/landing-brake-*`. A full coverage sortie has its own trajectory,
landing, clock, map and coverage checks.
