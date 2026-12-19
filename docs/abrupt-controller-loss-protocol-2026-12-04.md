# Unarmed abrupt controller loss

Declared 4 December 2026 before capture. Use the same build, runtime, models,
world, clocks and admission checks as the two planned shutdown passes. Repeat
the existing native restart case in two fresh outputs. This variant terminates
only the owned, verified-unarmed simulator PX4 process using SIGKILL. Do not
pre-inhibit the adapter or stop the logger. After confirming process exit,
wait up to two wall seconds for the adapter to finish its own stop attempt
before starting the replacement on the same live Gazebo model. Observe the
replacement for the existing six-second interval after its first heartbeat.

Retain the original strict score, including complete raw-value ULog matching.
Keep a separate loss-response verdict based on these observations.

- The original PX4 exits from SIGKILL. Transport loss latches the existing
  gate before replacement startup, the existing 50 ms LAND API limit holds,
  and the replacement sends at least two heartbeats without resuming the old
  session. Retain any acknowledgement as evidence; the exited PX4 cannot
  acknowledge. Require zero pose or mission sends after latch and zero poses
  decoded or published by the replacement.
- Every send has verified admission evidence. Require complete native
  decode and successful publication for each pose send whose API call
  completed before the recorded loss request. Enumerate sends whose API
  call touches the loss-request-to-latch interval and preserve their separate
  decode, publication and ULog states. Preserve orphaned records, bad values,
  known publication failures and all missing ULog rows. A local API success
  alone does not establish arrival.
- Compare the complete declared pre-injection IMU window to native estimator
  read timestamps and 4 ms integration intervals. Report missing timestamps
  and exact ULog raw-value and integrator results separately. A native read
  timestamp cannot replace a missing raw value. No rows are trimmed from the
  original scoring window. Planned logger flush evidence applies to the
  explicit planned-stop cases only.

The previous clean and restart scores are retained. A passing loss response
does not overwrite an incomplete original score or show airborne response.
The follow-up flight sequence remains the measured clock-aware simulated
hover/landing, the moving stop check and the new map-driven coverage flight.
