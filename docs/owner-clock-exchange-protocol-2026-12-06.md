# Local Gazebo owner-thread clock exchange

The two heading-qualified coverage sorties stopped around gaps of 122.39 and
110.71 wall ms between native clock confirmations. PX4's console contained
no intermediate native status rows, including high-RTT rejects. The previous
adapter drops a request when the independent Gazebo observation is behind the
native timestamp. It queues valid replies behind ordinary writes. The existing
logs do not identify which event occurred for each missing confirmation.

Use a single pending request on the existing MAVLink owner thread. When the
independent Gazebo observation is behind a request, check again for up to 10
wall ms. Send an eligible reply directly from the owner, using the actual
observed simulator timestamp plus the existing epoch. Discard superseded,
expired and out-of-window requests. PX4's 10 ms RTT check, native convergence,
clock and pose ages, rewind/silence latches and final mission-command admission
remain in force. Record exchange outcomes and transport qualification changes.

Use the same qualified heading and landing binary, world, model and controller
settings. Run the matched clean and diagnostic-loss 0.5 m probe pair first and
require the original motion, heading, clock, pose and landing scores. After
the pair qualifies, run the 24-section coverage mission with the same exchange
code and the original replay prerequisite, and independently score the result.
