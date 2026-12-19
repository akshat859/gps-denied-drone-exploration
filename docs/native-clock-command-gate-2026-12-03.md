# Native clock confirmation and command gates — 3 December 2026

The opt-in command adapter now requires **live confirmation from PX4's native
TIMESYNC filter**, a fresh observed clock and the existing healthy IMU supervisor.
The corrected clean, native-confirmation-loss and actual clock-reader-restart
cases pass their **unarmed** independent audits. All **685/685 transmitted pose
packets** match ULog, with maximum acquisition-time conversion error
**132 microseconds**. All **98 focused tests pass**.

No airborne or hardware run is performed. Actual arming stays disabled; arming
admission is tested with a fake transport, while real unarmed trials exercise
inherited setpoint pumping and route-entry inhibition. The moving physical-stop
failure remains unresolved. The historical production runner is not promoted.

## Direct native evidence, not reply count

A separate normal PX4 build retains the previous candidate's eight changed
IMU/queue/diagnostic sources byte for byte and adds one diagnostic-only change to
`src/lib/timesync/Timesync.cpp`. After the actual native update, it emits session,
sequence, native convergence, offset, RTT and independent monotonic-host time.
Removing the added diagnostic include/helper and emitter reproduces the installed
Timesync source exactly. Its convergence, filtering, RTT rejection and conversion
calculations are unchanged; the installed PX4 tree and binary are untouched.

The private executable is
`output/gazebo/native-clock-confirmation-build-2026-12-03/bin/px4`, SHA-256
`ef42caf38ecd2418affe2976899a1bb0ae3512926b25e329de460c3dd29dd344`.
Build commands, logs, patch, nine source snapshots, 64-entry generated queue
headers and private runtime are preserved with it.

The peer still reads only the owned simulator `/clock` and uses a five-second
remote epoch. `NativeClockGate` requires the native convergence flag, at least
500 accepted native updates, the expected offset within the predeclared 8 ms
bound and fresh confirmation. Merely sending 600 replies does not open command
access. Session change, sequence rewind, lost convergence, invalid conversion,
stale delivery or silence inhibit access and latch faults.

A native high-RTT rejection does not falsely invalidate the previously accepted
clock or refresh its age. Only an accepted advancing native sequence refreshes
the confirmation. The native 10 ms RTT rule is unchanged. This distinction was
found and corrected before the passing integrated runs.

## Queue, route and measurement admission

`ClockCommandTransport` joins this native confirmation with the observed-clock
guard and existing IMU gate. The optional admission hook in `SupervisedTransport`
checks both queue entry and actual transmission. Route entry also rechecks it;
a previously OPEN label is insufficient after confirmation expires. The normal
adapter retains its existing behavior when the optional hook is absent.

The single MAVLink owner remains the only writer. Heartbeat and normal TIMESYNC
traffic remain available for synchronization; neither grants mission access.
Timestamped pose feeding requires fresh clock conversion, and invalid future or
older-than-180-ms acquisition times are rejected. The unarmed synthetic feed
begins only after native convergence, before the existing 20-second IMU warmup
ends, so initial external-position alignment can settle before the study opens.

The synthetic measurements have a declared 4 ms acquisition lag plus 0/40/80 ms
extra ages. They are ground protocol probes, not real LiDAR positions or a new
navigation-accuracy result. Ground setpoints remain at zero, with no arming or
offboard-mode command. No planner-selected route or coverage mission is flown.

## Independent results

| Corrected unarmed case | Pose packets matched | Actual setpoint writes | Maximum pose-time error | Fault-to-LAND API | Accepted ACK after API |
| --- | ---: | ---: | ---: | ---: | ---: |
| Clean | 341/341 | 199 | 132 microseconds | — | — |
| Native confirmation withheld | 172/172 | 31 | 65 microseconds | 0.296 ms | 24.994 ms |
| Owned clock reader restarted | 172/172 | 32 | 85 microseconds | 1.741 ms | 20.910 ms |

Each passing case preserves all native clock and IMU diagnostics, drains the
bounded asynchronous audit queue, has zero native ULog dropouts and independently
matches all **5,001 raw IMU source packets** during its active window through raw
publication, integration and estimator input. Every actual mission/setpoint write
has fresh converged native confirmation and occurs after IMU activation.

The confirmation-loss case withholds only the clock-confirmation diagnostic feed
for 450 wall ms, three simulation seconds after the combined gate opens. Actual
TIMESYNC and sensor input continue. The accepted-update silence watchdog latches
at **251.881 ms**, within the unchanged 250 ms threshold plus the predeclared
270 ms observation bound. Mission and pose writes cease, route entries are
rejected, and returning healthy native confirmations cannot reopen the session.

An estimator reset is subsequently reported **861.451 ms after** this clock fault,
after pose feeding has stopped. It is preserved as a later event, not hidden or
classified as the injected first fault. This experiment does not qualify airborne
landing with lost navigation. Original moving-response tests keep their separate
requirement for healthy navigation throughout their diagnostic-loss scenario.

The reader-restart case SIGINTs only the owned `/clock` subscriber process. EOF
latches `clock_transport_closed`; a newly started, healthy subscriber supplies
many later clock observations but cannot reopen the gate. This is an actual
reader-process restart, not merely an injected Boolean. Native PX4 process
session change and clock rewind remain unit-tested rather than live restart
qualifications in this experiment.

Captures and scores:

- `output/gazebo/native-clock-gate-clean-2026-12-03-v2/` and
  `native-clock-gate-clean-analysis-2026-12-03-v3/`.
- `output/gazebo/native-clock-gate-confirmation-silence-2026-12-03/` and its
  corresponding `*-analysis-*` folder.
- `output/gazebo/native-clock-gate-reader-restart-2026-12-03/` and its
  corresponding `*-analysis-*` folder.

## Preserved failures and scope correction

The first integrated clean run remains unqualified. Its observer incorrectly
treated a native-rejected 12 ms RTT reply as an invalid conversion, even though
the native filter retained a valid converged offset. The gate failed closed,
blocked all 200 attempted mission setpoints and dispatched one unarmed stop.
That capture also omitted the visual-odometry and TIMESYNC-status logger topics
needed for the full packet audit. Its source, raw data and explicit failure record
remain in `native-clock-gate-clean-2026-12-03/`.

The corrected clean capture's first validator then required the transport label
to remain OPEN after the declared study and its logging tail. Native confirmation
processing intentionally ends at study closure, so the unscored tail expires to
WARMUP. The original failed validator output is preserved. The separate final
audit verifies native confirmation and clock freshness **at recorded study
closure**, while retaining every packet, IMU, gate and timing check. It does not
rescore or overwrite the original result.

The final 98 tests include native convergence versus peer reply count, native
session/reset handling, rejected RTT semantics, freshness at route entry, an arm
blocked despite an OPEN base gate, independence of the IMU prerequisite and a
queued message discarded when admission expires before transmission. The real
unarmed cases never send an arming request; they do not prove actual arm/takeoff
or airborne mode transitions.

## Next work and preserved goals

Next adapt the existing **real LiDAR lifecycle** to this clock-aware transport.
The unarmed observer in this experiment deliberately generates synthetic poses
and must not be used unchanged for an airborne mission. Preserve the measured
scan acquisition time, add the remote clock epoch only at the transport boundary,
and record acquisition, native conversion, receipt and session evidence separately.
Verify native-process restart and clock-rewind behavior end to end while unarmed.

Only then qualify a clean airborne lifecycle and repeat the original translating
diagnostic-loss trial with healthy navigation. Keep its **1.5 s stop-confirmation
deadline**, 0.03 m/s / 0.5 s dwell, 0.150 m displacement/tracking/clearance limits,
confirmed 0.65 m flight/descent envelopes and sensor/diagnostic freshness checks.
The fixed **1,788-cell** denominator, classification evidence, negative beam
regression and 24-section mission budget remain unchanged. Consistent 99%+ is the
floor; continue maximizing honest current confirmations within those limits.
Best original passing coverage remains **1,785/1,788 (99.83%)**, without recertifying
historical flights against this new clock contract.

Integrity validation and source archive:
`output/gazebo/native-clock-gate-evidence-2026-12-03/`. The manifest hashes the
retained raw recordings; the ZIP contains source and diagnostic reports, not all
large recording bytes. Preserve the whole project including `output/`. Production
files, installed PX4, prior archives and the handoff prompt remain intact.
