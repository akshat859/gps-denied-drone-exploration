# Unarmed synchronized odometry — 3 December 2026

The new **experimental ground-test peer preserves measurement time** through
PX4's normal MAVLink TIMESYNC conversion. A clean test matches **42/42** tagged
pose packets, with maximum acquisition-time error **45 microseconds**. A separate
clock-loss test matches **22/22** packets before inhibition, with maximum error
**27 microseconds**, then remains latched after healthy clock recovery.

This qualifies the two declared **unarmed timestamp tests**. It does not integrate
the peer with the airborne adapter, prove native convergence to a live arming gate,
fix the 2.020-second stopping failure, qualify hardware or establish a new coverage
result. The earlier unsynchronized 84-packet test remains a failed timestamp
contract. Production flight files and installed PX4 remain unchanged.

## Clock source and normal native synchronization

`gazebo/simulator_clock_sync.py` reads only `/clock` from the owned simulator
partition. It never reads poses or room geometry. Its remote clock is that actual
observed simulation time **plus a declared five-second epoch**. This different
origin tests whether native conversion really learns an offset; the peer does
not echo an old native request timestamp as current remote time.

The default link had no TIMESYNC stream. The unarmed wrapper now requests native
TIMESYNC messages at 100 Hz through `MAV_CMD_SET_MESSAGE_INTERVAL`. For each native
request, it replies with the latest observed remote-clock value and the original
request token. It skips a request if the observed clock is stale or does not cover
the request within the predeclared 0–8 ms window; it does not extrapolate or invent
a clock reading. All MAVLink writes occur in the ground receive loop. Background
workers read the clock and check silence; they do not write MAVLink.

The native **500 accepted samples**, **RTT below 10 ms** and native outlier/reset
rules remain unchanged. No PX4 source or binary modification is needed. The
learned offset is approximately **-5,000,000 microseconds**, as required by the
remote clock's different epoch.

After the existing 20 simulation-second warmup and at least 600 replies, the
ground guard enters `PROBING`. This means only that unarmed test packets may be
attempted. **Reply count is not live proof of native convergence.** Independent
ULog analysis must show at least 500 eligible native updates before every packet,
the correct clock offset and actual age preservation. Native acceptance evidence
before the first matched packet is 1,259 updates in the clean case and 1,353 in
the clock-loss case.

## Declared acceptance and clean result

Both cases use the same frozen source, binary, world/model, half-speed simulator
and clock protocol. Synthetic packet tags identify each sent packet in ULog;
these small position values are **not LiDAR accuracy or navigation results**.
The ground command wrapper rejects arming, landing and mode-change commands.
No offboard or arming commands are sent, and native status never reports arming.

Before capture, the conversion-error limit is fixed at **8 ms**, accounting for
two 4 ms simulator-clock endpoints; the status-conversion residual limit is one
4 ms tick. No converted measurement may be in the native future. Every sent
packet must match exactly one logged packet. All original flight freshness,
classification and stopping thresholds remain unchanged.

| Clean probe group | Matched packets | Logged native measurement age | Maximum acquisition-time error |
| --- | ---: | ---: | ---: |
| 0 ms test age | 14 | 3.956–3.971 ms | 44 microseconds |
| 40 ms test age | 14 | 43.955–43.971 ms | 45 microseconds |
| 80 ms test age | 14 | 83.956–83.969 ms | 44 microseconds |

Unlike the preceding failed contract, the 40/80 ms ages survive reception. The
roughly additional 4 ms is actual native publication after the tagged acquisition
time; it is not removed to improve the result. All 42 converted sample times are
nonfuture and agree with native synchronization status. There are no ULog dropouts
or clock-reader errors. The native log contains 2,666 eligible synchronization
status records. Reply/status counts at shutdown need not be equal; all pose probes
are flushed and matched before shutdown, and no pose packet is omitted.

Capture: `output/gazebo/synced-odometry-clean-2026-12-03/`.
Independent audit: `output/gazebo/synced-odometry-clean-analysis-2026-12-03/`.

## Clock-loss result and guards

The second case withholds clock observations from the guard for 450 wall ms,
starting three simulation seconds into the six-second probe window. The raw
clock reader continues recording; PX4, the simulator and sensors continue
normally. This is loss of the adapter's clock feed, not a stopped simulator or a
deliberately corrupted native synchronization response.

The 100 wall-ms freshness guard inhibits new probes using stale observations.
The independent 250 wall-ms silence watchdog latches at **250.936 ms** after the
last accepted clock observation, within the predeclared 270 ms observation bound.
No pose packet or synchronization reply is sent after that latch. Many healthy
clock observations arrive after the suppression ends, but they do not clear it.

All **22/22** pose packets sent before inhibition match their ULog records:
eight zero-age probes and seven each at 40/80 ms. Maximum clock conversion error
is 27 microseconds. Native ages of the 40/80 ms groups are 43.975–43.998 ms and
83.976–83.999 ms. There are no native ULog dropouts or clock-reader errors.

The planned halfway interruption shortens the available probe window. Before
that capture, the analysis plan declares minimum evidence of 15 packets / five
per age group, compared with 30 / ten per group in the full clean window. **Every
sent packet must still match**, and the conversion, freshness and native
convergence requirements remain identical. The declaration is retained in
`output/gazebo/synced-odometry-analysis-plan-2026-12-03/protocol.json`.

Capture: `output/gazebo/synced-odometry-clock-silence-2026-12-03/`.
Independent audit: `output/gazebo/synced-odometry-clock-silence-analysis-2026-12-03/`.

All **84 focused tests pass**, including nine new tests for actual observed clock
use, warmup, permanent loss inhibition, clock rewind, peer restart, unchanged
valid acquisition times, stale/future rejection and duplicate-clock freshness.
Clock rewind and peer restart currently have unit coverage; actual native process
restart and world-clock rewind have not been exercised live in this experiment.

## Next integration and preserved project goals

Next provide **live native synchronization confirmation** and connect the clock
guard to the opt-in lifecycle's arming/route inhibition. Preserve the single
MAVLink writer and independent stop path. Log acquisition, converted sample,
receipt, peer/session and synchronization evidence separately. Sending 600
replies must not be sufficient to arm. Clock loss, rewind, peer/native restart or
invalid measurement time must inhibit work without automatic reopening.

Qualify this integration unarmed, including actual restart/loss cases, before a
new matched clean/moving-interruption pair. Only that later flight evidence can
show whether corrected measurement time improves physical stopping. This peer
uses a shared simulator timebase with a constant epoch offset; it does not qualify
independent hardware clocks, clock-rate drift or onboard integration.

The 1.5-second physical stop deadline, 0.03 m/s / 0.5 s dwell, 0.150 m motion and
tracking bounds, 0.65 m confirmed flight/descent envelope, classification evidence
and 24-section mission budget remain fixed. Maximize honest current coverage,
with consistent 99%+ as the floor and the denominator fixed at **1,788 cells**.
Best original passing coverage remains **1,785/1,788 (99.83%)**, without recertifying
historical flights against the new time contract. Neural decision acceleration,
higher safe speed and later recognition/cooperative tracking remain later phases.

Integrity validation and the source archive are in
`output/gazebo/synced-odometry-evidence-2026-12-03/`. The artifact manifest indexes
raw recording bytes; the ZIP contains source, protocols and diagnostic reports,
not all large recordings. Preserve the full project including ignored `output/`.
The original failed captures, scores, prior archives and handoff prompt remain
intact. No candidate is promoted to the production flight runner.
