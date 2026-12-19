# PX4 stdout timing experiment

Declared 4 December 2026 before new captures. Repeat the clean unarmed
measured-LiDAR trial with the prior isolated logger-boundary binary, room,
models, parameters and half-speed setting. Use the ordinary simulator teardown.
Retain the existing admission, freshness and silence checks and strict analysis.
Run two identical instrumented attempts in fresh directories after the tests
pass. Preserve each result and report any failure independently.

Place a timestamp tap around the host reader's existing line iterator. Capture
the time between returning one line and requesting the next, the time each line
request takes, and the subsequent receipt and processing timestamps already
recorded by the supervisor. Sample the kernel pipe's unread bytes about every
5 wall ms without consuming data. Record all lines and occupancy samples up to
the declared capacity, and report any trace loss. Stop the sampler before
closing the original descriptor. No changes to native PX4 or control behavior
are part of this study. The tap and sampler can perturb host timing.

Match estimator and clock diagnostics by source stream, record type and native
host timestamp. Summarize occupancy and report the measured sample spacing.
For reader gaps of at least 50 wall ms, report whether the gap is between line
requests or while awaiting a line, and the occupancy samples during that gap.
Pair active-window emissions with their observed delivery even when delivery
lands after the scoring window. The accompanying controls distinguish a
between-read pause with a full pipe, a read wait with an empty pipe, and a
missing or late diagnostic.

A full observation indicates that the pipe had no spare buffer at that instant.
It does not establish that a particular native write blocked. A sampled empty
pipe does not exclude short full intervals between queries or bytes already in
the text reader's buffer. Without a recurrence of the long fault, report the
new timings as baseline measurements. The earlier failure and the strict
restart gaps remain separate results.
