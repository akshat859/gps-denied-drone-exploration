# Combined ground evidence after abrupt controller loss

Declared 4 December 2026 before two fresh abrupt-loss captures. The prior
exact-IMU experiment proved that its independent records persist after PX4
process loss. In the first repeat, one valid native pose was absent from ULog.
In the second, one local send made after the stop request lacked native receive
evidence. Those runs retain their original verdicts.

Use the same native binary, models, world, settings, controller and fault runner.
Require the separately qualified exact-value clean baseline with matching
configuration. Run two fresh unarmed captures. Preserve the original strict
ULog result, the admission and fault-response audits, and the exact-IMU audit.
Only the ULog pose completeness, its dependent pose error check and the ULog
IMU completeness check can differ in the separate combined evidence verdict.

For every pose send entered before the process-loss request, require valid
native decode and publication lineage. Verify the 150 mm accuracy bound
directly against the recorded simulator trajectory at the measurement's true
acquisition time. Apply the same acquisition-age and conversion requirements
as before. Audit any additional successful native publication the same way.
Any request that entered between the loss request and the latch can be reported
as unconfirmed using its exact timestamps and native stage evidence. Never
score it as delivered. A pre-request send that spans the request still needs
complete native evidence. No mission or pose send may escape the latch.

Require all source raw IMU values, timestamps, native publications, estimator
reads and integration intervals through the original declared IMU window.
Compare all overlap with ULog, list omissions, and reject any disagreement.
This checks whether native evidence covers the original pre-loss interval even
when the abruptly interrupted ULog writer leaves an incomplete file. It does
not change any original raw-file verdict or qualify airborne controller loss.
