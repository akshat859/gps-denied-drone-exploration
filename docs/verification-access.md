# When verification restores frontier access

Of 111 completed verification stops, one matched the prediction that
clearing a disputed cell would restore access to multiple frontier
cells. In a separate search, five candidate detours fit the remaining
route budget, but none could see the newly accessible cells from the
verification point itself. The evidence favors keeping the current
planner. No alternate route was flown.

## Recorded outcomes

The replay covers the seven [visibility study](frontier-risk.md)
recordings and all ten [reference flights](reference-series-01.md).
These are separate configurations. The totals describe the archived
decisions and do not change the 4/10 reference result.

| Recording group | Decisions | Completed stops | Target visits | Free on arrival | Free on arrival and final map | No subsequent blocked snapshot after immediate clearance |
|---|---:|---:|---:|---:|---:|---:|
| Seven RAM-backed comparisons | 164 | 48 | 88 | 83 | 80 | 77 |
| Reference series 01 | 223 | 63 | 110 | 95 | 93 | 84 |
| Total | 387 | 111 | 198 | 178 | 173 | 161 |

Arrival means the next snapshot after a completed non-transit hold
within 0.15 m of the goal. A visit counts one blocked target per stop,
including repeat visits. Six immediate clearances had no subsequent
planning decision for checking new views. Final maps include early
terminations. Snapshot persistence does not imply continuous clearance.

For each decision the audit searches reachable, unvisited endpoints
within the remaining budget. It records a potential opening only when
an above-floor frontier has no available view and a rejected sampled
ray lacks exactly one traversable cell. That cell must be blocked with
at least three prior free scans. The ray remains rejected. Recorded
occupancy, motion envelopes and descent checks are unchanged.

After a completed verification the audit examines the new map. For
each immediately cleared target it checks whether removing that cell
alone from the sight-line calculation eliminates every available view
of a frontier. Alternative rays from the same endpoint count. A match
requires the same disputed cell and frontier before and after the
stop. Changes to pose, available rays, other cells and budget can also
affect visibility, so a match cannot prove causation.

| Recording group | Disputed cell observations | Potential opening of at least one frontier | Two or more | Visits to potential openings |
|---|---:|---:|---:|---:|
| RAM-backed comparisons | 3,849 | 92 | 23 | 4 |
| Reference series 01 | 5,537 | 200 | 40 | 5 |

Two of the nine visits matched at least one predicted opening.
On RAM 4105 at checkpoint 14, clearing (11, 7, 2) supported three
viewpoints of **one** frontier, (11, 5, 0). On reference 4107 at
checkpoint 5, clearing (9, 9, 4) supported three viewpoints of
(7, 8, 5) and two of (8, 4, 2). Both frontier cells ended free.
The second was free at checkpoint 7, blocked at 8 and free again
at 9. The verified cell stayed free on subsequent snapshots.
Other views that appeared after a stop without a matching prior
prediction do not count as successful predictions.

## Cost of a deliberate detour

Of 63 disputed cell observations with multiple potential openings,
23 occurred during exploration transit. Five had at least one
eligible verification point within a single section with a route back
to the original goal. The search requires viewpoint diversity, the
existing 729-sample verification check, a positive predicted confirmation
count and enough sections for resumption. None of the 21 eligible
verification viewpoints had even a conditional ray to the associated
frontiers. A second viewpoint was therefore evaluated within one more
section, still using only the original confirmed free space for motion.

The replay maximizes distinct conditional targets at the second point,
then minimizes sections and travel. Each selected route passed independent
geometry checks with 0.250 m minimum extra clearance. Reference cells
and final maps are used only for retrospective scoring.

| Run | Checkpoint | Verification hold (s) | Added travel (m) | Direct / detour sections | Conditional targets | Absent from recorded final free map |
|---|---:|---:|---:|---:|---:|---:|
| Control 4103 | 15 | 4.0 | 5.0 | 4 / 7 | 1 | 1 |
| Control 4105 | 3 | 4.0 | 2.0 | 2 / 3 | 2 | 0 |
| Buffered 4106 | 5 | 5.8 | 4.0 | 2 / 4 | 1 | 0 |
| Reference 4106 | 6 | 6.4 | 4.0 | 2 / 4 | 1 | 0 |
| Reference 4110 | 6 | 6.2 | 4.0 | 2 / 4 | 1 | 0 |

The hold is the verification estimate only. Travel time, mapping pauses
and the second observation hold are additional. On control 4103 the
first leg was 2.00 m to (2.75, 2.25, 1.75) m to check (9, 2, 1).
The second leg climbed 0.50 m for a conditional view of (9, 2, 0).
Resuming the original goal required another 12.50 m. Ten sections
remained. This addresses at most one of the five missing cells needed
to qualify through the identified sight lines. Actual confirmation
would require fresh measurements and route revalidation.

The next useful test is to compare **existing verification stops**
with equally short alternatives that preserve their target set and
hold time. Check whether any alternative also observes other unresolved
cells without consuming another section.

## Reproduce

Run in Bash from the repository root with unused output filenames.

```bash
root=output/gazebo/control-audit
python3 -m gazebo.inspect_verification_access --output "$root/reopen.jsonl" \
  "$root"/ram-{4103,4105,4107} \
  output/gazebo/buffer-audit/ram-{4104,4106} \
  output/gazebo/review-audit/ram-{4106,4107} \
  output/gazebo/reference-series-01/41??
python3 -m gazebo.score_verification_access "$root/reopen.jsonl" \
  --output "$root/reopen-pairs.jsonl"
```
