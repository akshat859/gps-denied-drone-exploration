# Can we predict when a frontier will lose its last view?

The current map flagged both floor cells that lost visibility at
checkpoint 15 on control 4103. Across seven recordings, however, only
25 of 1,411 warnings based on shared sight lines preceded a loss at the
next decision. Keep the current flight planner. The replay offers little
evidence that spending extra sections on these warnings would improve
final coverage.

## What the warning measures

The experiment used the same seven [frontier access recordings](floor-junction.md#frontier-access-on-4103),
including qualifying buffered 4104 and review 4106. There were 164
planning decisions and 157 consecutive pairs within flights. Each
eligible observation is one nonnegative-height frontier cell at one
decision with at least one reachable, unvisited viewpoint in budget.
Cells can appear repeatedly. A loss means the cell is still a frontier
at the next decision but has no predicted view even with the route
budget and visit exclusions removed. A cell resolved by the next scan
does not count as lost. The final decision per flight has no successor
and is excluded from these rates.

The detector uses only the current request and snapshot. It takes one
successful LiDAR ray and tests each free cell along it by temporarily
removing that cell from the visibility calculation. Any alternate ray
or eligible endpoint that still sees the target disproves dependence.
Routes stay fixed during this test. No recorded map is modified.

| Screen | Cell observations | Next losses | Loss rate |
|---|---:|---:|---:|
| All eligible | 6,996 | 54 | 0.77% |
| Depends on at least one individual free cell | 4,226 | 53 | 1.25% |
| A required cell has fewer than 30 free scans | 2,227 | 29 | 1.30% |
| A required cell has a recorded return | 198 | 9 | 4.55% |
| Either warning | 2,339 | 33 | 1.41% |
| Same warning cell required by at least two targets | 1,411 | 25 | 1.77% |

The rows overlap. Thirty scans is an experimental warning threshold.
Neither it nor the presence of a return overrides the mapper's current
classification. Earlier returns gave the highest observed loss rate but
missed 45 of 54 losses. The shared rule was explored after seeing 4103.
Excluding that flight, 19 of 1,204 shared warnings preceded a loss.
These observations are correlated and come from a single layout.

## Costs of acting on the warnings

During exploration transit, each rule considers one local section and
checks an onward path to the original goal. It excludes targets already
assigned to that goal or visible at the planned intermediate endpoint.
It maximizes flagged targets, then minimizes added distance and local
travel. The scorer reconstructs both routes, checks swept and descent
clearance, and charges the conservative section budget separately for
each leg. Reference geometry is used only in scoring.

| Rule | Proposals | Target visits | Extra travel | Extra sections | Reference targets losing visibility next |
|---|---:|---:|---:|---:|---:|
| Either warning | 37 | 92 | 65 m | 29 | 0 |
| Shared warning | 28 | 56 | 39 m | 24 | 2 |
| Equal-distance transit swap | 4 | 5 | 0 m | 0 | 0 |

Totals sum independent alternatives on frozen maps. They cannot be
added to a single flight. All 69 proposals passed the offline checks
with at least 0.248 m extra clearance. On the two qualifying controls
the shared rule proposed eight stops costing ten extra meters and seven
extra sections in total. None of those targets lost visibility next.

On 4103 at checkpoint 14, cell (9, 2, 1) had 15 free scans and no
returns. The shared rule chose a 1.00 m leg to (1.75, 1.75, 1.75) m
for a view of (9, 2, 0). Continuing 13.50 m to the original goal
would cost seven sections versus five directly, with eleven available.
The other shared warning that matched a subsequent reference loss was
on buffered 4106 at checkpoint 5. It required five extra meters and
two extra sections. Neither proposal establishes a retained gain.

The transit swap keeps both leg lengths unchanged, preserves all
predicted nonnegative frontier views at the intermediate endpoint, and
requires at least one additional target outside the original goal set.
The five additional targets were all reference-free. None was free at
the following snapshot on the recorded routes, but all five were free
by the final map. Earlier visibility could change subsequent choices.
Only a new closed-loop experiment could measure that effect.

## Reproduce in the local archive

First generate one access file per flight with the command from the
[frontier replay](floor-junction.md#reproduce-the-frontier-replay), named
`access-AUDIT-ram-SEED.jsonl` in the directory below. Use fresh
filenames for both study outputs. Run from the repository root in Bash.

```bash
root=output/gazebo/control-audit
python3 -m gazebo.inspect_frontier_risk --output "$root/risk-transit.jsonl" \
  "$root"/ram-{4103,4105,4107}/flight \
  output/gazebo/buffer-audit/ram-{4104,4106}/flight \
  output/gazebo/review-audit/ram-{4106,4107}/flight
python3 -m gazebo.score_frontier_risk "$root/risk-transit.jsonl" "$root" \
  --output "$root/transit-score.jsonl"
```

The next question is whether a route can verify a disputed cell that
blocks several views and then recover those views within the budget.
Start with recorded verification outcomes and require evidence that
clearance persists before considering a live change.
