# Help Me Carry speed study results

[Protocol](protocol.md) locked the rules, policies and seed sets before the
development run. The outcome is a simulation result about queue choices in
the ladder's `Task`. The Pi executive `HmcFlow` gates a few transitions in
the adapter. Its full deployed behavior and the current hardware versions
were outside the measurement.

## Held-out baseline

| Policy | Cells | Score mean [95% CI] | Timeouts | Contact episodes |
|---|---:|---:|---:|---:|
| current | 360 | 512.50 [512.50, 512.50] | 360/360 (100.00 [100.00, 100.00]%) | 0 (0.0000 [0.0000, 0.0000] per run) |

The 360 runs cover six maps and three bags at each of 20 held-out seeds.
The three bags gave identical outcomes within each of the 120 map/seed
groups. The return step was reached in 300 cells, but none earned the
re-reach or queue row. The clock reported 300.0 s in every run.
The score, timeout and contact intervals all collapsed because the
20 seed blocks gave the same means. The bootstrap holds the maps fixed.
These intervals do not describe variation across maps or predict field outcomes.

### Scores by map

- bangkok2022: 60 runs at 615 points
- bordeaux2023: 60 runs at 615 points
- default: 60 runs at 615 points
- eindhoven2024: 60 runs at 0 points
- germanopen2024: 60 runs at 615 points
- portugalopen2024: 60 runs at 615 points

## Development screening

| Policy | Cells | Score mean [95% CI] | Timeouts | Contact episodes |
|---|---:|---:|---:|---:|
| current | 360 | 512.08 [511.25, 512.50] | 360/360 (100.00 [100.00, 100.00]%) | 3 (0.0083 [0.0000, 0.0250] per run) |
| skip-queue | 360 | 512.08 [511.25, 512.50] | 360/360 (100.00 [100.00, 100.00]%) | 3 (0.0083 [0.0000, 0.0250] per run) |
| budget-queue | 360 | 512.08 [511.25, 512.50] | 360/360 (100.00 [100.00, 100.00]%) | 3 (0.0083 [0.0000, 0.0250] per run) |

Both queue policies had a paired mean score difference of 0.00 points,
95% seed-block bootstrap interval [0.00, 0.00]. The paired differences in
timeouts and contacts were also zero. All 20 signed-rank inputs were zero,
so there was no nonzero rank or symmetry to test and no Wilcoxon p-value.
The protocol selected no alternative for the held-out run. The runs that
started returning were still in `RETURNING` at the cutoff. The study
cannot tell whether a queue choice would matter with enough time to
reach the queue and earn bonus points. These are development diagnostics.

## Method review

Claude independently reran the ideal adapter smoke check (1 passed in 3.99 s).
It identified a scope limit in the protocol's production decision rule.
The study switches off both walking-queue and stationary line-up behavior in
`Task._return`. The Pi's `run_follow._return` uses the walking queue and has
no stationary line-up branch. The adapter also scripts the operator, uses
the simulator for manipulation and does not simulate an assisted handover.
No row in either split ended in `HANDOVER`. The measured comparison cannot
authorize an executive change on the Pi. The deployed scoring question
requires a validated Pi/Jetson stand-in or logged field runs.

## Reproduce

The runs used Windows Python 3.13.17. The simulation source measured here is
the `hmc/src` tree from `4ba5d46` (also the source tree in the development
run's worktree `d6ee825`). The tree object ID was `a13a0ea8b67bd8bd59454f99af20ef810fdaef20`.
Use that source for the two runs and the evidence directory from this commit
for the harness. From PowerShell, after setting `$runFolder` to a new
directory outside the repository. [Run evidence](run-evidence.md) records
the observed start and finish, the winner selection and the independently
recomputed checks.

```powershell
git worktree add --detach "$runFolder/source" 4ba5d46
$env:PYTHONPATH = "$runFolder/source/hmc/src"
$study = "hmc/docs/evidence/hmc-speed-012"
python "$study/study.py" dev "$runFolder/dev.csv" --workers 12
$winner = python "$study/summarize.py" "$runFolder/dev.csv" --winner-only
python "$study/summarize.py" "$runFolder/dev.csv" > "$runFolder/dev-summary.json"
python "$study/study.py" test "$runFolder/test.csv" --winner $winner --workers 16
python "$study/summarize.py" "$runFolder/test.csv" > "$runFolder/test-summary.json"
```

The raw writer uses CRLF. The committed files use LF; normalize the line
endings before comparing hashes in `SHA256SUMS`. The CSV files contain
every cell. Seed ranges, contact definition and bootstrap sampling are in
[the protocol](protocol.md).
