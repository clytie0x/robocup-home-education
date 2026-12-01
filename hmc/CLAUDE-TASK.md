# Task for Claude Code: Help Me Carry (Python)

Read `docs/reference/README.md` first. The full original task is in `docs/reference/original-prompt.md`.

The simulation and shared decision code live in `hmc/`. The hardware stack lives in `base/`.
Read [the current rules](AGENTS.md) and [the work log](WORKLOG.md) before editing.

## Status on 2026-12-02

Slices 1 and 2 are in main. The Pi console imports `hmc.flow.HmcFlow`. Start with
[the field record](../base/docs/field-results.md) for the version and on-site checks. Keep
the slice 2 evidence at [its original location](docs/evidence/help-me-carry-slice2/).

## Historical snapshot from 2026-11-12 21:40 (Asia/Bangkok)

- Slice 1 (615 of 1115) is on `feature/help-me-carry-slice1`, three commits on top of `main`, not pushed.
- Slice 2 is on `feature/help-me-carry-slice2`, which branches from slice 1. It adds the four obstacles, the crowd, the queue, walls that block the view, and five maps traced from the official Carry My Luggage maps (`--map`). `pytest` gives `82 passed`. `python -m hmc.run` ends in state `done` with 1115 of 1115 on all six maps and all three bags.
- `docs/evidence/help-me-carry-slice2/` holds the slice 2 outputs, the logs and `SHA256SUMS`.
- Still to do:
  - Push the branches and open PRs to `main`. The user has not approved this yet.
  - Check that CI passes on GitHub. It has not run yet.
