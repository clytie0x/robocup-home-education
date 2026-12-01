# Speed study run evidence

Times are local to the laptop (ICT) and come from the original log and CSV
file times. Each interval is measured from log creation to the last write
of the result CSV.

| Split | Log created | CSV written | Wall time | Python simulations |
|---|---|---|---:|---:|
| Development | 2026-12-02 00:19:51 | 00:46:23 | 1,592.3 s | 960 |
| Held-out | 2026-12-02 00:46:38 | 00:56:01 | 562.6 s | 360 |

The development CSV has 1,080 rows. In the 60 Eindhoven baseline cells the
robot never reached the return step, where either alternative first differs.
The runner reused each of those cells for both alternatives. That accounts
for 120 rows without another simulation.

The development summary was written at 00:46:38.689 ICT. The held-out log
was created at 00:46:38.695 ICT. The launcher printed
`Frozen test policy current` after `summarize.py --winner-only` and before
running the held-out command. Both commands printed `360/360 cells`.

The source tree at both invocations was
`a13a0ea8b67bd8bd59454f99af20ef810fdaef20` from `4ba5d46`. The worktree
was created at the earlier test branch, with the same `hmc/src` tree.
It ran the adapter from `d6ee825`. The analysis script was committed during
development before the CSV arrived, using the method locked in
[the protocol](protocol.md).

The ideal adapter and cutoff smoke tests reported `2 passed in 14.69s`.
The independent method review ran the ideal adapter case alone and reported
`1 passed in 3.99s`. Its first pytest invocation could not find a usable
temporary directory. The retry with `-s` passed.

The second review recomputed totals from both frozen CSVs. It found 184,350
points in 360 development cells per policy and 184,500 points in 360 held-out
cells. All 360 development rows per policy match their paired baseline,
excluding the policy name. All three development contacts occurred at
Portugal Open seed 1, one per bag. The held-out results recorded no contacts.
The review also checked the 300.0 s cutoff and nonoverlapping seed ranges.
