"""Compare the stock 300 s HMC simulation with an extended diagnostic replay."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch

import benchmark
import delay_probe
import pulse_probe
from hmc import task
from hmc.maps import MAPS
from hmc.scoresheet import BONUS, MAIN, MAX_TOTAL, ROWS

GUARD_S = 1200.0
SCORE_ROWS = tuple(row.key for row in ROWS if row.group in (MAIN, BONUS))


def run_pair(job):
    case, out = job
    policy = case[3]
    stock_run = benchmark.run_scenario
    results = {}
    for mode, limit in (("official", task.TIME_LIMIT), ("diagnostic", GUARD_S)):
        def capture(*args, **kwargs):
            result = stock_run(*args, **kwargs)
            results[mode] = result
            return result

        with patch.object(task, "TIME_LIMIT", limit), patch.object(benchmark, "run_scenario", capture):
            target = out / mode
            if policy == "pulse":
                row = pulse_probe.run_pulse((case, None, target))
            elif policy == "clearance":
                row = delay_probe.experiment((case, target))
            else:
                row = benchmark.run_one((case, None, target))
        result = results[mode]
        counts = result.sheet.counts
        row.pop("qualified", None)
        row.update(
            mode=mode,
            stop_reason=("diagnostic_guard" if mode == "diagnostic" and row["state"] == "timeout"
                         else row["state"]),
            last_active_state=next(s.value for _, s in reversed(result.task.history)
                                   if s != task.State.TIMEOUT),
            main_and_bonus={key: counts.get(key, 0) for key in SCORE_ROWS},
            missing_rows=[key for key in SCORE_ROWS if not counts.get(key)],
            penalties={key: count for key, count in counts.items() if key not in SCORE_ROWS},
            stage_times=[[round(t, 3), s.value] for t, s in result.task.history],
        )
        row["full_no_contact"] = (row["state"] == "done" and row["score"] == MAX_TOTAL
                                  and not row["missing_rows"] and not row["contact_steps"])
        results[mode + "_row"] = row

    # The extended clock must not change any recorded pre-deadline behavior.
    clipped = lambda r: [row for row in r.rows if row["state"] != "timeout"
                         and float(row["time"]) <= task.TIME_LIMIT]
    if clipped(results["official"]) != clipped(results["diagnostic"]):
        raise AssertionError(f"Clock comparison diverged before the deadline: {case}")
    return [results["official_row"], results["diagnostic_row"]]


def cases():
    for layout in sorted(MAPS):
        yield "ideal", layout, 0, "legacy", "python"
        for profile, seed in (("measured", 0), ("stress", 43), ("stress", 149)):
            for policy in ("legacy", "pulse", "clearance"):
                yield profile, layout, seed, policy, "python"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=4, choices=range(1, 9))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = [row for pair in pool.map(run_pair, ((case, args.out) for case in cases()))
                for row in pair]
    if any(not row["full_no_contact"] for row in rows if row["profile"] == "ideal"):
        raise AssertionError("Ideal positive control did not pass")
    (args.out / "clock-comparison.json").write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    for mode in ("official", "diagnostic"):
        for profile in ("ideal", "measured", "stress"):
            group = [r for r in rows if r["mode"] == mode and r["profile"] == profile]
            print(mode, profile, len(group), "best", max(r["score"] for r in group),
                  "done", sum(r["state"] == "done" for r in group),
                  "full_no_contact", sum(r["full_no_contact"] for r in group),
                  "guard", sum(r["stop_reason"] == "diagnostic_guard" for r in group))


if __name__ == "__main__":
    main()
