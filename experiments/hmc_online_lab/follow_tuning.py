"""Isolated follow-gap sensitivity on the two shortest shipped courses."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import benchmark
import delay_probe


SETTINGS = {
    "control": (0.0, 4.0, 2.5),
    "earlier_resume": (0.0, 4.0, 3.4),
    "resume_with_hysteresis": (0.10, 4.0, 3.4),
}


def compare(job):
    case, name, out = job
    old = benchmark.run_scenario

    def replay(*args, on_step, **kw):
        def observe(world, task):
            task.follower.restart_gap, task.follower.wait_gap, task.follower.go_on_gap = SETTINGS[name]
            on_step(world, task)
        return old(*args, on_step=observe, **kw)

    benchmark.run_scenario = replay
    try:
        return dict(delay_probe.experiment((case, out)), tuning=name)
    finally:
        benchmark.run_scenario = old


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", required=True, type=Path)
    args = cli.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    jobs = [
        ((profile, layout, seed, "clearance", "python"), name, out / name)
        for profile, seed in (("measured", 0), ("stress", 127), ("stress", 149))
        for layout in ("default", "bordeaux2023")
        for name in SETTINGS
    ]
    with ProcessPoolExecutor(max_workers=3) as executor:
        rows = list(executor.map(compare, jobs))
    (out / "follow-tuning.json").write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    for name in SETTINGS:
        group = [row for row in rows if row["tuning"] == name]
        print(name, "cases", len(group), "car", sum(x["reached_car"] for x in group),
              "contacts", sum(x["contact_steps"] > 0 for x in group),
              "full", sum(x["qualified"] for x in group), "best", max(x["score"] for x in group))


if __name__ == "__main__":
    main()
