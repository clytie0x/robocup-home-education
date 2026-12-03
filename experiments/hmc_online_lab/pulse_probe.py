"""Optional follow-up: compare a cumulative, simulated turn pulse on the same measured maps."""

import argparse
import json
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import benchmark
from hmc.maps import MAPS


def run_pulse(job):
    original = benchmark.shape
    phase = 0.0
    direction = 0.0

    def pulse(_mode, linear, angular, deadzone):
        nonlocal phase, direction
        if abs(linear) > 1e-12 or angular == 0.0 or abs(angular) >= deadzone:
            phase = 0.0
            direction = 0.0
            return angular
        sign = math.copysign(1.0, angular)
        if sign != direction:
            phase = 0.0
            direction = sign
        # The 2D runner ticks at fixed DT. Accumulate the requested fraction of a
        # minimum turn and occasionally emit one minimum-sized tick in that direction.
        phase += abs(angular) / deadzone
        if phase >= 1.0:
            phase -= 1.0
            return sign * deadzone
        return 0.0

    benchmark.MODES["pulse"] = 3
    benchmark.shape = pulse
    try:
        return benchmark.run_one(job)
    finally:
        benchmark.shape = original
        del benchmark.MODES["pulse"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--stress", action="store_true")
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    profile = "stress" if args.stress else "measured"
    seeds = (43, 73) if args.stress else (0,)
    cases = [(profile, layout, seed, "pulse", "python") for layout in sorted(MAPS) for seed in seeds]
    with ProcessPoolExecutor(max_workers=3) as executor:
        rows = list(executor.map(run_pulse, [(case, None, out) for case in cases]))
    path = out / "pulse-results.json"
    path.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    for row in rows:
        print(row["map"], row["seed"], "reached_car=", row["reached_car"], "done=", row["state"],
              "contact_steps=", row["contact_steps"], "score=", row["score"])


if __name__ == "__main__":
    main()
