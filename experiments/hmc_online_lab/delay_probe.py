"""Experiment only: forward-predict queued turns, then replay feasible layouts."""

import argparse
import json
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import benchmark
import distance_bounds
from hmc import navigation, world
from hmc.plant import Plant

METHODS = ("predict", "braking", "clearance")


def experiment(job):
    case, out = job
    _, _, _, method, _ = case

    class PredictedPlant(Plant):
        def _shadow_now(self):
            shadow = super()._shadow_now()
            expected_turn = sum(w for _, _, w in self._sent if abs(w) >= self.turn_deadzone)
            shadow.heading = world.wrap_angle(shadow.heading + expected_turn * world.DT)
            return shadow

        def turn_toward(self, target, dt):
            shadow = self._shadow_now()
            error = world.wrap_angle(math.atan2(target[1] - shadow.y, target[0] - shadow.x) - shadow.heading)
            # STAY while a queued turn is enough to bring the next view into the desired heading.
            # For a larger remaining error, do not ask for a speed the measured wheels cannot produce.
            command = 0.0
            if abs(error) >= max(world.HEADING_DEADBAND, self.turn_deadzone * dt):
                wanted = min(self.max_turn_rate, max(self.turn_deadzone, abs(error) * 1.2))
                command = math.copysign(wanted, error)
            self.command(0.0, command, dt)
            return error - command * dt

        def drive_toward(self, target, dt, stop_distance=0.0, stop_in=None):
            if stop_in is not None and method != "predict":
                braking = world.MAX_DECEL, world.STOP_DELAY
                world.MAX_DECEL, world.STOP_DELAY = self.decel, self.delay
                try:
                    return super().drive_toward(target, dt, stop_distance, stop_in)
                finally:
                    world.MAX_DECEL, world.STOP_DELAY = braking
            return super().drive_toward(target, dt, stop_distance, stop_in)

    previous = benchmark.Plant
    margin = navigation.STOP_MARGIN
    benchmark.Plant = PredictedPlant
    benchmark.MODES[method] = 2  # existing, bounded minimum pulse for tiny nonzero in-place wheel requests
    if method == "clearance":
        navigation.STOP_MARGIN += 0.05
    try:
        row = benchmark.run_one((case, None, out))
        row["qualified"] = row["state"] == "done" and row["score"] == 1115 and row["contact_steps"] == 0 and row["sim_s"] <= distance_bounds.TIME_LIMIT
        return row
    finally:
        benchmark.Plant = previous
        del benchmark.MODES[method]
        navigation.STOP_MARGIN = margin


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--stress-seeds", type=int, nargs="+", default=[101])
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--methods", nargs="+", choices=METHODS, default=list(METHODS))
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    bounds = {(r["map"], r["bag"]): r for r in distance_bounds.calculate()}
    cases = [
        (profile, layout, seed, method, "python")
        for profile, seed, bag in [("measured", 0, "blue")] +
        [("stress", seed, "red" if seed == 43 else "green") for seed in args.stress_seeds]
        for layout in sorted({layout for layout, _ in bounds})
        if not bounds[(layout, bag)]["impossible_at_cap"]
        for method in args.methods
    ]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(experiment, ((case, out) for case in cases)))
    (out / "delay-results.json").write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    (out / "distance-bounds.json").write_text(json.dumps(list(bounds.values()), indent=2) + "\n", encoding="utf-8")
    for method in args.methods:
        for profile in ("measured", "stress"):
            group = [r for r in rows if r["policy"] == method and r["profile"] == profile]
            print(method, profile, "trials", len(group), "reached", sum(r["reached_car"] for r in group),
                  "contact", sum(r["contact_steps"] > 0 for r in group), "full", sum(r["qualified"] for r in group),
                  "best", max((r["score"] for r in group), default=None))


if __name__ == "__main__":
    main()
