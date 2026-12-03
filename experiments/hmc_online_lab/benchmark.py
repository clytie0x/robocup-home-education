"""Paired software-only HMC experiments; no connection to robot services."""

import argparse
import csv
import ctypes
import json
import math
import os
import platform
import statistics
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from hmc.maps import MAPS
from hmc.plant import Plant
from hmc.run import PLANTS, run_scenario, write_outputs
from hmc.task import State
from hmc.world import PERSON_RADIUS, ROBOT_RADIUS, body_clearance, distance

MODES = {"legacy": 0, "suppress": 1, "floor": 2}


def shape(mode, v, w, deadzone):
    if abs(v) <= 1e-12 and 0 < abs(w) < deadzone:
        if mode == 1:
            return 0.0
        if mode == 2:
            return math.copysign(deadzone, w)
    return w


def native_function(library):
    native = ctypes.CDLL(str(library)).hmc_turn_policy
    native.argtypes = (ctypes.c_int, ctypes.c_double, ctypes.c_double, ctypes.c_double)
    native.restype = ctypes.c_double
    return native


def matrix(expanded):
    layouts = sorted(MAPS)
    for layout in layouts:
        yield ("ideal", layout, 0, "legacy", "python")
        for label in ("legacy", "suppress", "floor"):
            yield ("measured", layout, 0, label, "python")
    for label in ("legacy", "suppress", "floor"):
        yield ("measured", "default", 0, label, "cpp")
    for layout in ("default", "eindhoven2024") if not expanded else layouts:
        for seed in (43,) if not expanded else (43, 73):
            for label in ("legacy", "suppress", "floor"):
                yield ("stress", layout, seed, label, "python")
                if layout == "default" and seed == 43:
                    yield ("stress", layout, seed, label, "cpp")


def run_one(job):
    case, library, out_dir = job
    profile, layout, seed, label, implementation = case
    native = native_function(library) if implementation == "cpp" else shape
    mode = MODES[label]
    raw_subdeadband = 0
    sent_subdeadband = 0
    closest = math.inf
    previous_pos = None
    follow_distance = 0.0
    contact_steps = 0

    class ExperimentPlant(Plant):
        def command(self, v, w, dt):
            nonlocal raw_subdeadband, sent_subdeadband
            is_idle = abs(v) <= 1e-12
            raw_subdeadband += bool(is_idle and 0 < abs(w) < self.turn_deadzone)
            shaped = native(mode, v, w, self.turn_deadzone)
            if not math.isfinite(shaped):
                raise ValueError("policy returned non-finite angular command")
            sent_subdeadband += bool(is_idle and 0 < abs(shaped) < self.turn_deadzone)
            super().command(v, shaped, dt)

    def record(world, task):
        nonlocal closest, previous_pos, follow_distance, contact_steps
        robot = world.robot
        if previous_pos is not None and task.state == State.FOLLOW:
            follow_distance += distance(robot.pos, previous_pos)
        previous_pos = robot.pos
        near = [o.shape.clearance for o in world.obstacles if o.shape.clearance(robot.pos) <= ROBOT_RADIUS]
        near.extend(
            (lambda p, q=person.pos: distance(p, q) - PERSON_RADIUS)
            for person in world.people + world.bystanders + [world.operator]
            if distance(robot.pos, person.pos) - PERSON_RADIUS <= ROBOT_RADIUS
        )
        clearance = min((body_clearance(robot, item) for item in near), default=math.inf)
        closest = min(closest, clearance)
        contact_steps += clearance <= 0

    limits = {} if profile == "ideal" else {
        "base": "real", "plant": "real-base", "robot_speed": 0.12, "operator_speed": 0.096,
    }
    if profile == "stress":
        limits.update(noise="realistic", sensors="robot", odometry="wheel", bystanders=3,
                      target_bag="red" if seed == 43 else "green")
    previous = PLANTS["real-base"]
    PLANTS["real-base"] = ExperimentPlant
    try:
        started = time.perf_counter()
        result = run_scenario(map_name=layout, seed=seed, on_step=record, **limits)
        wall_seconds = time.perf_counter() - started
    finally:
        PLANTS["real-base"] = previous

    goal = limits.get("target_bag", "blue")
    scenario_dir = out_dir / ("-".join((profile, layout, str(seed), label, implementation)))
    if implementation == "python" and (layout == "default" or profile == "ideal"):
        write_outputs(result, scenario_dir)
    trace = json.dumps(result.rows, sort_keys=True, separators=(",", ":"), allow_nan=False)
    from hashlib import sha256
    return {
        "profile": profile, "map": layout, "seed": seed, "policy": label, "implementation": implementation,
        "state": result.task.state.value, "score": result.sheet.total(), "sim_s": round(result.world.time, 3),
        "host_s": round(wall_seconds, 4), "contact_steps": contact_steps,
        "closest_m_if_near": round(closest, 5) if math.isfinite(closest) else None,
        "follow_travel_m": round(follow_distance, 3),
        "search_entries": sum(state == State.SEARCH for _, state in result.task.history),
        "reached_car": bool(result.sheet.counts.get("follow_to_car")),
        "bag_perceived": result.task.perceived_bag,
        "correct_bag_selected": result.task.perceived_bag == goal,
        "pick_scored_sim": bool(result.sheet.counts.get("pick_bag")),
        "pre_policy_small_turns": raw_subdeadband, "sent_small_turns": sent_subdeadband,
        "trace_sha256": sha256(trace.encode()).hexdigest(),
    }


def check_and_summarize(rows):
    parity_fields = (
        "trace_sha256", "state", "score", "sim_s", "contact_steps", "reached_car",
        "sent_small_turns", "pre_policy_small_turns",
    )
    python_rows = {(r["profile"], r["map"], r["seed"], r["policy"]): r for r in rows if r["implementation"] == "python"}
    for candidate in (r for r in rows if r["implementation"] == "cpp"):
        reference = python_rows[tuple(candidate[k] for k in ("profile", "map", "seed", "policy"))]
        if any(candidate[k] != reference[k] for k in parity_fields):
            raise SystemExit(f"C++ and Python diverged: {candidate}")
    if any(r["policy"] != "legacy" and r["sent_small_turns"] for r in rows):
        raise SystemExit("Candidate emitted a sub-deadband in-place command")
    if any(r["profile"] == "ideal" and
           (r["state"] != "done" or r["score"] != 1115 or r["contact_steps"]) for r in rows):
        raise SystemExit("Nominal simulation regression")
    summaries = []
    for profile in ("ideal", "measured", "stress"):
        for policy in MODES:
            group = [r for r in python_rows.values() if r["profile"] == profile and r["policy"] == policy]
            if not group:
                continue
            summaries.append({
                "profile": profile, "policy": policy, "trials": len(group),
                "done": sum(r["state"] == "done" for r in group),
                "reached_car": sum(r["reached_car"] for r in group),
                "correct_bag": sum(r["correct_bag_selected"] for r in group),
                "contact_runs": sum(bool(r["contact_steps"]) for r in group),
                "mean_score": round(statistics.mean(r["score"] for r in group), 2),
                "total_small_turns": sum(r["sent_small_turns"] for r in group),
            })
    return summaries


def policy_microbench(library):
    """Measure this ABI only; include Python-to-native call overhead."""
    native = native_function(library)
    samples = [(0.0 if i % 3 else 0.07, ((i % 65) - 32) / 200, 0.10) for i in range(1024)]
    observations = {"python": [], "cpp_via_ctypes": []}
    for repetition in range(30):
        order = [("python", shape), ("cpp_via_ctypes", native)]
        if repetition % 2:
            order.reverse()
        outcomes = {}
        for name, function in order:
            started = time.perf_counter_ns()
            outcomes[name] = [function(2, *sample) for sample in samples]
            observations[name].append((time.perf_counter_ns() - started) / len(samples))
        if outcomes["python"] != outcomes["cpp_via_ctypes"]:
            raise SystemExit("C++ and Python sample output diverged")
    return {
        name: {
            "p50_ns_per_call": round(statistics.median(timings), 1),
            "p95_ns_per_call": round(statistics.quantiles(timings, n=20, method="inclusive")[18], 1),
        }
        for name, timings in observations.items()
    }



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--library", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=min(os.cpu_count() or 1, 4))
    parser.add_argument("--extended", action="store_true")
    args = parser.parse_args()
    if not 1 <= args.workers <= 8:
        parser.error("workers must be between 1 and 8")
    library, out = args.library.resolve(strict=True), args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    cases = list(matrix(args.extended))
    with ProcessPoolExecutor(max_workers=args.workers) as executor:
        rows = list(executor.map(run_one, ((case, library, out) for case in cases)))
    summaries = check_and_summarize(rows)
    with (out / "runs.csv").open("w", encoding="utf-8", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    report = {
        "python": platform.python_version(), "machine": platform.machine(), "workers": args.workers,
        "run_count": len(rows), "cpp_parity_pairs": sum(r["implementation"] == "cpp" for r in rows),
        "winner_validated": False, "summary": summaries,
        "turn_abi_microbench": policy_microbench(library),
    }
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
