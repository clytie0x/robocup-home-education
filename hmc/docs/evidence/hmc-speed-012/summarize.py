"""Summarize paired score and safety results by simulation seed."""
import argparse
import csv
import itertools
import json
import random
from collections import defaultdict
from pathlib import Path
from statistics import mean, median

METRICS = ("score", "timeout", "contacts")


def read(path):
    policies = defaultdict(dict)
    with path.open(newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            key = (int(row["seed"]), row["map"], row["bag"])
            if key in policies[row["policy"]]:
                raise ValueError(f"Duplicate cell: {key}")
            policies[row["policy"]][key] = [int(row[name]) for name in METRICS]
    if "current" not in policies:
        raise ValueError("Missing current policy")
    cells = policies["current"].keys()
    if len(cells) != 360 or any(rows.keys() != cells for rows in policies.values()):
        raise ValueError("Each policy needs the same 360 cells")
    return policies


def block_means(rows):
    groups = defaultdict(list)
    for (seed, _, _), values in rows.items():
        groups[seed].append(values)
    if len(groups) != 20 or any(len(group) != 18 for group in groups.values()):
        raise ValueError("Expected 20 seed blocks of 18 cells")
    return [[mean(metric) for metric in zip(*groups[seed])] for seed in sorted(groups)]


def intervals(blocks):
    rng = random.Random(51)
    draws = [rng.choices(blocks, k=len(blocks)) for _ in range(10_000)]
    result = {}
    for i, name in enumerate(METRICS):
        samples = sorted(mean(row[i] for row in sample) for sample in draws)
        result[name] = {
            "mean": mean(row[i] for row in blocks),
            "ci95": [samples[249], samples[9749]],
        }
    return result


def signed_rank(blocks):
    differences = [row[0] for row in blocks]
    nonzero = [x for x in differences if x != 0]
    if not nonzero:
        return {"zeros": len(differences), "p": None, "reason": "All paired differences were zero"}
    absolute = sorted(abs(x) for x in nonzero)
    weights = [mean(i for i, value in enumerate(absolute, 1) if value == abs(x)) for x in nonzero]
    observed = abs(sum(w if x > 0 else -w for w, x in zip(weights, nonzero)))
    rng = random.Random(51)
    exact = len(weights) <= 16
    arrangements = itertools.product((-1, 1), repeat=len(weights)) if exact else (
        rng.choices((-1, 1), k=len(weights)) for _ in range(50_000)
    )
    extreme = trials = 0
    for signs in arrangements:
        extreme += abs(sum(w * sign for w, sign in zip(weights, signs))) >= observed
        trials += 1
    return {
        "positive": sum(x > 0 for x in nonzero),
        "negative": sum(x < 0 for x in nonzero),
        "zeros": len(differences) - len(nonzero),
        "tied_absolute_ranks": len(weights) - len(set(absolute)),
        "mean": mean(nonzero), "median": median(nonzero),
        "min_max": [min(nonzero), max(nonzero)],
        "statistic": (sum(weights) - observed) / 2,
        "p": (extreme + int(not exact)) / (trials + int(not exact)),
        "method": "exact signs" if exact else "50,000 permuted signs",
    }


def summarize(policies):
    current = block_means(policies["current"])
    output = {}
    for name, rows in policies.items():
        blocks = block_means(rows)
        paired = [[a - b for a, b in zip(alt, base)] for alt, base in zip(blocks, current)]
        output[name] = {
            "n_cells": len(rows),
            "n_seed_blocks": len(blocks),
            "totals": dict(zip(METRICS, map(sum, zip(*rows.values())))),
            "metrics": intervals(blocks),
        }
        if name != "current":
            output[name].update(delta=intervals(paired), signed_rank=signed_rank(paired))
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--winner-only", action="store_true")
    args = parser.parse_args()
    policies = read(args.csv)
    summary = summarize(policies)
    if args.winner_only:
        if set(summary) != {"current", "skip-queue", "budget-queue"}:
            raise ValueError("Winner selection is only for the development set")
        winner = max(
            ("budget-queue", "skip-queue"), key=lambda name: summary[name]["delta"]["score"]["mean"]
        )
        print(winner if summary[winner]["delta"]["score"]["mean"] > 0 else "current")
    else:
        print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
