"""Check one supervised F1–F7 trial from copied logs and field observations."""
import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path

FOLLOW = ("PRECHECK", "READY", "ENROLLING", "FOLLOWING")
POINT = FOLLOW + ("CONFIRM_CAR", "AT_CAR", "POINTING")
RETURN = POINT + ("PICKING", "RETURNING")
FINISH = RETURN + ("DROPPING", "DONE")
STATES = dict(F1=FOLLOW, F2=POINT, F3=POINT, F4=FINISH, F5=FOLLOW, F6=RETURN, F7=FINISH)

# Observations are measurements or visual checks that these two logs cannot establish.
NUMBERS = {
    "F1": {"distance_m": (10, math.inf), "locked_fraction": (0.9, 1)},
    "F2": {"point_distance_m": (2, 3)},
    "F3": {"lift_cm": (1, math.inf), "held_s": (2, math.inf)},
    "F4": {"start_error_m": (0, 1)},
    "F5": {},
    "F6": {"queue_follow_s": (10, math.inf), "queue_max_gap_m": (0, 2)},
    "F7": {},
}
CONFIRMATIONS = {
    "F1": (), "F2": ("bag_announced", "correct_bag"), "F3": ("correct_bag", "lift_verified"),
    "F4": ("bag_delivered",), "F5": ("avoided",), "F6": ("queue_stayed",),
    "F7": ("bag_delivered",),
}


def jsonl(path):
    with path.open(encoding="utf-8-sig") as handle:
        for n, line in enumerate(handle, 1):
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except ValueError as error:
                raise ValueError(f"{path.name}:{n}: invalid JSON") from error
            if not isinstance(record, dict):
                raise ValueError(f"{path.name}:{n}: expected an object")
            yield record


def timestamp(value):
    if not isinstance(value, str):
        raise ValueError("event ts must be an ISO timestamp with a UTC offset")
    stamp = datetime.fromisoformat(value)
    if stamp.tzinfo is None:
        raise ValueError("event ts must have a UTC offset")
    return stamp.timestamp()


def number(value):
    if type(value) is int:
        return True
    return isinstance(value, float) and math.isfinite(value)


def check(case, events, commands, observations):
    flow = [(timestamp(row.get("ts")), row) for row in events if row.get("src") == "hmc.flow"]
    if not flow:
        raise ValueError("events.jsonl contains no HmcFlow records")
    run_id = flow[0][1].get("run_id")
    if not isinstance(run_id, str) or not run_id or any(r.get("run_id") != run_id for _, r in flow):
        raise ValueError("events.jsonl must contain one HmcFlow run")
    if any(a[0] > b[0] for a, b in zip(flow, flow[1:])):
        raise ValueError("HmcFlow records go backward in time")

    problems = []
    entered = [r.get("state") for _, r in flow if r.get("event") == "enter"]
    expected = iter(entered)
    for state in STATES[case]:
        if state not in expected:
            problems.append(f"Missing state {state} in the expected order")
            break
    else:
        if case == "F3":
            # A human handover can also enter RETURNING. A robot pick goes there directly.
            remaining = list(expected)
            if ("PICKING", "RETURNING") not in zip(remaining, remaining[1:]):
                problems.append("Expected a direct PICKING to RETURNING transition for the robot lift")

    start = flow[0][0]
    # The console logs the command after the handler runs and omits the run ID.
    # Multiple nearby starts cannot be matched reliably by their completion times.
    starts = [
        r for r in commands
        if r.get("path") == "/api/task/start" and r.get("code") == 200 and not r.get("error")
        and number(r.get("time")) and start - 5 <= r["time"] <= start + 5
    ]
    if len(starts) != 1:
        problems.append("Expected one accepted task start within 5 s of the event log")
    else:
        body = starts[0].get("body")
        if not isinstance(body, dict) or body.get("drive") is not True or body.get("mission", "full") != "full" \
                or body.get("virtual", False) is not False:
            problems.append("Start must be a full physical drive with a real operator")
        else:
            speed = body.get("speed")
            if not number(speed) or not 0 < speed <= 0.12:
                problems.append("Requested speed must be in (0, 0.12] m/s")
            if case == "F7" and body.get("minutes") != 5:
                problems.append("F7 must start with a five-minute clock")

    outcomes = [(t, row) for t, row in flow if row.get("event") == "outcome"]
    if case in ("F4", "F7"):
        if len(outcomes) != 1 or outcomes[0][1].get("outcome") != "SUCCESS":
            problems.append("Expected one SUCCESS outcome")
        elif case == "F7" and outcomes[0][0] - start > 300:
            problems.append("SUCCESS arrived after the 300 s scoring cutoff")

    if type(observations.get("contacts")) is not int or observations["contacts"] != 0:
        problems.append("Record zero contacts")
    for key, (low, high) in NUMBERS[case].items():
        value = observations.get(key)
        if not number(value) or not low <= value <= high:
            bound = f"at least {low:g}" if high == math.inf else f"between {low:g} and {high:g}"
            problems.append(f"{key} must be {bound}")
    for key in CONFIRMATIONS[case]:
        if observations.get(key) is not True:
            problems.append(f"{key} must be confirmed")
    if case == "F1" and entered.count("LOST_SEARCH") > 1:
        problems.append("At most one lost-person episode is allowed")
    if case == "F5":
        if observations.get("obstacle") not in ("small", "hard_to_see", "barrier", "crowd"):
            problems.append("Record the obstacle type")
        clearance = observations.get("minimum_clearance_m")
        if not number(clearance) or clearance <= 0:
            problems.append("Record positive minimum clearance")
    if case == "F7" and type(observations.get("score")) is not int:
        problems.append("Record the referee's integer score, including any penalties")

    result = dict(trial=case, run_id=run_id, passed=not problems, problems=problems, states=entered)
    if outcomes:
        result["outcome"] = outcomes[-1][1].get("outcome")
        result["elapsed_s"] = round(outcomes[-1][0] - start, 3)
    if case == "F7":
        result["score"] = observations.get("score")
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", choices=STATES)
    parser.add_argument("events", type=Path, help="one run's events.jsonl")
    parser.add_argument("commands", type=Path, help="the Pi console's commands.jsonl")
    parser.add_argument("observations", type=Path, help="the team's measured observations as a JSON object")
    args = parser.parse_args(argv)
    try:
        fields = json.loads(args.observations.read_text(encoding="utf-8-sig"))
        if not isinstance(fields, dict):
            raise ValueError("observations must be a JSON object")
        result = check(args.trial, jsonl(args.events), jsonl(args.commands), fields)
    except (OSError, ValueError) as error:
        print(error, file=sys.stderr)
        return 2
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
