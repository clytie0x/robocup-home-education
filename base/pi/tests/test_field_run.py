"""Field run checks use the Pi executive and console JSONL formats."""
import json
import subprocess
import sys
import unittest
from datetime import datetime, timedelta, timezone
from pathlib import Path

TOOL = Path(__file__).resolve().parents[2] / "tools/check_field_run.py"
if not TOOL.is_file():
    raise unittest.SkipTest("the field checker is a laptop tool in the repository")

import pytest  # noqa: E402

START = datetime(2026, 12, 2, 14, 0, tzinfo=timezone(timedelta(hours=7)))
OUTWARD = ["PRECHECK", "READY", "ENROLLING", "FOLLOWING"]
POINTING = OUTWARD + ["CONFIRM_CAR", "AT_CAR", "POINTING"]
RETURNING = POINTING + ["PICKING", "RETURNING"]
FINISHED = RETURNING + ["DROPPING", "DONE"]

CASES = [
    ("F1", OUTWARD, {"distance_m": 10, "locked_fraction": 0.95}, {"distance_m": 9.9}),
    ("F2", POINTING, {"point_distance_m": 2.2, "bag_announced": True, "correct_bag": True},
     {"correct_bag": False}),
    ("F3", RETURNING, {"correct_bag": True, "lift_cm": 1.0, "held_s": 2, "lift_verified": True},
     {"lift_verified": False}),
    ("F4", FINISHED, {"start_error_m": 0.6, "bag_delivered": True}, {"start_error_m": 1.1}),
    ("F5", OUTWARD, {"obstacle": "barrier", "avoided": True, "minimum_clearance_m": 0.1},
     {"minimum_clearance_m": 0}),
    ("F6", RETURNING, {"queue_follow_s": 15, "queue_max_gap_m": 1.5, "queue_stayed": True},
     {"queue_follow_s": 9}),
    ("F7", FINISHED, {"score": 615, "bag_delivered": True}, {"bag_delivered": False}),
]


def inputs(folder, states, fields, elapsed=180, speed=0.12):
    events = folder / "events.jsonl"
    rows = []
    for n, state in enumerate(states):
        rows.append({
            "ts": (START + timedelta(seconds=5 * n)).isoformat(timespec="milliseconds"),
            "run_id": "20261202-140000", "src": "hmc.flow", "state": state, "event": "enter",
            "code": "", "detail": "", "visible": False, "say": "", "level": "info", "outcome": None,
        })
    if states[-1] == "DONE":
        rows.append(dict(rows[-1], event="outcome", code="SUCCESS", detail="drop_done", outcome="SUCCESS",
                         ts=(START + timedelta(seconds=elapsed)).isoformat(timespec="milliseconds")))
    events.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
    commands = folder / "commands.jsonl"
    commands.write_text(json.dumps({
        "time": START.timestamp() + 0.2, "client": "page", "address": "127.0.0.1",
        "path": "/api/task/start", "body": {"mission": "full", "drive": True, "minutes": 5, "speed": speed},
        "code": 200, "error": None,
    }) + "\n", encoding="utf-8")
    observations = folder / "observations.json"
    observations.write_text(json.dumps({"contacts": 0, **fields}), encoding="utf-8")
    return events, commands, observations


def check(case, files):
    return subprocess.run([sys.executable, str(TOOL), case, *map(str, files)],
                          capture_output=True, text=True, check=False)


@pytest.mark.parametrize(("case", "states", "fields", "failure"), CASES, ids=[c[0] for c in CASES])
def test_logged_field_trial_passes_or_reports_the_failed_measurement(tmp_path, case, states, fields, failure):
    good = check(case, inputs(tmp_path, states, fields))
    assert good.returncode == 0, good.stdout + good.stderr
    assert json.loads(good.stdout)["passed"] is True
    bad = check(case, inputs(tmp_path, states, {**fields, **failure}))
    assert bad.returncode == 1, bad.stdout + bad.stderr
    assert json.loads(bad.stdout)["passed"] is False


def test_a_success_after_300_seconds_does_not_pass_f7(tmp_path):
    result = check("F7", inputs(tmp_path, FINISHED, {"score": 615, "bag_delivered": True}, elapsed=301))
    assert result.returncode == 1
    assert "300" in result.stdout


def test_missing_states_and_excess_speed_cannot_pass(tmp_path):
    states = ["PRECHECK", "READY", "ENROLLING"]
    result = check("F1", inputs(tmp_path, states, {"distance_m": 10, "locked_fraction": 1}, speed=0.14))
    assert result.returncode == 1
    assert "FOLLOWING" in result.stdout
    assert "0.12" in result.stdout
