"""Rules of the mission executive (hmc.flow) over many random runs, not one path each.

test_flow.py walks one path per test. Here each run is a random mix of what the executive hears:
sentences, buttons, robot events (with odd numbers such as nan and inf), /base/status with the link
coming and going, and clock ticks. After every single call the test checks:

- no follow_me and no find_bag unless the base link is known up (4577d60: "both flows now refuse
  follow and the bag search"). Three retries still let find_bag out with the link down (the spoken
  side after NOT_POINTED, a NO_BAG-style retry, the remeasure after a missed grab); fixed with this
  test;
- a pick_bag always names a real place (finite numbers): "bag_reached|OK|nan,inf" used to send the
  arm to (nan, inf);
- the executive never raises.

Standard library only (AGENTS.md): plain random with fixed seeds, so every run of the test tries the
same runs, and a failure prints the seed and the steps that led to it.
"""
import json
import math
import random

from hmc.flow import HmcFlow

WALL = 1_736_000_000.0
OK = {"link": True, "odom_fresh": True, "motor_ok": True, "camera": True, "reid": True, "agent": True,
      "held": False}

SENTENCES = ["follow me", "stop", "wait", "this is the car", "we are here", "yes", "no", "left", "right",
             "go back", "continue", "take the left bag", "take the bag", "done", "I don't know, stop", ""]
BUTTONS = ["follow", "wait", "resume", "return", "bag", "bag_again", "bag_near"]
BAG_CODES = ["NOT_POINTED", "NO_OPERATOR", "NO_BAG", "BLOCKED", "TIMEOUT", "LOST_BAG", "NO_LINK", "REFUSED",
             "CANCELLED", ""]
GRAB_CODES = ["MISSED", "NOT_FOUND", "PICK_MISSED", "UNREACHABLE", "TIMEOUT", "COLLISION", "HOLDING", ""]
NUMBERS = ["0.31", "-0.2", "1.4", "0", "nan", "inf", "-inf", "1e999", "x"]
EVENTS = ["locked", "lost_person", "grab_success", "at_start", "drop_done", "drop_failed|COLLISION|",
          "bag_chosen|LEFT|I see the bag on your left."]
GAPS = [0.0, 0.1, 0.5, 1.0, 3.9, 4.1, 10.0, 30.0]


def random_step(rng):
    kind = rng.choice(["heard", "heard", "button", "event", "bag_failed", "bag_reached", "grab_failed",
                       "link", "link", "tick", "tick", "pose"])
    if kind == "heard":
        return kind, rng.choice(SENTENCES)
    if kind == "button":
        return kind, rng.choice(BUTTONS)
    if kind == "event":
        return kind, rng.choice(EVENTS)
    if kind == "bag_failed":
        return "event", "bag_failed|%s|" % rng.choice(BAG_CODES)
    if kind == "bag_reached":
        text = "%s,%s" % (rng.choice(NUMBERS), rng.choice(NUMBERS))
        if rng.random() < 0.5:
            text += ",top=%s,yaw=%s" % (rng.choice(NUMBERS), rng.choice(NUMBERS))
        return "event", "bag_reached|%s|%s" % (rng.choice(["OK", "ESTIMATED"]), text)
    if kind == "grab_failed":
        return "event", "grab_failed|%s|" % rng.choice(GRAB_CODES)
    if kind == "link":
        return "status", {"link": rng.random() < 0.5}
    if kind == "pose":
        return "event", {"name": "pose", "x": rng.uniform(-5, 5), "y": rng.uniform(-5, 5), "heading": 0.4}
    return "tick", None


# Real beginnings, so the random part also starts deep in the task: a random walk alone seldom
# follows, confirms the car and gets pointed at the bag.
FOLLOWING = [("heard", "follow me"), ("event", "locked")]
AT_CAR = FOLLOWING + [("event", {"name": "pose", "x": 4.0, "y": 1.5, "heading": 0.4}),
                      ("heard", "this is the car"), ("heard", "yes")]
POINTING = AT_CAR + [("heard", "left")]
PICKING = POINTING + [("event", "bag_reached|OK|0.31,0.02,top=0.20,yaw=0.10")]
PREFIXES = [[], FOLLOWING, AT_CAR, POINTING, PICKING]

# The runs that broke a rule before the fixes, tried first on every run of the test.
KNOWN = [
    ("find_bag after NO_BAG with the link down", True,
     POINTING + [("status", {"link": False}), ("event", "bag_failed|NO_BAG|")]),
    ("find_bag on the spoken side with the link down", True,
     POINTING + [("status", {"link": False}), ("event", "bag_failed|NOT_POINTED|")]),
    ("find_bag to remeasure after a miss with the link down", True,
     PICKING + [("status", {"link": False}), ("event", "grab_failed|MISSED|")]),
    ("pick_bag at nan, inf", True, POINTING + [("event", "bag_reached|OK|nan,inf")]),
    ("pick_bag at a top of nan", True, POINTING + [("event", "bag_reached|OK|0.3,0.0,top=nan,yaw=inf")]),
]


def call(flow, kind, arg, now):
    if kind == "heard":
        return flow.on_heard(arg, now)
    if kind == "button":
        return flow.on_button(arg, now)
    if kind == "event":
        return flow.on_event(arg, now)
    if kind == "status":
        return flow.on_status(arg, now)
    return flow.on_tick(now)


def broken_rule(tmp_path, use_arm, steps, gaps, name):
    """None if every rule held over the run, else what went wrong."""
    flow = HmcFlow(wall=lambda: WALL, use_arm=use_arm)
    flow.open_log(tmp_path / name, "20261119-120000")
    now = 0.0
    flow.start(now, report=dict(OK))
    for i, ((kind, arg), gap) in enumerate(zip(steps, gaps)):
        now += gap
        for out in call(flow, kind, arg, now):
            if out[0] != "cmd":
                continue
            action, params = out[1].get("action"), out[1].get("params") or {}
            if action in ("follow_me", "find_bag") and flow.link_ok is not True:
                return "step %d %s %r: %s sent with link_ok=%r" % (i, kind, arg, action, flow.link_ok)
            if action == "pick_bag":
                for key in ("x", "y", "top", "yaw"):
                    value = params.get(key)
                    if key in params and not (isinstance(value, (int, float)) and math.isfinite(value)):
                        return "step %d %s %r: pick_bag %s=%r" % (i, kind, arg, key, value)
    return None


def test_the_runs_that_broke_a_rule_before(tmp_path):
    for name, use_arm, steps in KNOWN:
        assert broken_rule(tmp_path, use_arm, steps, [1.0] * len(steps), "known") is None, name


def test_no_random_run_breaks_a_rule(tmp_path):
    for seed in range(600):
        rng = random.Random(seed)
        steps = rng.choice(PREFIXES) + [random_step(rng) for _ in range(rng.randint(5, 40))]
        gaps = [rng.choice(GAPS) for _ in steps]
        use_arm = rng.random() < 0.7
        problem = broken_rule(tmp_path, use_arm, steps, gaps, "run%d" % seed)
        assert problem is None, "seed %d (use_arm=%s): %s\nsteps: %s" % (seed, use_arm, problem, json.dumps(
            steps, default=str))


def test_a_withheld_retry_is_paced_like_one_that_went_out(tmp_path):
    """NO_LINK while pointing, then nothing: the pointing deadline must not fire on every tick once it has
    passed (the first version of the link gate above logged on every tick, 1100 lines in 110 s)."""
    flow = HmcFlow(wall=lambda: WALL)
    flow.open_log(tmp_path / "paced", "20261119-120000")
    flow.start(0.0, report=dict(OK))
    now = 0.0
    for kind, arg in POINTING + [("event", "bag_failed|NO_LINK|")]:
        now += 1.0
        call(flow, kind, arg, now)
    outs = []
    while now < 290.0:  # past the 180 s pointing deadline, short of the 300 s run limit
        now += 0.1
        outs += flow.on_tick(now)
    assert len(outs) <= 3, outs[:5]
    assert not [o for o in outs if o[0] == "cmd" and o[1].get("action") in ("find_bag", "follow_me")]
