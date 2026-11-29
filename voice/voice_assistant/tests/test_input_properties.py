"""input_safety over ANY input, not a table of picked ones (2f14e72: "ignore bad input and cap how long a
move can run"). No ROS.

Hypothesis makes up any JSON a brain could send: nested lists and objects, huge integers, NaN, strings,
booleans. For all of them, the parsers never raise, and a move that comes out is inside the limits.
Two inputs broke this before, kept below as examples: an integer too big for a float (OverflowError),
and JSON nested 100 000 deep (RecursionError).
"""
import json
import math

from hypothesis import example, given, settings, strategies as st

from voice_assistant.input_safety import MotionLimits, accepted_command, object_from_json, plan_motion

HUGE = int("9" * 400)  # a JSON integer no float can hold
SCALARS = st.one_of(st.none(), st.booleans(), st.integers(), st.sampled_from([HUGE, -HUGE]),
                    st.floats(allow_nan=True, allow_infinity=True), st.text(max_size=12),
                    st.sampled_from(["fast", " 0.5 ", "nan", "inf", "-1e999", "1e999"]))
JSON_VALUES = st.recursive(SCALARS, lambda inner: st.one_of(st.lists(inner, max_size=4),
                                                            st.dictionaries(st.text(max_size=8), inner, max_size=4)),
                           max_leaves=12)
PARAMS = st.one_of(JSON_VALUES, st.fixed_dictionaries({}, optional={
    "speed": JSON_VALUES, "distance": JSON_VALUES, "angle": JSON_VALUES}))
ACTIONS = st.sampled_from(["move_forward", "move_backward", "turn", "stop", "carry_bag", "none", ""])


def check_move(plan, lim):
    if plan is None:
        return
    linear, angular, duration, desc = plan
    assert all(math.isfinite(x) for x in (linear, angular, duration)), plan
    assert 0 < duration <= lim.max_duration_s, plan
    assert abs(linear) <= lim.max_speed, plan
    assert abs(linear) * duration <= lim.max_distance * (1 + 1e-9), plan
    assert angular == 0.0 or abs(angular) == lim.turn_speed, plan
    assert abs(angular) * duration <= math.radians(lim.max_turn_deg) * (1 + 1e-9), plan
    assert linear == 0.0 or angular == 0.0, "a move is a straight line or a turn on the spot: %r" % (plan,)
    assert isinstance(desc, str)


@settings(max_examples=1500, deadline=None)
@given(ACTIONS, PARAMS)
@example("move_forward", {"distance": HUGE})
@example("turn", {"angle": -HUGE})
def test_any_params_give_no_move_or_a_move_inside_the_limits(action, params):
    lim = MotionLimits()
    check_move(plan_motion(action, params, lim), lim)


@settings(max_examples=500, deadline=None)
@given(st.fixed_dictionaries({}, optional={k: JSON_VALUES for k in (
    "default_speed", "max_speed", "turn_speed", "max_distance", "max_turn_deg", "max_duration_s")}),
    ACTIONS, PARAMS)
@example({"max_speed": HUGE}, "move_forward", {"distance": 1})
def test_any_limits_from_the_config_are_usable(config, action, params):
    lim = MotionLimits(**config)
    for value in (lim.default_speed, lim.max_speed, lim.turn_speed, lim.max_distance, lim.max_turn_deg,
                  lim.max_duration_s):
        assert math.isfinite(value) and value > 0, vars(lim)
    assert lim.default_speed <= lim.max_speed
    check_move(plan_motion(action, params, lim), lim)


@settings(max_examples=1500, deadline=None)
@given(st.one_of(st.text(max_size=40), st.binary(max_size=40), JSON_VALUES.map(json.dumps),
                 st.builds(lambda a, p: json.dumps({"action": a, "params": p}), ACTIONS, JSON_VALUES)))
@example("[" * 100000)
@example('{"action":"move_forward","params":{"distance":' + "9" * 400 + "}}")
def test_any_payload_is_parsed_or_refused_never_raised(payload):
    cmd = object_from_json(payload)
    assert cmd is None or isinstance(cmd, dict)
    out = accepted_command(payload)
    if out is not None:
        action, params = out
        assert isinstance(action, str) and action
        assert params is None or isinstance(params, dict)
        if action == "stop":
            assert isinstance(params, dict), "a stop always comes with params, so it is never ignored"
        else:
            lim = MotionLimits()
            check_move(plan_motion(action, params, lim), lim)
