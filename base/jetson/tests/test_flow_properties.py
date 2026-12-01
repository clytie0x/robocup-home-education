"""Properties of the Jetson executive (hmc_flow.HmcFlow) over ANY sequence of what it can hear.

The other tests in test_hmc_flow.py walk one path each. Here Hypothesis makes up whole runs:
random sentences, intents, robot events (with odd numbers such as nan and inf), /base/status
messages and clock ticks, in any order, and checks after every single call:

- no follow_me and no find_bag unless the base link is known up (4577d60: "an unknown link
  was treated as ready, so find_bag kept going out after NO_LINK"). Three paths still let
  them out: "carry the bag" with the link never reported, the IDLE retry after the link was
  lost, and both are fixed with this test;
- a pick_bag always names a real place (finite x and y): "bag_reached|OK|nan,inf" used to
  send the arm to (nan, inf);
- the flow never raises.

When Hypothesis finds a run that breaks a rule, it shrinks it to the shortest one and prints it.
"""
import math
import os
import sys
import unittest

from hypothesis import example, given, settings, strategies as st

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from hmc_flow import HmcFlow, INTENT_KINDS, REMEASURE_CODES, RETRY_CODES  # noqa: E402

SENTENCES = ["follow me", "stop", "wait", "wait here", "this is the car", "we are here", "go back", "continue",
             "carry the bag", "take the left bag", "take the right bag", "the red one", "left", "right", "yes",
             "no", "done", "okay", "I don't know, stop", "here we are", ""]
# What the Pi's bag task and the arm send back (base_bridge relays them as these events).
PI_TEXT = {"REFUSED": "bag: only while waiting at the car (FOLLOW after wait), not in IDLE"}
BAG_FAILED = ["bag_failed|%s|%s" % (code, PI_TEXT.get(code, "")) for code in
              list(RETRY_CODES) + ["REFUSED", "NO_LINK", "CANCELLED", ""]] + [
              "bag_failed|REFUSED|bag: a bag task is running"]
GRAB_FAILED = ["grab_failed|%s|" % code for code in list(REMEASURE_CODES) + ["COLLISION", "HOLDING", "TIMEOUT", ""]]
OTHER_EVENTS = ["see_person", "lost_person", "grab_success", "arm_holding", "arm_empty", "at_start", "drop_done",
                "drop_failed|COLLISION|", "console_owns_run", "console_released",
                "bag_chosen|LEFT|I see the bag on your left.",
                'bags_seen|OK|{"bags": [{"colour": "red", "side": "left", "ok": true}]}',
                'bags_seen|OK|{"bags": []}', "bags_seen|FAILED|no camera"] + GRAB_FAILED
NUMBERS = st.one_of(st.floats(-3, 3, allow_nan=False), st.sampled_from([math.nan, math.inf, -math.inf, 0.0]))


def number_text(x):
    return repr(x) if math.isfinite(x) else {math.inf: "inf", -math.inf: "-inf"}.get(x, "nan")


@st.composite
def bag_reached(draw):
    x, y = draw(NUMBERS), draw(NUMBERS)
    text = "%s,%s" % (number_text(x), number_text(y))
    if draw(st.booleans()):
        text += ",top=%s,yaw=%s" % (number_text(draw(NUMBERS)), number_text(draw(NUMBERS)))
    return "bag_reached|%s|%s" % (draw(st.sampled_from(["OK", "ESTIMATED"])), text)


INTENTS = st.fixed_dictionaries({
    "action": st.sampled_from(sorted(INTENT_KINDS) + ["none"]),
    "params": st.one_of(st.just({}), st.fixed_dictionaries({"side": st.sampled_from(["left", "right"])}),
                        st.fixed_dictionaries({"colour": st.sampled_from(["red", "blue"])})),
})
# Real beginnings of a run, so the random part also starts deep in the task (pointing, picking) and
# not only near ready: a random walk alone seldom gets the link up, follows, and reaches the car.
LINK_UP = [("event", "base_link_ok")]
FOLLOWING = LINK_UP + [("heard", "follow me")]
POINTING = FOLLOWING + [("heard", "this is the car")]
PICKING = POINTING + [("event", "bag_reached|OK|0.36,0.02")]
PREFIXES = st.sampled_from([[], LINK_UP, FOLLOWING, POINTING, PICKING, [("status", {"link": True})]])
# The rule is about the link, so a link change is a step of its own (not one event among twenty), and so is
# each kind of answer from the Pi. Clock gaps around LINK_GRACE_S (4 s) matter: a lost link is an error only
# after it.
STEPS = st.lists(st.one_of(
    st.tuples(st.just("heard"), st.sampled_from(SENTENCES)),
    st.tuples(st.just("intent"), INTENTS),
    st.tuples(st.just("event"), st.sampled_from(["base_link_ok", "base_link_lost"])),
    st.tuples(st.just("event"), st.sampled_from(BAG_FAILED)),
    st.tuples(st.just("event"), bag_reached()),
    st.tuples(st.just("event"), st.sampled_from(OTHER_EVENTS)),
    st.tuples(st.just("status"), st.fixed_dictionaries(
        {"link": st.booleans(), "locked": st.booleans(), "search": st.booleans()})),
    st.tuples(st.just("tick"), st.none()),
), min_size=15, max_size=45)
GAPS = st.lists(st.sampled_from([0.0, 0.1, 0.5, 1.0, 2.0, 3.9, 4.1, 10.0, 30.0]), min_size=50, max_size=50)
IDLE_REFUSAL = "bag_failed|REFUSED|" + PI_TEXT["REFUSED"]
ONE_SECOND = [1.0] * 50


def call(flow, kind, arg, now):
    if kind == "heard":
        return flow.on_heard(arg, now)
    if kind == "intent":
        return flow.on_intent(arg, now)
    if kind == "event":
        return flow.on_event(arg, now)
    if kind == "status":
        return flow.on_status(arg, now)
    return flow.on_tick(now)


class AnyRun(unittest.TestCase):
    # The runs that broke a rule before the fixes, kept so they are tried on every run:
    # "carry the bag" with the link never reported sent follow_me (close_pick off, or no arm);
    @example(use_arm=False, close_pick=True, prefix=[], steps=[("intent", {"action": "carry_bag", "params": {}})],
             gaps=ONE_SECOND)
    # the Pi's IDLE refusal after the link was lost sent follow_me, wait and find_bag (d587cf5's retry);
    @example(use_arm=True, close_pick=True, prefix=POINTING,
             steps=[("event", "base_link_lost"), ("event", IDLE_REFUSAL)], gaps=ONE_SECOND)
    # "bag_reached|OK|nan,inf" sent the arm to pick at (nan, inf).
    @example(use_arm=True, close_pick=True, prefix=POINTING, steps=[("event", "bag_reached|OK|nan,inf")],
             gaps=ONE_SECOND)
    @settings(max_examples=400, deadline=None)
    @given(use_arm=st.booleans(), close_pick=st.booleans(), prefix=PREFIXES, steps=STEPS,
           gaps=GAPS)
    def test_the_base_moves_only_on_a_known_link_and_the_arm_only_to_a_real_place(self, use_arm, close_pick,
                                                                                   prefix, steps, gaps):
        flow = HmcFlow(use_arm=use_arm, close_pick=close_pick)
        now = 0.0
        flow.start(now)
        for (kind, arg), gap in zip(prefix + steps, gaps):
            now += gap
            for out in call(flow, kind, arg, now):
                if out[0] != "cmd":
                    continue
                action, params = out[1]["action"], out[1]["params"]
                if action in ("follow_me", "find_bag"):
                    self.assertIs(flow.link_ok, True, "%s sent with link_ok=%r after %s %r" % (
                        action, flow.link_ok, kind, arg))
                if action == "pick_bag":
                    for key in ("x", "y", "top", "yaw"):
                        if key in params:
                            self.assertTrue(math.isfinite(params[key]), "pick_bag %s=%r" % (key, params[key]))


if __name__ == "__main__":
    unittest.main()
