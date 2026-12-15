"""Each scenario checks the current output, including every STOP frame."""

import math
import random
from copy import deepcopy
from itertools import permutations

import numpy as np
import pytest

from .__main__ import sample, scenario
from .features import Person, Profile, observe
from .tracker import MAX_AGE, Pose, Tracker

ORIGIN = Pose(0.0, 0.0, 0.0)


def frame(tracker, tick, *people, clear=True, pose=ORIGIN, delay=0):
    at = tick / 10
    result = tracker.update(now=at + delay, captured=at, pose=pose, people=people, clear=clear)
    if result.state != "FOLLOW":
        assert tracker.target_at(at + delay) is None
    return result.state


def following():
    tracker = Tracker()
    for i in range(21):
        assert frame(tracker, i, sample(1.2)) == ("SELECT" if i < 20 else "READY")
    for i in range(1, 9):
        frame(tracker, 20 + i, sample(1.2 + i * 0.04))
    assert tracker.target_at(2.8) == (1.52, 0.0)
    return tracker


def test_competition_sequence_and_order_independence():
    for reverse in (False, True):
        tracker = Tracker()
        states = []
        for tick, (_, people) in enumerate(scenario()):
            state = frame(tracker, tick, *(people[::-1] if reverse else people))
            if state == "FOLLOW":
                assert tracker.target_at(tick / 10) == people[-1].xy
            states.append(state)
        assert states[29:36] == ["WAIT"] * 5 + ["FOLLOW"] * 2
        assert states[36:41] == ["WAIT"] * 3 + ["FOLLOW"] * 2
        assert states[41:] == ["LOST", "LOST"]


@pytest.mark.parametrize("group", [
    [], [sample(0.99)], [sample(1.51)], [sample(1.2, -0.31)],
    [sample(1.2), sample(1.3, 0.2)], [sample(1.2), Person((1.1, 0.2))],
    [Person((1.2, 0))], [sample(1.2), sample(0.6)],
])
def test_no_selection_without_one_clear_person(group):
    tracker = Tracker()
    for tick in range(25):
        assert frame(tracker, tick, *group) == "SEARCH"


def test_confirmation_must_be_continuous_and_same_person():
    tracker = Tracker()
    for tick in range(20):
        frame(tracker, tick, sample(1.2))
    assert frame(tracker, 20, sample(1.2, color=(240, 10, 10))) == "SEARCH"
    for tick in range(21, 41):
        assert frame(tracker, tick, sample(1.2)) == "SELECT"
    assert frame(tracker, 41, sample(1.2)) == "READY"


def test_robot_motion_is_not_person_motion():
    tracker = Tracker()
    for tick in range(21):
        frame(tracker, tick, sample(1.2))
    for tick in range(21, 39):
        angle = (tick - 20) * 0.02
        person = sample(math.cos(angle), -math.sin(angle))
        assert frame(tracker, tick, person, pose=Pose(0.2, 0, angle)) == "READY"


@pytest.mark.parametrize("wrong", [
    sample(1.56, color=(210, 20, 20)), sample(1.56, shoes=(230, 230, 230)),
    sample(1.56, width=0.45), sample(1.33), Person((1.56, 0)),
])
def test_conflicting_motion_appearance_or_geometry_never_updates_reference(wrong):
    tracker = following()
    ref = tracker.reference
    for tick in range(29, 42):
        frame(tracker, tick, wrong)
        assert tracker.target_at(tick / 10) is None
        assert tracker.reference == ref
    assert frame(tracker, 42, sample(1.56)) == "LOST"


@pytest.mark.parametrize("neighbour", [
    sample(1.56, 0.05), sample(1.56, 0.30), Person((1.56, 0.30)), Person((1.56, 0), merged=True),
])
def test_nearby_lookalike_or_unresolved_cluster_cannot_inherit_lock(neighbour):
    for order in permutations((sample(1.56), neighbour)):
        tracker = following()
        assert frame(tracker, 29, *order) == "LOST"
        for tick in range(30, 40):
            assert frame(tracker, tick, sample(1.6)) == "LOST"


def test_no_silent_reselection_after_total_loss():
    tracker = following()
    assert frame(tracker, 29) == "LOST"
    for tick in range(30, 65):
        assert frame(tracker, tick, sample(1.2)) == "LOST"


def test_clear_signal_and_recovery_count_reset():
    tracker = following()
    for tick in range(29, 35):
        clear = tick not in (29, 32)
        assert frame(tracker, tick, sample(1.52 + 0.04 * (tick - 28)), clear=clear) == "WAIT"
    assert frame(tracker, 35, sample(1.80)) == "FOLLOW"


def test_alternating_people_cannot_share_three_confirmations():
    tracker = following()
    assert frame(tracker, 29, Person((1.56, 0))) == "WAIT"
    assert frame(tracker, 30, sample(1.60, width=0.24)) == "WAIT"
    assert frame(tracker, 31, sample(1.64, width=0.36)) == "LOST"
    assert frame(tracker, 32, sample(1.68, width=0.24)) == "LOST"


def test_camera_gap_with_a_second_person_never_auto_recovers():
    tracker = following()
    assert frame(tracker, 29, Person((1.56, 0)), sample(1.56, 0.50)) == "LOST"
    assert frame(tracker, 30, sample(1.6)) == "LOST"


@pytest.mark.parametrize("jump", [Person((1.60, -0.25)), sample(1.60, -0.25)])
def test_lidar_jump_during_camera_gap_or_first_recovery_is_terminal(jump):
    tracker = following()
    assert frame(tracker, 29, Person((1.56, 0.25))) == "WAIT"
    assert frame(tracker, 30, jump) == "LOST"
    for i in range(3):
        assert frame(tracker, 31 + i, sample(1.64 + i * 0.04)) == "LOST"


def test_distinct_far_person_does_not_block_target():
    tracker = following()
    assert frame(tracker, 29, sample(1.2, 0.9), sample(1.56)) == "FOLLOW"
    assert tracker.target_at(2.9) == (1.56, 0.0)


def test_merged_depth_clusters_are_reported_as_ambiguous():
    rgb = np.full((20, 12, 3), 120, dtype=np.uint8)
    xy = np.zeros((20, 12, 2))
    xy[:, :6, 0] = 1.25
    xy[:, 6:, 0] = 1.88
    merged = observe((1.56, 0), rgb, xy)
    assert merged.merged
    assert frame(following(), 29, merged) == "LOST"


@pytest.mark.parametrize("tick, delay", [(28, 0), (27, 0), (31, 0), (29, MAX_AGE), (29, -0.01)])
def test_bad_clock_or_stale_data_invalidates_lock(tick, delay):
    tracker = following()
    assert frame(tracker, tick, sample(1.56), delay=delay) == "LOST"
    assert frame(tracker, 32, sample(1.68)) == "LOST"


def test_expiry_without_another_frame_and_immediate_revocation():
    tracker = following()
    assert tracker.target_at(2.8 + MAX_AGE) is None
    tracker = following()
    assert tracker.target_at(2.89)
    assert frame(tracker, 29, Person((1.56, 0))) == "WAIT"
    assert tracker.target_at(2.91) is None


@pytest.mark.parametrize("invalid", [
    None, Person((float("nan"), 0)), Person((1.56, 0), Profile(((0,), (1, 2)), (0.1, 0.2, 0.3))),
    Person((1.56, 0), Profile(((1.0,) * 16,) * 2, (0.1, 0.2, 0.3))),
])
def test_invalid_candidates_fail_closed(invalid):
    tracker = following()
    assert frame(tracker, 29, invalid) == "LOST"


def test_depth_and_lidar_must_agree_and_both_regions_must_be_visible():
    rgb = np.full((20, 12, 3), 120, dtype=np.uint8)
    xy = np.zeros((20, 12, 2))
    xy[:, :, 0] = 1.2
    xy[:, :, 1] = np.linspace(-0.15, 0.15, 12)
    assert observe((1.2, 0), rgb, xy).profile.widths == pytest.approx((0.3, 0.3, 0.3))
    assert observe((1.2, 0.4), rgb, xy).profile is None
    assert observe((1.2, 0), rgb, None).profile is None
    xy[-6:] = np.nan
    assert observe((1.2, 0), rgb, xy).profile is None


def test_random_crossings_and_gaps():
    """Vary detection order, position noise, leg width, gap length and distractors."""
    rng = random.Random(45041)
    initial = following()
    for trial in range(1000):
        tracker = deepcopy(initial)
        case = ("crossing", "camera_gap", "lookalike", "total_loss")[trial % 4]
        offset = rng.uniform(-0.02, 0.02)
        gap = rng.randint(1, 5)
        recoverable = case in ("crossing", "camera_gap")
        for step in range(1, gap + 5):
            x = 1.52 + 0.04 * step + rng.uniform(-0.006, 0.006)
            y = offset + rng.uniform(-0.006, 0.006)
            target = sample(x, y, width=rng.uniform(0.286, 0.314))
            group = [target]
            if step <= gap:
                if case == "crossing":
                    group.append(sample(x - rng.uniform(0.35, 0.55), rng.uniform(-0.16, 0.16), color=(215, 50, 10)))
                elif case == "camera_gap":
                    group = [Person(target.xy)]
                elif case == "lookalike":
                    group.append(sample(x, y + rng.choice([1, -1]) * rng.uniform(0.02, 0.57)))
                else:
                    group = []
            rng.shuffle(group)
            tick = 28 + step
            state = frame(tracker, tick, *group)
            expected = target.xy if recoverable and step >= gap + 3 else None
            assert tracker.target_at(tick / 10) == expected, (trial, step, case, state)
