"""December safety regressions, offline: real motion core, no ROS or device imports."""
import math
import threading
from concurrent.futures import Future
from types import SimpleNamespace as NS

import numpy as np
import pytest

from test_review_fixes import methods_of
from so100_driver.calib import JOINTS, Calibration
from so100_driver.hardware import SimArm
from so100_driver.motion import Motion, Trajectory, names_to_ids
from so100_driver.tabletop import fit_plane
from so100_driver.task_rules import Failed, allowed_while_hot


class Clock:
    def __init__(self):
        self.now = 0.0
        self.hook = lambda: None

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds
        self.hook()


class ActionHandle:
    def __init__(self, target=0.0):
        self.request = NS(command=NS(position=target))
        self.accepted = True
        self.is_cancel_requested = False
        self.state = "executing"
        self.cancel_count = 0
        self.result = NS(status=4, result=NS(error_code=0))

    def cancel_goal_async(self):
        self.cancel_count += 1

    def get_result_async(self):
        return self.result

    def canceled(self):
        self.state = "canceled"

    def abort(self):
        self.state = "aborted"

    def succeed(self):
        self.state = "succeeded"


def task():
    cls = methods_of("pick_place_node.py", "PickPlace", {"run_action", "stop_motion"}, {
        "Failed": Failed, "GOAL_SUCCEEDED": 4, "GOAL_CANCELED": 5,
        "Trigger": NS(Request=lambda: object())})
    t = cls()
    t.preempt = t.cancel_requested = False
    t.current = None
    t.lock = threading.Lock()
    t.stops = []
    t.driver_stop = NS(service_is_ready=lambda: True, call_async=t.stops.append)
    t.wait = lambda future, timeout: future
    return t


def client(handle, send=None):
    return NS(wait_for_server=lambda **kw: True, send_goal_async=send or (lambda _: handle))


@pytest.mark.parametrize("phase", ["accepting", "planning"])
def test_stop_cancels_movegroup_before_it_can_execute(phase):
    t, h = task(), ActionHandle()
    executed = []

    def send(_):
        if phase == "accepting":
            t.stop_motion()
        return h

    def planning():
        if phase == "planning":
            t.stop_motion()
        if not h.cancel_count:
            executed.append("trajectory sent to controller")
        return h.result

    h.get_result_async = planning
    with pytest.raises(Failed) as exc:
        t.run_action(client(h, send), object(), 60, "MoveIt")
    assert exc.value.code == "STOPPED"
    assert executed == []
    assert h.cancel_count >= 1
    assert len(t.stops) == 1
    assert t.current is None


def test_timed_out_acceptance_cancels_its_late_handle_even_after_a_new_task():
    t, h, future = task(), ActionHandle(), Future()
    t.wait = lambda *_: None
    with pytest.raises(Failed):
        t.run_action(client(h, lambda _: future), object(), 60, "MoveIt")
    newer = ActionHandle()
    t.current = newer
    t.cancel_requested = False
    future.set_result(h)
    assert h.cancel_count == 1
    assert newer.cancel_count == 0
    assert t.current is newer


def test_completed_action_does_not_clear_a_newer_handle():
    t, old, newer = task(), ActionHandle(), ActionHandle()

    def completed():
        t.current = newer
        return old.result

    old.get_result_async = completed
    t.run_action(client(old), object(), 60, "move")
    assert t.current is newer


def test_preemption_while_accepting_still_cancels_and_cleans_up():
    t, h = task(), ActionHandle()

    def send(_):
        t.preempt = True
        return h

    with pytest.raises(Failed) as exc:
        t.run_action(client(h, send), object(), 60, "rest")
    assert exc.value.code == "STOPPED"
    assert h.cancel_count == 1
    assert t.current is None


def driver(clock):
    class Result:
        position = effort = 0.0
        reached_goal = stalled = False

    cls = methods_of("driver_node.py", "Driver", {"exec_grip", "set_fault", "end_traj", "update_grip"}, {
        "time": clock, "math": math, "rclpy": NS(ok=lambda: True),
        "GripperCommand": NS(Result=Result), "allowed_while_hot": allowed_while_hot,
        "names_to_ids": names_to_ids})
    d = cls()
    d.lock = threading.RLock()
    d.calib = Calibration.from_zero({j: 2048 for j in JOINTS})
    for joint in JOINTS:
        d.calib.data[joint].update(min=100, max=4000)
    d.present = {j: 2048 for j in JOINTS}
    d.present["gripper"] = round(d.calib.to_raw("gripper", .8))
    d.motion = Motion(d.calib, {})
    d.motion.hold(d.present)
    d.arm = SimArm(names_to_ids(d.present))
    d.arm.set_torque(True)
    d.ensure_enabled = lambda **kw: None
    d.grip_load = lambda: 0.0
    d.health, d.fault, d.last_read = {}, None, clock.now
    d.get_logger = lambda: NS(error=lambda _: None)
    return d


@pytest.mark.parametrize("target", [0.0, 1.2])
def test_gripper_cancel_freezes_only_its_own_motion(target):
    clock = Clock()
    d, h = driver(clock), ActionHandle(target)
    trajectory = Trajectory(["shoulder_lift"], [(0., [0.]), (1., [.5])], 0.)
    d.motion.set_trajectory(trajectory)
    before = d.present["gripper"]
    clock.hook = lambda: setattr(h, "is_cancel_requested", True)
    d.exec_grip(h)
    goals = d.motion.step(clock.now, d.present, .02)
    assert h.state == "canceled"
    assert d.grip is None
    assert goals["gripper"] == before
    assert d.motion.traj is trajectory
    assert goals["shoulder_lift"] > 2048


def test_replaced_gripper_cannot_cancel_the_new_goal():
    clock = Clock()
    d, h = driver(clock), ActionHandle()
    newer = {"since": 0., "last": d.present["gripper"], "stalled": False}

    def replace():
        d.motion.set_target("gripper", 1.2)
        d.grip = newer
        h.is_cancel_requested = True

    clock.hook = replace
    d.exec_grip(h)
    assert d.grip is newer
    assert d.motion.target["gripper"] > d.present["gripper"]
    assert h.state in ("aborted", "canceled")


def test_gripper_fault_aborts_and_keeps_the_hardware_hold():
    clock = Clock()
    d, h = driver(clock), ActionHandle()
    hold = []

    def fault():
        if not d.fault:
            d.set_fault("lost contact with servos", -100)
            hold.append(d.arm.goal[6])

    clock.hook = fault
    result = d.exec_grip(h)
    assert h.state == "aborted"
    assert not result.reached_goal and not result.stalled
    assert clock.now < .1
    assert d.motion.target["gripper"] == 2048
    assert d.arm.goal[6] == hold[0]


def test_stale_gripper_feedback_cannot_be_reported_as_a_successful_stall():
    clock = Clock()
    d, h = driver(clock), ActionHandle()
    result = d.exec_grip(h)  # no timer ticks or fresh servo reads
    assert h.state == "aborted"
    assert not result.reached_goal and not result.stalled
    assert clock.now < 5.0
    assert d.motion.target["gripper"] == 2048


@pytest.mark.parametrize("target", [math.nan, math.inf, -math.inf])
def test_nonfinite_gripper_goal_is_rejected_before_enabling_or_moving(target):
    clock = Clock()
    d, handle = driver(clock), ActionHandle(target)
    enabled = []
    d.ensure_enabled = lambda **kwargs: enabled.append(kwargs)
    before = dict(d.motion.target)
    result = d.exec_grip(handle)
    assert handle.state == "aborted"
    assert not result.reached_goal and not result.stalled
    assert enabled == []
    assert d.motion.target == before


@pytest.mark.parametrize("finish", ["reached", "stalled"])
def test_fresh_gripper_feedback_still_allows_reaching_or_holding(finish):
    clock = Clock()
    d, h = driver(clock), ActionHandle()

    def feedback():
        d.last_read = clock.now
        if finish == "reached":
            d.present["gripper"] = 2048
        else:
            d.update_grip(clock.now)

    clock.hook = feedback
    result = d.exec_grip(h)
    assert h.state == "succeeded"
    assert result.reached_goal is (finish == "reached")
    assert result.stalled is (finish == "stalled")


def point(seconds=0, nanos=0, positions=None, **kwargs):
    return NS(time_from_start=NS(sec=seconds, nanosec=nanos),
              positions=[0.] if positions is None else positions,
              velocities=kwargs.get("velocities", []), accelerations=kwargs.get("accelerations", []),
              effort=kwargs.get("effort", []))


@pytest.mark.parametrize("names, points", [
    ([], [point()]), (["unknown"], [point()]),
    (["shoulder_lift", "shoulder_lift"], [point(positions=[0., 0.])]),
    (["shoulder_lift"], []), (["shoulder_lift"], [point(positions=[])]),
    (["shoulder_lift"], [point(positions=[0., 1.])]),
    (["shoulder_lift"], [point(positions=[math.nan])]),
    (["shoulder_lift"], [point(positions=[math.inf])]),
    (["shoulder_lift"], [point(velocities=[math.nan])]),
    (["shoulder_lift"], [point(accelerations=[0., 0.])]),
    (["shoulder_lift"], [point(effort=[math.inf])]),
    (["shoulder_lift"], [point(-1)]),
    (["shoulder_lift"], [point(0, -1)]),
    (["shoulder_lift"], [point(0, 1_000_000_000)]),
    (["shoulder_lift"], [point(math.nan)]),
    (["shoulder_lift"], [point(), point()]),
    (["shoulder_lift"], [point(1), point()]),
])
def test_malformed_trajectory_is_rejected_without_replacing_active_motion(names, points):
    cls = methods_of("driver_node.py", "Driver", {"accept_traj"}, {
        "math": math, "JOINTS": JOINTS, "GoalResponse": NS(ACCEPT="accept", REJECT="reject")})
    d = cls()
    d.get_logger = lambda: NS(error=lambda _: None)
    active = object()
    d.running = active
    assert d.accept_traj(NS(trajectory=NS(joint_names=names, points=points))) == "reject"
    assert d.running is active


@pytest.mark.parametrize("points", [[point()], [point(1)], [point(), point(0, 1)]])
def test_valid_trajectory_accepts_zero_or_positive_first_time(points):
    cls = methods_of("driver_node.py", "Driver", {"accept_traj"}, {
        "math": math, "JOINTS": JOINTS, "GoalResponse": NS(ACCEPT="accept", REJECT="reject")})
    d = cls()
    d.get_logger = lambda: NS(error=lambda _: None)
    assert d.accept_traj(NS(trajectory=NS(joint_names=["shoulder_lift"], points=points))) == "accept"


def test_plane_refit_uses_linear_memory_and_preserves_the_plane(monkeypatch):
    svd = np.linalg.svd
    allocations = []

    def observe(*args, **kwargs):
        u, values, vt = svd(*args, **kwargs)
        allocations.append(u.nbytes)
        return u, values, vt

    monkeypatch.setattr(np.linalg, "svd", observe)
    xy = np.random.default_rng(3).uniform(-.5, .5, (600, 2))
    n, d, inliers = fit_plane(np.column_stack((xy, np.ones(600))), iters=3)
    np.testing.assert_allclose(n, [0., 0., -1.], atol=1e-10)
    assert d == pytest.approx(1.)
    assert inliers.all()
    assert allocations and max(allocations) <= 600 * 3 * 8
