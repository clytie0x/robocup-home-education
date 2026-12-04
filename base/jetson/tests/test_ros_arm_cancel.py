"""ROS action transport lifecycle with local futures and message boundaries only."""
import sys
import threading
from concurrent.futures import Future
from types import ModuleType, SimpleNamespace as NS

import pytest

from floor_pick import ARM, RosArm
from bag_arm import BagArm, Jobs, RosConsoleArm
from test_floor_pick import KIN


def ready(value):
    future = Future()
    future.set_result(value)
    return future


@pytest.fixture
def transport(monkeypatch):
    for name, attrs in {
        "builtin_interfaces.msg": {"Duration": lambda **kw: NS(**kw)},
        "control_msgs.msg": {"JointTolerance": lambda **kw: NS(**kw)},
        "trajectory_msgs.msg": {"JointTrajectoryPoint": lambda **kw: NS(**kw)},
        "geometry_msgs.msg": {"PoseStamped": lambda: NS(header=NS(), pose=NS(position=NS(), orientation=NS()))},
        "rclpy.action": {"ActionClient": lambda *args: None},
        "so100_interfaces.action": {name: NS(Goal=lambda: NS()) for name in ("Home", "PickBag", "Place")},
    }.items():
        module = ModuleType(name)
        vars(module).update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    arm = object.__new__(RosArm)
    arm._goal = None
    arm._action_lock = threading.RLock()
    arm._stop_epoch = 0
    arm.cancelled = lambda: False
    arm.FJT = NS(Goal=lambda: NS(trajectory=NS(points=[])))
    arm.GC = NS(Goal=lambda: NS(command=NS()))
    arm.Trigger = NS(Request=lambda: NS())
    arm._stop = NS(wait_for_service=lambda **kw: True, call_async=lambda req: ready(None))
    arm._wait = lambda future, *args, **kwargs: (future.result(), "")
    return arm


def action(arm, result=None):
    handle = NS(accepted=True, canceled=0, executed=False)

    def cancel():
        handle.canceled += 1
        return ready(None)

    def execute():
        handle.executed = not handle.canceled
        return ready(result or NS(status=4, result=NS(
            success=True, error_code=0, error_string="", message="done",
            position=0.0, reached_goal=True, stalled=False)))

    handle.cancel_goal_async = cancel
    handle.get_result_async = execute
    client = NS(wait_for_server=lambda **kw: True, send_goal_async=lambda goal: ready(handle))
    arm._traj = arm._grip = client
    arm._api = {"home": client}
    return client, handle


def command(arm, kind):
    if kind == "follow":
        return arm.follow([(1.0, {joint: 0.0 for joint in ARM})], 3.0)[0]
    if kind == "arm_task":
        return arm.arm_task("home", 3.0)[0]
    if kind == "console":
        console = object.__new__(RosConsoleArm)
        console.t, console._goal = arm, None
        return console._action(arm._traj, object(), 3.0, "console move")[0] is not None
    return arm.grip(0.0, 3.0)["ok"]


@pytest.mark.parametrize("kind", ["follow", "arm_task", "grip", "console"])
@pytest.mark.parametrize("phase", ["server", "acceptance"])
def test_stop_during_dispatch_cancels_old_work_and_allows_new_commands(transport, kind, phase):
    arm = transport
    client, handle = action(arm)
    if phase == "server":
        client.wait_for_server = lambda **kwargs: (arm.stop(), True)[1]
    else:
        wait = arm._wait
        pending = ready(handle)
        client.send_goal_async = lambda goal: pending

        def stopped(future, *args, **kwargs):
            if future is pending:
                arm.stop()
            return wait(future, *args, **kwargs)
        arm._wait = stopped
    assert command(arm, kind) is False
    assert not handle.executed
    if phase == "acceptance":
        assert handle.canceled == 1
    action(arm)
    assert command(arm, kind) is True


@pytest.mark.parametrize("kind", ["follow", "arm_task", "grip", "console"])
def test_acceptance_timeout_cancels_late_goal_without_touching_new_work(transport, kind):
    arm = transport
    client, old = action(arm)
    pending = Future()
    client.send_goal_async = lambda goal: pending
    wait = arm._wait
    arm._wait = lambda future, *args, **kwargs: (None, "TIMEOUT") if future is pending else wait(future, *args, **kwargs)
    assert command(arm, kind) is False
    _, newer = action(arm)
    assert command(arm, kind) is True
    pending.set_result(old)
    assert old.canceled == 1 and not old.executed
    assert newer.canceled == 0 and newer.executed


@pytest.mark.parametrize("status, reached, stalled, ok", [
    (6, False, False, False), (5, True, False, False), (4, False, False, False),
    (4, True, False, True), (4, False, True, True),
])
def test_gripper_reports_action_status_and_grasp_feedback(transport, status, reached, stalled, ok):
    action(transport, NS(status=status, result=NS(position=0.0, reached_goal=reached, stalled=stalled)))
    assert transport.grip(0.0, 3.0)["ok"] is ok


@pytest.mark.parametrize("kind", ["follow", "arm_task", "grip", "console"])
def test_stop_during_result_wait_cancels_and_refuses_success(transport, kind):
    _, handle = action(transport)
    original = handle.get_result_async

    def stopped_result():
        transport.stop()
        return original()

    handle.get_result_async = stopped_result
    assert command(transport, kind) is False
    assert handle.canceled == 1
    assert transport._goal is None


@pytest.mark.parametrize("kind", ["follow", "arm_task", "grip", "console"])
def test_old_result_cleanup_keeps_an_active_newer_handle(transport, kind):
    _, old = action(transport)
    newer = NS(canceled=0)
    original = old.get_result_async

    def replaced_result():
        future = original()
        transport._goal = newer
        return future

    old.get_result_async = replaced_result
    assert command(transport, kind) is True
    assert transport._goal is newer


@pytest.mark.parametrize("kind", ["follow", "arm_task", "grip", "console"])
def test_bag_job_latch_blocks_old_work_and_only_an_accepted_claim_clears_it(transport, kind):
    bag = BagArm(KIN, transport, detector=object(), event=lambda _: None, log=lambda _: None)
    jobs = Jobs(bag, log=lambda _: None)
    _, handle = action(transport)
    jobs.stop(transport.stop)
    assert command(transport, kind) is False
    assert not handle.executed
    assert jobs.claim("home") is True
    assert command(transport, kind) is True
    jobs.stop(transport.stop)
    assert jobs.claim("center") is False
    assert jobs.claim(None) is True
    assert command(transport, kind) is False
    assert jobs.claim("home") is True
    assert command(transport, kind) is True
