"""Exercise command dispatch with local stand-ins for the ROS message classes."""
import importlib.util
import json
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

from voice_assistant.input_safety import MotionLimits


class Twist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0)
        self.angular = SimpleNamespace(z=0.0)


@pytest.fixture
def bridge(monkeypatch):
    for name, attrs in {
        "rclpy": {},
        "rclpy.node": {"Node": object},
        "geometry_msgs.msg": {"Twist": Twist},
        "std_msgs.msg": {"Empty": object, "String": SimpleNamespace},
        "std_srvs.srv": {"Trigger": object},
    }.items():
        module = ModuleType(name)
        vars(module).update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    source = Path(__file__).parents[1] / "voice_assistant" / "command_bridge_node.py"
    spec = importlib.util.spec_from_file_location("bridge_under_test", source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    node = object.__new__(module.CommandBridge)
    velocity, states = [], []
    node.pub = SimpleNamespace(publish=velocity.append)
    node.pub_state = SimpleNamespace(publish=states.append)
    node.get_logger = lambda: SimpleNamespace(info=lambda _text: None)
    node.limits = MotionLimits()
    node.active = Twist()
    node.active.linear.x = 0.1
    node.until = float("inf")  # an existing timed command has not expired
    return node, velocity, states


@pytest.mark.parametrize(("action", "message"), [
    ("go_to", "I cannot go to named places without navigation."),
    ("look_at", "I cannot aim the camera at named objects."),
    ("follow_me", "The person follower handles follow_me."),
])
def test_command_bridge_stops_its_timed_motion_and_reports_the_result(bridge, action, message):
    node, velocity, states = bridge
    node._on_cmd(SimpleNamespace(data=json.dumps({"action": action, "params": {"target": "kitchen"}})))
    node._tick()

    assert node.until == 0.0
    assert [(twist.linear.x, twist.angular.z) for twist in velocity] == [(0.0, 0.0)]
    assert [state.data for state in states] == [message]
