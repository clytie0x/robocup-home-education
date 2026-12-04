"""Real node methods with local ROS, audio and HTTP boundaries; no devices or servers."""
import ast
import importlib.util
import json
import sys
import threading
from pathlib import Path
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest


PACKAGE = Path(__file__).parents[1]


@pytest.fixture
def load_node(monkeypatch):
    class Node:
        overrides = {}

        def __init__(self, name):
            self.parameters = {}
            self.outputs = {}

        def declare_parameter(self, name, default):
            self.parameters[name] = self.overrides.get(name, default)

        def get_parameter(self, name):
            return SimpleNamespace(value=self.parameters[name])

        def create_publisher(self, message, topic, depth):
            self.outputs[topic] = []
            return SimpleNamespace(publish=self.outputs[topic].append)

        def create_subscription(self, *args):
            pass

        def get_logger(self):
            return SimpleNamespace(info=lambda *args: None, error=lambda *args: None)

    for name, attrs in {
        "rclpy": {},
        "rclpy.node": {"Node": Node},
        "std_msgs.msg": {"String": SimpleNamespace, "Bool": SimpleNamespace, "Empty": object},
        "sounddevice": {},
        "requests": {"post": lambda *args, **kwargs: None},
        "webrtcvad": {"Vad": lambda mode: None},
    }.items():
        module = ModuleType(name)
        vars(module).update(attrs)
        monkeypatch.setitem(sys.modules, name, module)

    def load(name, overrides=None):
        Node.overrides = overrides or {}
        spec = importlib.util.spec_from_file_location(name + "_under_test", PACKAGE / "voice_assistant" / (name + ".py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        # Constructors still set real defaults, queues and state, but cannot start audio/ROS workers.
        module.threading = SimpleNamespace(
            Thread=lambda **kwargs: SimpleNamespace(start=lambda: None),
            Lock=threading.Lock, Event=threading.Event)
        node = module.LlmNode() if name == "llm_node" else module.SttNode()
        return module, node

    return load


@pytest.mark.parametrize("old_reply", ["move", "request_error", "invalid_object"])
def test_stop_discards_inflight_answer_but_accepts_a_new_command(load_node, monkeypatch, old_reply):
    module, node = load_node("llm_node")
    entered, release, completed = threading.Event(), threading.Event(), threading.Event()

    def response(url, json, timeout):
        text = json["messages"][-1]["content"]
        if text == "move forward one meter":
            entered.set()
            assert release.wait(3), "test did not release the old HTTP response"
            if old_reply == "request_error":
                raise RuntimeError("offline request failed")
            out = [] if old_reply == "invalid_object" else {
                "reply": "Moving forward.", "action": "move_forward", "params": {"distance": 1}}
        else:
            assert text == "move backward one meter"
            out = {"reply": "Moving backward.", "action": "move_backward", "params": {"distance": 1}}
        return SimpleNamespace(raise_for_status=lambda: None, json=lambda: {
            "choices": [{"message": {"content": __import__("json").dumps(out)}}]})

    monkeypatch.setattr(module.requests, "post", response)
    module.rclpy.ok = lambda: not completed.is_set()
    intents = node.outputs["/robot/intent"]

    def publish(message):
        intents.append(message)
        if json.loads(message.data)["action"] == "move_backward":
            completed.set()

    node.pub_intent.publish = publish
    node._on_text(SimpleNamespace(data="move forward one meter"))
    worker = threading.Thread(target=node._worker)
    worker.start()
    try:
        assert entered.wait(3), "real worker did not enter the request"
        node._on_text(SimpleNamespace(data="turn left"))  # waiting work must also be discarded
        node._on_text(SimpleNamespace(data="stop"))
        node._on_text(SimpleNamespace(data="move backward one meter"))
        release.set()
        assert completed.wait(3), "a fresh command after STOP was not processed"
    finally:
        release.set()
        completed.set()
        worker.join(3)
    assert not worker.is_alive()
    assert [json.loads(message.data)["action"] for message in intents] == ["stop", "move_backward"]
    assert [json.loads(message.data)["action"] for message in node.outputs["/llm/response"]] == ["move_backward"]
    assert [turn["content"] for turn in node.history if turn["role"] == "user"] == ["stop", "move backward one meter"]


@pytest.mark.parametrize("text", [
    "Stop, don't go there", "No, stop!", "Never mind, stop", "Please do not hit the wall, stop",
    "don't stop, stop here", "don't move",
])
def test_an_affirmative_stop_clause_uses_the_fast_path(load_node, text):
    _, node = load_node("llm_node")
    node._on_text(SimpleNamespace(data=text))
    assert [json.loads(message.data)["action"] for message in node.outputs["/robot/intent"]] == ["stop"]
    assert node.jobs.empty()


@pytest.mark.parametrize("text", ["don't stop", "do not stop", "never stop", "nonstop", "don't drop the bag"])
def test_negated_and_embedded_stop_words_do_not_run_fast_commands(load_node, text):
    _, node = load_node("llm_node")
    node._on_text(SimpleNamespace(data=text))
    assert node.outputs["/robot/intent"] == []


@pytest.mark.parametrize("configured", [False, True], ids=["constructor-default", "params-yaml"])
@pytest.mark.parametrize("text", ["Left.", "Right."])
def test_spoken_bag_side_survives_the_actual_stt_settings(load_node, configured, text):
    overrides = {}
    if configured:
        # This YAML value is an inline Python-compatible list; consume it without adding PyYAML.
        line = next(line for line in (PACKAGE / "config" / "params.yaml").read_text().splitlines()
                    if line.strip().startswith("single_word_allow:"))
        overrides["single_word_allow"] = ast.literal_eval(line[line.index("["):line.index("]") + 1])
    _, node = load_node("stt_node", overrides)
    node._whisper = lambda pcm: text  # the external speech server's transcript
    node._transcribe(np.zeros(4800, dtype=np.int16))
    assert [message.data for message in node.outputs["/speech/heard"]] == [text]
    node._whisper = lambda pcm: "You."
    node._transcribe(np.zeros(4800, dtype=np.int16))
    assert [message.data for message in node.outputs["/speech/heard"]] == [text]
