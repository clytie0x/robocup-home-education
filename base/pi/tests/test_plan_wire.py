"""The planner's deployed JSON-line protocol, exercised without robot hardware."""

import json
import math
import socket
from concurrent.futures import ThreadPoolExecutor

import plan_server
from hmc import navigation, world


def test_plan_server_accepts_fragmented_requests_and_returns_matching_ids(monkeypatch):
    # The real planner adapts process-global settings; restore them for other tests.
    monkeypatch.setattr(world, "ROBOT_RADIUS", world.ROBOT_RADIUS)
    monkeypatch.setattr(navigation, "CLOSE_PLAN", navigation.CLOSE_PLAN)
    monkeypatch.setattr(navigation, "TOWARD_UNREACHABLE", navigation.TOWARD_UNREACHABLE)
    client, service = socket.socketpair()
    request = {
        "id": 41,
        "start": [0.0, 0.0],
        "goal": [1.0, 0.0],
        "shapes": [["Circle", 0.5, 0.0, 0.1]],
        "near_side": False,
        "heading": 0.0,
        "robot_radius": 0.16,
        "close_plan": True,
    }
    with service, ThreadPoolExecutor(max_workers=1) as thread:
        worker = thread.submit(plan_server.serve, service)
        with client:
            client.settimeout(5)
            with client.makefile("rb") as responses:
                wire = json.dumps(request).encode()
                client.sendall(wire[:20])
                client.sendall(wire[20:] + b"\n")
                first = json.loads(responses.readline())
                client.sendall(json.dumps(dict(request, id=42)).encode() + b"\n")
                second = json.loads(responses.readline())
        worker.result(timeout=5)
    assert set(first) == {"id", "path", "seconds"}
    assert (first["id"], second["id"]) == (41, 42)
    assert first["path"] == second["path"]
    assert first["path"] and first["path"][-1] == request["goal"]
    assert any(abs(y) > 0.1 for _, y in first["path"])
    assert math.isfinite(first["seconds"]) and first["seconds"] >= 0


def test_plan_server_selects_latest_complete_message():
    latest = plan_server.newest([b'{"id": 4}', b'{"id": 5}'])
    assert latest == {"id": 5}
    assert plan_server.newest([]) is None
