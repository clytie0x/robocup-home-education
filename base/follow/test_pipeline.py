"""Sensor-to-command acceptance tests. No ports, cameras or motors required."""

from dataclasses import replace
import json
import math
from pathlib import Path
import struct

import numpy as np
import pytest

from .__main__ import main
from .control import Command, Follower, MAX_SPEED, MAX_TURN, STOP, steer
from .perception import leg_pairs, perceive
from .recording import load, save
from .report import snapshot
from .sensors import LaserStream, Mount, decode_feedback, decode_scan, project, scan_points
from .simulation import Walker, course, demo, render
from .tracker import Pose

FIXTURES = Path(__file__).resolve().parents[1] / "pi/tests/fixtures"
MOUNT = Mount()


def test_stream_handles_fragment_boundaries_and_discards_partial_turns():
    def packet(angle):
        word = (angle << 7) | 1
        checksum = 0x55AA ^ 0x0100 ^ 60 ^ 4000
        return struct.pack("<HBBHHHBH", 0x55AA, 0, 1, word, word, checksum, 60, 4000)

    stream = LaserStream()
    data = b"".join(packet(i % 360) for i in range(350, 721))
    scans = []
    for start in range(0, len(data), 17):
        scans.extend(stream.feed(data[start:start + 17]))
    assert len(scans) == 1
    assert scans[0][:, 0].tolist() == list(range(360))
    assert scan_points(scans[0], MOUNT).shape == (360, 2)
    with pytest.raises(ValueError, match="broken_sweep"):
        stream.feed(packet(12))
    assert not stream.feed(packet(359) + packet(0))


def test_lds03_captured_packets_and_corruption():
    raw = bytearray.fromhex((FIXTURES / "lidar-4-packets.hex").read_text().strip())
    decoded = decode_scan(raw)
    assert decoded.shape == (100, 2)
    assert np.all((np.diff(decoded[:25, 0]) % 360) < 5)
    with pytest.raises(ValueError, match="incomplete_scan"):
        scan_points(decoded, MOUNT)
    with pytest.raises(ValueError):
        decode_scan(raw[:-1])
    raw[40] ^= 1
    with pytest.raises(ValueError, match="bad_checksum"):
        decode_scan(raw)


@pytest.mark.parametrize("filename", ["stood-2-25m-from-operator-2026-11-15", "wall-beside-operator-2026-11-15"])
def test_recorded_ambiguous_returns_are_retained_as_unknown(filename):
    record = json.loads((FIXTURES / (filename + ".json")).read_text())
    scan = np.asarray(record["scan"])
    # These archived scans already contain base-frame bearings.
    scan[:, 0] = (MOUNT.laser_front_deg - scan[:, 0]) % 360
    people = leg_pairs(scan_points(scan, MOUNT))
    pose = Pose(*record["pose"])
    assert any(p.merged and math.dist(pose.world(p.xy), record["operator"]) < 0.2 for p in people)
    assert not any(p.profile for p in people)


def test_stm32_protocol_and_limits():
    odometry = b"Ox:+001.00,y:-000.50,th:+000.86#\r\n"
    status = b"Eleft:+0000000,right:+0000000,pwm:+000,+000,flags:04#"
    assert decode_feedback(odometry, status) == (Pose(1.0, -0.5, 0.86), 4)
    for args in [(odometry[:-4], status), (odometry, status[:-1]), (odometry.replace(b"001.00", b"nan"), status)]:
        with pytest.raises(ValueError):
            decode_feedback(*args)
    assert Command(0.12, -0.49).packet() == b"F012|-049#"
    assert Command(0, 0.1).packet() == b"F000|+010#"
    for command in [STOP, Command(-0.01, 0), Command(0.13, 0), Command(0, 0.5), Command(float("nan"), 0)]:
        assert command.packet() == b"S#"


@pytest.mark.parametrize("mirrored", [True, False])
def test_aligned_rgbd_left_right_and_width(mirrored):
    mount = replace(MOUNT, mirrored=mirrored)
    frame = render(0, [Walker(1.35, 0.19)], mount=mount)
    scene = perceive(frame, mount, 0.57)
    assert len(scene.people) == 1 and scene.obstacle is None
    person = scene.people[0]
    assert person.xy == pytest.approx((1.35, 0.19), abs=0.02)
    assert person.profile.widths == pytest.approx((0.36,) * 3, abs=0.025)
    xyz = project(frame.depth, mount)
    assert np.isnan(xyz[frame.depth < 500]).all()


@pytest.fixture
def moving():
    follower = Follower(MOUNT)
    frames = iter(demo())
    for _ in range(28):
        frame = next(frames)
        command = follower.step(frame, frame.scan_at)
    assert command.speed > 0
    return follower, next(frames)


@pytest.mark.parametrize("change,reason", [
    (dict(estop=True), "emergency_stop"),
    (dict(faults=1), "wheel_fault"),
    (dict(faults=4), "wheel_timeout"),
    (dict(faults=128), "wheel_fault"),
    (dict(pose=Pose(1.0, 0, 0)), "odometry_jump"),
    (dict(pose=Pose(0, 0, math.nan)), "invalid_odometry"),
    (dict(scan_at=2.7), "repeated_input"),
    (dict(rgb_at=2.7), "repeated_input"),
    (dict(depth_at=2.71), "unsynchronized"),
    (dict(odom_at=2.1), "stale_input"),
    (dict(scan_at=3.0), "stale_input"),
])
def test_faults_stop_and_latch(moving, change, reason):
    controller, frame = moving
    assert controller.step(replace(frame, **change), 2.8) == STOP
    assert controller.decision.reason == reason
    assert controller.command_at(2.81) == STOP
    assert controller.step(frame, 2.82) == STOP


def test_powerup_timeout_bit_does_not_mask_encoder_faults():
    controller = Follower(MOUNT)
    frame = render(0, [Walker(1.2)])
    assert controller.step(replace(frame, faults=4), 0) == STOP
    assert controller.decision.state == "SELECT"
    controller = Follower(MOUNT)
    assert controller.step(replace(frame, faults=5), 0) == STOP
    assert controller.decision.state == "FAULT"


def test_timeout_without_frames_cannot_resurrect_the_command(moving):
    controller, frame = moving
    assert controller.command_at(2.90).speed > 0
    assert controller.command_at(2.95) == STOP
    assert controller.command_at(2.71) == STOP
    assert controller.step(frame, 2.99) == STOP
    assert controller.decision.reason == "watchdog"


def test_no_departure_from_odometry_drift():
    control = Follower(MOUNT)
    for index in range(27):
        pose = Pose(0, 0, max(index - 20, 0) * 0.03)
        frame = render(index / 10, [Walker(1.2)], pose=pose)
        assert control.step(frame, frame.scan_at) == STOP


@pytest.mark.parametrize("case", ["blank", "short", "missing", "box", "laser", "double", "gap", "wrong_shape"])
def test_blind_regions_and_obstacles_force_stop(moving, case):
    control, frame = moving
    if case == "blank":
        frame.depth[86:] = 0
    elif case == "short":
        frame.depth[92:118, 65:94] = 250
    elif case == "missing":
        frame = replace(frame, depth=None)
    elif case == "box":
        frame = render(2.8, [Walker(1.48)], obstacle=True)
    elif case == "laser":
        frame.scan[198:202, 1] = 0.25
    elif case == "double":
        frame = replace(frame, scan=np.vstack((frame.scan, frame.scan)))
    elif case == "gap":
        frame = replace(frame, scan=frame.scan[15:])
    else:
        frame = replace(frame, rgb=frame.rgb[:, :, 0])
    assert control.step(frame, 2.8) == control.command_at(2.8) == STOP
    assert snapshot(control, frame, 2.8)["packet"] == "S#"
    if case in ("box", "laser"):
        assert control.scene.obstacle == ("depth_obstacle" if case == "box" else "lidar_obstacle")
    if case in ("double", "gap", "wrong_shape"):
        assert control.decision.state == "FAULT"


def simulate(frames):
    follower = Follower(MOUNT)
    for now, frame in frames:
        cmd = follower.step(frame, now)
        assert 0 <= cmd.speed <= MAX_SPEED and abs(cmd.turn) <= MAX_TURN
        if follower.decision.state != "FOLLOW":
            assert cmd == STOP
        yield follower.decision.state, cmd.packet()


def test_sensor_record_roundtrip_and_recovery(tmp_path):
    frames = [(f.scan_at, f) for f in demo()]
    folder = tmp_path / "run"
    save(folder, MOUNT, frames)
    mount, inputs = load(folder)
    assert mount == MOUNT
    result = list(simulate(inputs))
    assert result == list(simulate(frames))
    assert result[27][1] == b"F012|+000#"
    for start in (41, 47):
        assert result[start:start + 4] == [("WAIT", b"S#")] * 4
        assert result[start + 4][0] == "FOLLOW"
    assert result[53:] == [("LOST", b"S#")] * 5
    with pytest.raises(FileExistsError):
        save(folder, MOUNT, frames)


def test_passer_blocks_both_sensors():
    result = list(simulate((frame.scan_at, frame) for frame in demo(crossing=True)))
    assert result[29][0] == "FOLLOW"
    assert all(state == "LOST" and packet == b"S#" for state, packet in result[30:])


def test_closed_loop_turns_and_stops_without_reversing():
    frames = list(course())
    result = list(simulate((f.scan_at, f) for f in frames))
    assert frames[-1].pose.yaw > 0.10
    assert frames[-1].pose.y > 0.05
    assert math.dist((frames[-1].pose.x, frames[-1].pose.y), (1.76, 0.32)) == pytest.approx(1.10, abs=0.03)
    assert result[-10:] == [("FOLLOW", b"S#")] * 10


def test_simulation_html_and_replay_are_offline(tmp_path):
    report = tmp_path / "review.html"
    main(["--crossing", "--report", str(report)])
    html = report.read_text(encoding="utf-8")
    assert "/*RUN_DATA*/" not in html
    assert '"no_continuity"' in html and '"packet":"S#"' in html
    assert "http://" not in html and "https://" not in html
    assert "fetch(" not in html and "WebSocket" not in html


def test_explicit_stop_is_latched(moving):
    controller, frame = moving
    assert controller.stop() == STOP
    assert controller.command_at(2.75) == STOP
    assert controller.step(frame, 2.80) == STOP
    assert controller.decision.reason == "operator_stop"


def test_steering_sign_turn_first_and_zero_reverse():
    assert steer((1.0, 0), Command(0.10), 0.1) == STOP
    for side in (-1, 1):
        turning = steer((1.5, side), STOP, 0.1)
        assert turning.speed == 0 and turning.turn * side > 0
        assert steer((1.5, -side), turning, 0.1) == STOP
        assert steer((1.5, side * 0.10), STOP, 0.1).speed == pytest.approx(0.025)


def test_bad_capture_returns_stop_and_nonzero_exit(tmp_path, capsys):
    folder = tmp_path / "run"
    save(folder, MOUNT, [(0, render(0, []))])
    (folder / "000001.npz").write_bytes(b"truncated")
    with pytest.raises(SystemExit) as failure:
        main(["--replay", str(folder)])
    assert failure.value.code != 0
    assert "STOP S#" in capsys.readouterr().err
