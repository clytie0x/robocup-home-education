"""Render scans and registered RGB-D frames without passing identities to the follower."""

from dataclasses import dataclass
from math import cos, radians, sin, tan

import numpy as np

from .control import Command, Follower, STOP
from .sensors import Frame, Mount
from .tracker import Pose


@dataclass(frozen=True)
class Walker:
    x: float
    y: float = 0.0
    pants: tuple[int, int, int] = (28, 75, 205)
    shoes: tuple[int, int, int] = (25, 25, 25)


def render(at, walkers, *, mount=Mount(), pose=Pose(0, 0, 0), obstacle=False):
    """Synthetic flat-front shins, a floor, distant walls and an optional low box."""
    h, w = 120, 160
    pitch = radians(mount.pitch_deg)
    f = w / (2 * tan(radians(mount.hfov_deg) / 2))
    u = (np.arange(w) - (w - 1) / 2) / f * (1 if mount.mirrored else -1)
    v = ((h - 1) / 2 - np.arange(h)[:, None]) / f
    forward, up = cos(pitch) - v * sin(pitch), sin(pitch) + v * cos(pitch)
    depth = np.full((h, w), 3.5)
    np.minimum(depth, -mount.camera_z / np.minimum(-1e-6, up), out=depth)
    rgb = np.full((h, w, 3), 170, dtype=np.uint8)
    angles = np.arange(0, 360, 0.9)
    bearings = np.radians(mount.laser_front_deg - angles)
    ranges = np.full_like(angles, 5.0)

    def paint(x, y, half_width, height, color, shoes):
        distance = (x - mount.camera_x) / forward
        z = mount.camera_z + distance * up
        mask = (np.abs(mount.camera_y + distance * u - y) < half_width)
        mask &= (z > 0) & (z < height) & (distance > 0) & (distance < depth)
        np.copyto(depth, distance, where=mask)
        rgb[mask] = color
        rgb[mask & (z < 0.15)] = shoes
        if height > 0.22:
            travel = (x - mount.laser_x) / np.maximum(np.cos(bearings), 1e-8)
            hits = (np.abs(travel * np.sin(bearings) - y) <= half_width) & (travel > 0)
            np.minimum(ranges, travel, out=ranges, where=hits)

    for person in walkers:
        for side in (-1, 1):
            paint(person.x, person.y + side * 0.12, 0.06, 0.85, person.pants, person.shoes)
    if obstacle:
        paint(0.82, 0, 0.13, 0.13, (250, 150, 20), (250, 150, 20))
    return Frame(at, np.column_stack((angles, ranges)), at, rgb, at, np.rint(depth * 1000).astype(np.uint16),
                 at, pose, 0, False)


def demo(mount=Mount(), *, crossing=False):
    """One continuous run at 10 Hz. No command is applied to the physical robot."""
    for i in range(58):
        at = i / 10
        x = 1.2 + max(0, i - 20) * 0.035
        people = [Walker(x)]
        if crossing and 30 <= i <= 32:
            people.append(Walker(0.94, 0.12 * (i - 31), (205, 60, 35)))
        if not crossing and i >= 53:
            people.append(Walker(x, 0.58))
        frame = render(at, people, mount=mount, obstacle=41 <= i <= 42)
        if 47 <= i <= 48:
            frame.depth.fill(0)
        yield frame


def advance(pose: Pose, command: Command, seconds: float) -> Pose:
    """Integrate the quantized forward and turn rates on a level floor without slip."""
    packet = command.packet()
    if packet == b"S#":
        return pose
    speed, turn = int(packet[1:4]) / 100, int(packet[5:9]) / 100
    yaw = pose.yaw + turn * seconds
    if turn == 0:
        return Pose(pose.x + speed * seconds * cos(yaw), pose.y + speed * seconds * sin(yaw), yaw)
    radius = speed / turn
    return Pose(pose.x + radius * (sin(yaw) - sin(pose.yaw)),
                pose.y + radius * (cos(pose.yaw) - cos(yaw)), yaw)


def course(mount=Mount()):
    """Closed loop. The person moves diagonally, then waits for the base to catch up."""
    controller = Follower(mount)
    pose = Pose(0, 0, 0)
    command = STOP
    for i in range(161):
        pose = advance(pose, command, 0.1)
        fraction = min(1, max(0, (i - 20) / 35))
        dx, dy = 1.20 + 0.56 * fraction - pose.x, 0.32 * fraction - pose.y
        c, s = cos(pose.yaw), sin(pose.yaw)
        frame = render(i / 10, [Walker(c * dx + s * dy, c * dy - s * dx)], pose=pose, mount=mount)
        command = controller.step(frame, frame.scan_at)
        yield frame
