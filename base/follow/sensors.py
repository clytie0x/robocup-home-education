"""Pure sensor adapters. Inputs are captured bytes and arrays, never device paths."""

from dataclasses import dataclass
from functools import lru_cache
from math import cos, isfinite, radians, sin, tan
import re
import struct

import numpy as np

from .tracker import Pose


@dataclass(frozen=True)
class Mount:
    """Nominal dimensions for the offline rig. Measure again before field use."""

    laser_front_deg: float = 178.7
    laser_x: float = 0.175
    camera_x: float = 0.205
    camera_y: float = 0.045
    camera_z: float = 0.07
    pitch_deg: float = 12.3
    hfov_deg: float = 58.59
    mirrored: bool = True

    def __post_init__(self):
        if (not all(isfinite(v) for v in (self.laser_front_deg, self.laser_x, self.camera_x,
                                          self.camera_y, self.camera_z, self.pitch_deg, self.hfov_deg))
                or not 0 < self.hfov_deg < 180 or abs(self.pitch_deg) >= 90 or self.camera_z <= 0
                or not isinstance(self.mirrored, bool)):
            raise ValueError("invalid_mount")


@dataclass(frozen=True)
class Frame:
    scan_at: float
    scan: np.ndarray  # raw clockwise laser degrees, distance in metres
    rgb_at: float
    rgb: np.ndarray | None  # registered uint8 RGB
    depth_at: float
    depth: np.ndarray | None  # optical depth in millimetres, uint16
    odom_at: float
    pose: Pose
    faults: int
    estop: bool


def decode_scan(data: bytes) -> np.ndarray:
    """Decode a single batch of complete LDS-03 packets. Reject corruption, even at the tail."""
    samples = []
    offset = 0
    while offset < len(data):
        if len(data) - offset < 10:
            raise ValueError("truncated_header")
        magic, kind, count, start, end, expected = struct.unpack_from("<HBBHHH", data, offset)
        offset += 10
        if magic != 0x55AA or not 1 <= count <= 40 or offset + 3 * count > len(data):
            raise ValueError("bad_packet")
        checksum = magic ^ kind ^ (count << 8) ^ start ^ end
        first, last = (start >> 1) / 64, (end >> 1) / 64
        step = (last - first) % 360 / max(1, count - 1)
        for index in range(count):
            quality, raw = struct.unpack_from("<BH", data, offset)
            offset += 3
            checksum ^= quality ^ raw
            samples.append(((first + index * step) % 360, raw / 4000))
        if expected != checksum:
            raise ValueError("bad_checksum")
    if not samples:
        raise ValueError("empty_scan")
    return np.asarray(samples)


class LaserStream:
    """Reassemble packet fragments and yield only sweeps between two angular wraps."""

    def __init__(self):
        self.buffer = bytearray()
        self.sweep = []
        self.last_angle = None
        self.started = False

    def feed(self, data: bytes) -> list[np.ndarray]:
        self.buffer.extend(data)
        completed = []
        try:
            while len(self.buffer) >= 10:
                count = self.buffer[3]
                if self.buffer[:2] != b"\xaa\x55" or not 1 <= count <= 40:
                    raise ValueError("bad_packet")
                length = 10 + count * 3
                if len(self.buffer) < length:
                    break
                samples = decode_scan(self.buffer[:length])
                del self.buffer[:length]
                for angle, distance in samples:
                    if self.last_angle is not None:
                        if not 0 < (angle - self.last_angle) % 360 <= 5.0:
                            raise ValueError("broken_sweep")
                        if angle < self.last_angle:
                            if self.started:
                                completed.append(np.asarray(self.sweep))
                            self.sweep = []
                            self.started = True
                    self.last_angle = angle
                    if self.started:
                        self.sweep.append((angle, distance))
        except ValueError:
            self.__init__()
            raise
        return completed


def scan_points(scan: np.ndarray, mount: Mount) -> np.ndarray:
    """Require a full revolution of valid returns, ordered right to left around the base."""
    if (not isinstance(scan, np.ndarray) or scan.ndim != 2 or scan.shape[1] != 2
            or scan.dtype.kind not in "fiu" or not np.isfinite(scan).all()):
        raise ValueError("invalid_scan")
    angles, ranges = scan.T
    if np.any((angles < 0) | (angles >= 360) | (ranges < 0) | (ranges > 16.384)):
        raise ValueError("invalid_range")
    steps = np.diff(angles.astype(float)) % 360
    if (steps == 0).any() or steps.sum() >= 360:
        raise ValueError("invalid_sweep")
    valid = ranges > 0
    angles = (mount.laser_front_deg - angles[valid] + 180) % 360 - 180
    order = angles.argsort()
    angles = angles[order]
    if not len(angles) or np.diff(angles, append=angles[0] + 360).max() > 5:
        raise ValueError("incomplete_scan")
    az = np.radians(angles)
    r = ranges[valid][order]
    return np.column_stack((mount.laser_x + r * np.cos(az), r * np.sin(az)))


@lru_cache(maxsize=4)
def _rays(shape, mount):
    h, w = shape
    focal = 0.5 * w / tan(radians(mount.hfov_deg) / 2)
    left = (np.arange(w, dtype=np.float32) - (w - 1) / 2) / focal
    down = (np.arange(h, dtype=np.float32)[:, None] - (h - 1) / 2) / focal
    pitch = radians(mount.pitch_deg)
    return (cos(pitch) + down * sin(pitch), left if mount.mirrored else -left,
            sin(pitch) - down * cos(pitch))


def project(depth: np.ndarray, mount: Mount) -> np.ndarray:
    """Return H x W x 3 forward, left, height in metres. NaN means unknown."""
    if depth.dtype != np.uint16 or depth.ndim != 2 or min(depth.shape) < 12:
        raise ValueError("invalid_depth")
    x, y, z = _rays(depth.shape, mount)
    d = depth.astype(np.float32) / 1000
    d[(d < 0.50) | (d > 4.50)] = np.nan
    return np.stack((mount.camera_x + d * x, mount.camera_y + d * y, mount.camera_z + d * z), axis=2)


def near_blind(depth: np.ndarray, mount: Mount) -> bool:
    """Check narrow blind patches on rays that should still see floor or free space."""
    forward, _, up = _rays(depth.shape, mount)
    # Exclude rows whose floor intersection is inside the Xtion near limit.
    rows = (forward > 0) & (mount.camera_z + up * 0.52 > 0) & (up <= 0.10)
    band = depth[rows[:, 0]]
    if len(band) < 3:
        return True
    # A foreground return closer than the reliable range is not clear air.
    if np.any((band > 0) & (band < 500)):
        return True
    valid = (band >= 500) & (band <= 4500)
    return any(tile.mean() < 0.60 for strip in np.array_split(valid, 3) for tile in np.array_split(strip, 8, axis=1))


def decode_feedback(odometry: bytes, encoders: bytes) -> tuple[Pose, int]:
    """Parse complete O# and E# replies for the STM32 format in base/firmware/protocol.h."""
    number = rb"([+-][0-9]+\.[0-9]+)"
    odom = re.fullmatch(rb"Ox:" + number + rb",y:" + number + rb",th:" + number + rb"#", odometry.strip())
    status = re.fullmatch(
        rb"Eleft:[+-]\d+,right:[+-]\d+,pwm:[+-]\d+,[+-]\d+,flags:([0-9a-fA-F]{2})#", encoders.strip())
    if not odom or not status or not all(isfinite(float(v)) for v in odom.groups()):
        raise ValueError("invalid_feedback")
    return Pose(*map(float, odom.groups())), int(status[1], 16)
