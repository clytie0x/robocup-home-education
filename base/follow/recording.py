"""One NPZ per control frame. Keep measurement times and replay time distinct."""

from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from .sensors import Frame, Mount
from .tracker import Pose


def save(folder: Path, mount: Mount, frames):
    """Persist a finite run to a new directory. Arrays can vary in size across frames."""
    folder.mkdir(mode=0o700)
    count = 0
    for count, (now, frame) in enumerate(frames, start=1):
        arrays = {"scan": frame.scan}
        if frame.rgb is not None:
            arrays["rgb"] = frame.rgb
        if frame.depth is not None:
            arrays["depth"] = frame.depth
        if any(a.dtype.hasobject for a in arrays.values()):
            raise ValueError("object_arrays_not_allowed")
        np.savez_compressed(folder / f"{count:06}.npz", **arrays,
                            times=[now, frame.scan_at, frame.rgb_at, frame.depth_at, frame.odom_at],
                            pose=[frame.pose.x, frame.pose.y, frame.pose.yaw],
                            faults=frame.faults, estop=frame.estop)
    if count == 0:
        raise ValueError("empty_recording")
    # A half-written run has no manifest and cannot be mistaken for a completed one.
    manifest = {"format": 1, "frames": count, "mount": asdict(mount)}
    (folder / "run.json").write_text(json.dumps(manifest, indent=2, allow_nan=False), encoding="utf-8")


def load(folder: Path):
    manifest = json.loads((folder / "run.json").read_text(encoding="utf-8"))
    count = manifest["frames"]
    if manifest["format"] != 1 or type(count) is not int or count < 1:
        raise ValueError("invalid_recording")
    mount = Mount(**manifest["mount"])

    def read():
        for i in range(1, count + 1):
            with np.load(folder / f"{i:06}.npz", allow_pickle=False) as data:
                now, scan_at, rgb_at, depth_at, odom_at = data["times"].tolist()
                frame = Frame(scan_at, data["scan"], rgb_at, data.get("rgb"), depth_at, data.get("depth"),
                              odom_at, Pose(*data["pose"].tolist()), data["faults"].item(), data["estop"].item())
            yield now, frame

    return mount, read()
