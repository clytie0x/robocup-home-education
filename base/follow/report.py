"""Write a self-contained, read-only viewer. No device or network connections."""

import base64
import json
from pathlib import Path

import cv2
import numpy as np

from .control import Follower, STOP_RADIUS
from .sensors import Frame, scan_points


def _jpeg(bgr):
    if bgr is None:
        return None
    ok, data = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not ok:
        raise ValueError("encode_failed")
    return base64.b64encode(data).decode("ascii")


def snapshot(follower: Follower, frame: Frame, now: float):
    scene = follower.scene
    valid = follower.decision.state != "FAULT"
    rgb = frame.rgb if (valid and isinstance(frame.rgb, np.ndarray) and frame.rgb.ndim == 3
                        and frame.rgb.shape[2] == 3 and frame.rgb.size and frame.rgb.dtype == np.uint8) else None
    depth = None
    if (valid and isinstance(frame.depth, np.ndarray) and frame.depth.ndim == 2
            and frame.depth.size and frame.depth.dtype == np.uint16):
        level = np.clip(255 - frame.depth.astype(float) / 16, 0, 255).astype(np.uint8)
        depth = cv2.applyColorMap(level, cv2.COLORMAP_VIRIDIS)
        depth[frame.depth == 0] = 0
    command = follower.command_at(now)
    points = scene.scan if scene else (scan_points(frame.scan, follower.mount) if valid else None)
    return dict(time=now, state=follower.decision.state, reason=follower.decision.reason,
                obstacle=scene.obstacle if scene else None, packet=command.packet().decode(),
                v=round(command.speed, 3), w=round(command.turn, 3), radius=STOP_RADIUS,
                target=follower.tracker.target_at(now) if follower.decision.state == "FOLLOW" else None,
                points=points.round(3).tolist() if points is not None else [],
                people=[[*p.xy, p.profile is not None] for p in scene.people] if scene else [],
                rgb=_jpeg(rgb[:, :, ::-1] if rgb is not None else None), depth=_jpeg(depth))


def write_report(path: Path, frames, source: str):
    # Escape closing tags even in error messages from malformed recordings.
    payload = json.dumps({"frames": frames, "source": source}, separators=(",", ":"), allow_nan=False)
    template = Path(__file__).with_name("viewer.html").read_text(encoding="utf-8")
    with path.open("x", encoding="utf-8") as output:
        output.write(template.replace("/*RUN_DATA*/", payload.replace("<", "\\u003c")))
