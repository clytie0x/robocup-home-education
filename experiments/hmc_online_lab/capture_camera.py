"""Export diagnostic frames from the simulated bag-camera projection, without GL or a robot."""

import argparse
import json
import math
import sys
from pathlib import Path

# Import the same projection model and arm geometry as the MuJoCo simulator.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "sim"))
import numpy as np

from rl_grasp import camera, paths
from rl_grasp import constants as C


def bag_geometry(kin, forward, left):
    """The nominal paper bag as an upright geometric proxy, not a rendered mesh."""
    half = C.BAG_WIDTH / 2
    front = forward - C.BAG_DEPTH / 2

    def point(x, y, height):
        a, b = kin.from_user(x, y)
        return np.asarray((a, b, C.FLOOR_Z + height))

    rim = [point(front, left + half, C.RIM_H), point(front, left - half, C.RIM_H)]
    return {
        "centre": point(forward, left, C.RIM_H),
        "handle": point(forward, left, C.HANDLE_TOP),
        "rim_left": rim[0],
        "rim_right": rim[1],
        "width": C.BAG_WIDTH,
        "standing": True,
    }, [*rim, point(front, left - half, 0), point(front, left + half, 0)]


def bbox(points):
    """Pixel bounds of the front-face proxy only when every corner is visible."""
    if not all(p is not None for p in points):
        return None
    x, y = zip(*points)
    return [min(x), min(y), max(x), max(y)]


def frame_svg(name, size, polygon, bounds, keypoints, source):
    w, h = size
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<rect width="{w}" height="{h}" fill="#151c28"/>',
        f'<path d="M0 {h / 2}h{w} M{w / 2} 0v{h}" stroke="#738299" stroke-dasharray="3 8"/>',
        '<text x="16" y="28" fill="white" font-family="sans-serif" font-size="16">'
        f'SYNTHETIC FISHEYE PROJECTION: {name}</text>',
        '<text x="16" y="452" fill="#c3d7ef" font-family="sans-serif" font-size="14">'
        f'Simulated reading: {source}. Not a camera photo or detector result.</text>',
    ]
    if bounds:
        points = " ".join(f"{x:.2f},{y:.2f}" for x, y in polygon)
        x0, y0, x1, y1 = bounds
        lines.append(f'<polygon points="{points}" fill="#b78b5b" fill-opacity="0.5" stroke="#e9bd88" stroke-width="2"/>')
        lines.append(f'<rect x="{x0:.2f}" y="{y0:.2f}" width="{x1 - x0:.2f}" height="{y1 - y0:.2f}" '
                     'fill="none" stroke="#55e1ae" stroke-dasharray="6 4"/>')
    for label, pixel in keypoints.items():
        if pixel:
            x, y = pixel
            shift = -60 if label == "rim_right" else 7
            lines.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="3" fill="#c7f4ff"/>')
            lines.append(f'<text x="{x + shift:.2f}" y="{y - 7:.2f}" fill="#c7f4ff" '
                         f'font-family="monospace" font-size="11">{label}</text>')
    return "\n".join([*lines, "</svg>", ""])


def capture(out, seed):
    """Produce four repeatable frames and projection/reconstruction metadata."""
    kin = paths.kinematics_type()(paths.urdf_path().read_text(encoding="utf-8"))
    rng = np.random.default_rng(seed)
    nominal = camera.nominal_camera(kin)
    sampled = camera.sample_camera(kin, rng)
    cases = (
        ("nominal", nominal, 0.37, 0.00, 0.0, 0.0),
        ("calibration-jitter", sampled, 0.42, 0.12, 1.0, 0.0),
        ("forced-dropout", nominal, 0.37, 0.00, 0.0, 1.0),
        ("behind-camera", nominal, -2.0, 0.00, 0.0, 0.0),
    )
    out.mkdir(parents=True, exist_ok=True)
    report = {
        "schema_version": 1,
        "kind": "synthetic fisheye geometry, not field capture or model accuracy",
        "image_size_px": [C.IMAGE_W, C.IMAGE_H],
        "seed": seed,
        "frames": [],
    }
    for name, cam, forward, left, noise, dropout in cases:
        truth, corners = bag_geometry(kin, forward, left)
        pixels = {key: camera.project(truth[key], cam) for key in ("centre", "rim_left", "rim_right", "handle")}
        polygon = [camera.project(corner, cam) for corner in corners]
        bounds = bbox(polygon)
        reading = camera.detect(truth, cam, nominal, rng, kin, noise, dropout)
        source = reading["source"]
        error = math.hypot(reading["forward"] - forward, reading["left"] - left) if source == "camera" else None
        filename = f"{name}.svg"
        (out / filename).write_text(
            frame_svg(name, report["image_size_px"], polygon, bounds, pixels, source), encoding="utf-8"
        )
        report["frames"].append({
            "frame": filename,
            "projection": name,
            "source": source,
            "projected_front_face_bbox_xyxy_px": bounds,
            "keypoints_px": pixels,
            "camera_only_centre_error_m": error,
        })
    report_path = out / "camera-projection.json"
    report_path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return report_path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=31)
    options = parser.parse_args(argv)
    print(capture(options.out, options.seed))


if __name__ == "__main__":
    main()
