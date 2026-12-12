"""Obstacles from the depth image: base-frame points that stick up above the floor."""
import functools
import math

import numpy as np

import footprint

MIN_HEIGHT = 0.05  # m above the floor: lower than this is floor, carpet edge or noise
MAX_RANGE = 3.0  # m, depth is too noisy beyond this
CELL = 0.05  # m, one point per cell
MIN_CELL_PIXELS = 3  # drop 1-2 flying depth pixels in a cell (a 5 cm belt at 3 m is ~22 px)
MIN_VALID_SHARE = 0.05  # below this the image is blind (sunlight), not empty
NEEDS = ("camera_x", "camera_y", "camera_height", "camera_pitch_deg", "robot_height", "camera_hfov_deg")


@functools.lru_cache(maxsize=4)
def _rays(shape, hfov_deg):
    """Pinhole ray slopes (right, down) per pixel; the same every frame, so built once.

    Same convention as tools/sensor_check.pixel_rays (reimplemented: that file lives in tools/
    and pulls in camera and lidar on import).
    """
    height, width = shape
    f = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
    u, v = np.meshgrid(np.arange(width), np.arange(height))
    return (u - (width - 1) / 2) / f, (v - (height - 1) / 2) / f


@functools.lru_cache(maxsize=8)
def _ray_axes(shape, hfov_deg, pitch_deg):
    """1D pinhole vectors (right_col, ahead_row, up_row) tilted by pitch_deg; built once per config."""
    height, width = shape
    f = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
    pitch = math.radians(pitch_deg)
    cp, sp = math.cos(pitch), math.sin(pitch)
    right_col = (np.arange(width) - (width - 1) / 2) / f
    down_row = (np.arange(height) - (height - 1) / 2) / f
    return right_col, cp + down_row * sp, sp - down_row * cp


def points(depth, p, heights=False):
    """(N, 2) base-frame x, y of obstacle pixels, or None when the depth image is blind. heights: (N, 3), the
    third column each cell's highest point above the floor (m), for the memory of what leaves the view.

    depth is uint16 millimetres, 0 = no reading. None means "no depth"; an empty array
    means "looked, nothing there".
    """
    missing = [k for k in NEEDS if p.get(k) is None]
    if missing:
        raise ValueError("camera pose not measured yet: %s" % ", ".join(missing))
    points.last = {"sensor": "depth", "count": 0, "nearest": None}
    h, w = depth.shape
    # Any blind third (a window, sunlight on one side) makes the whole image "no depth":
    # half a frame blinded must not read as an empty room.
    if w < 3 or h == 0:
        if any(third.mean() < MIN_VALID_SHARE for third in np.array_split(depth > 0, 3, axis=1)):
            return None
    else:
        q, r = divmod(w, 3)
        s = 0
        for i in range(3):
            e = s + q + (i < r)
            if np.count_nonzero(depth[:, s:e]) / (h * (e - s)) < MIN_VALID_SHARE:
                return None
            s = e

    limit = math.ceil(MAX_RANGE * 1000)
    rows, cols = np.nonzero((depth > 0) & (depth < limit))  # farther pixels are dropped anyway: skip their maths
    if len(rows) == 0:
        return np.empty((0, 3)) if heights else np.empty((0, 2))
    right_col, ahead_row, up_row = _ray_axes(depth.shape, p["camera_hfov_deg"], p["camera_pitch_deg"])
    z = depth[rows, cols] / 1000.0
    # Camera tilted UP by pitch: forward = (cos, sin), down = (sin, -cos) in (x ahead, up).
    up = p["camera_height"] + z * up_row[rows]
    keep = (up > MIN_HEIGHT) & (up < p["robot_height"])
    if not keep.any():
        return np.empty((0, 3)) if heights else np.empty((0, 2))
    rows, cols, z = rows[keep], cols[keep], z[keep]
    ahead = p["camera_x"] + z * ahead_row[rows]
    left = p["camera_y"] + z * right_col[cols]  # image is mirrored: image right is the robot's left (hardware assessment 2026-11-13)

    cx = np.floor(ahead / CELL).astype(np.int64)
    cy = np.floor(left / CELL).astype(np.int64)
    cx0, cx1 = int(cx.min()), int(cx.max())
    cy0, cy1 = int(cy.min()), int(cy.max())
    span_y = cy1 - cy0 + 1
    grid_size = (cx1 - cx0 + 1) * span_y
    if grid_size <= 65536:
        keys = (cx - cx0) * span_y + (cy - cy0)
        counts = np.bincount(keys, minlength=grid_size)
        good_cells = np.flatnonzero(counts >= MIN_CELL_PIXELS)
        if len(good_cells) == 0:
            xy = np.empty((0, 2), dtype=float)
            top = np.empty(0, dtype=float)
        else:
            n = len(keys)
            first = np.empty(grid_size, dtype=np.intp)
            first[keys[::-1]] = np.arange(n - 1, -1, -1, dtype=np.intp)
            first_good = first[good_cells]
            order = np.argsort(first_good)
            good_cells = good_cells[order]
            pick = first_good[order]
            xy = np.column_stack((ahead[pick], left[pick]))
            if heights:
                top_grid = np.full(grid_size, -np.inf)
                np.maximum.at(top_grid, keys, up[keep])  # each cell's highest pixel
                top = top_grid[good_cells]
    else:
        xy_all = np.column_stack((ahead, left))
        cells = np.column_stack((cx, cy))
        _, first, inverse, counts = np.unique(cells, axis=0, return_index=True, return_inverse=True, return_counts=True)
        good = np.flatnonzero(counts >= MIN_CELL_PIXELS)
        good = good[np.argsort(first[good])]  # one point per cell, in pixel order as before
        xy = xy_all[first[good]]
        if heights:
            top = np.full(len(first), -np.inf)
            np.maximum.at(top, inverse.ravel(), up[keep])  # each cell's highest pixel
            top = top[good]

    # The arm, cable and a carried bag are rigid in the base frame. robot_height 1.05 m lets the
    # upward-tilted Xtion turn them into an obstacle a fixed ~0.26 m away (18 Nov).
    kept, keep_mask = footprint._drop_self_with_mask(xy, p, sensor="depth")
    points.last = dict(footprint.LAST.get("depth") or points.last)
    if not heights:
        return kept
    return np.column_stack([kept, top[keep_mask]]) if len(kept) else np.empty((0, 3))
