"""Extract all plausible lower bodies and retain uncertain neighbours."""

from dataclasses import dataclass
from math import dist

import numpy as np

from .features import Person, Point, observe
from .sensors import Frame, Mount, near_blind, project, scan_points


@dataclass(frozen=True)
class Scene:
    scan: np.ndarray
    people: tuple[Person, ...]
    obstacle: str | None


def leg_pairs(points: np.ndarray) -> list[Person]:
    """Group consecutive returns and pair only mutually unique neighbours."""
    gaps = np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > 0.085)
    legs: list[Point] = []
    people = []
    for group in np.split(points, gaps + 1):
        width = dist(group[0], group[-1])
        if len(group) < 2 or not 0.055 <= width <= 0.48:
            continue
        x, y = group.mean(axis=0)
        if 0.30 <= x <= 4 and abs(y) <= 2.5:
            centre = (float(x), float(y))
            if width > 0.20:
                # A broad return can hide two legs. It must never disappear from the scene.
                people.append(Person(centre, merged=True))
            else:
                legs.append(centre)
    neighbours = [[] for _ in legs]
    for i, a in enumerate(legs):
        for j in range(i):
            b = legs[j]
            if abs(a[0] - b[0]) <= 0.22 and 0.12 <= dist(a, b) <= 0.46:
                neighbours[i].append(j)
                neighbours[j].append(i)
    for i, links in enumerate(neighbours):
        if not links:
            people.append(Person(legs[i], merged=True))
        elif len(links) != 1 or len(neighbours[links[0]]) != 1:
            people.append(Person(legs[i], merged=True))
        elif i < links[0]:
            a, b = legs[i], legs[links[0]]
            centre = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            people.append(Person(centre))
    return people


def _profiles(candidates, rgb, xyz):
    x, y, z = xyz.transpose(2, 0, 1)
    body = (z >= 0.025) & (z <= 0.52)
    # Give each pixel to at most one person. Any overlap invalidates both crops.
    owner = np.full(x.shape, -1, dtype=np.int32)
    ambiguous = set()
    for index, person in enumerate(candidates):
        px, py = person.xy
        mask = body & (np.abs(x - px) <= 0.18) & (np.abs(y - py) <= 0.31)
        overlap = mask & (owner >= 0)
        if overlap.any():
            ambiguous.add(index)
            ambiguous.update(np.unique(owner[overlap]))
        owner[mask] = index
    for index, person in enumerate(candidates):
        if person.merged or index in ambiguous:
            yield Person(person.xy, merged=True)
            continue
        rows, cols = np.nonzero(owner == index)
        if len(rows) < 32:
            yield person
            continue
        top, bottom = rows.min(), rows.max() + 1
        start, end = cols.min(), cols.max() + 1
        if top == 0 or bottom == x.shape[0] or start == 0 or end == x.shape[1]:
            yield person
            continue
        region = np.s_[top:bottom, start:end]
        mask = owner[region] == index
        crop = xyz[region].copy()
        crop[~mask] = np.nan
        if np.nanmin(crop[:, :, 2]) > 0.12 or np.nanmax(crop[:, :, 2]) < 0.40:
            yield person
            continue
        yield observe(person.xy, rgb[region], crop[:, :, :2])


def perceive(frame: Frame, mount: Mount, stop_radius: float) -> Scene:
    points = scan_points(frame.scan, mount)
    candidates = leg_pairs(points)
    blocked = np.any(np.hypot(points[:, 0], points[:, 1]) <= stop_radius)
    reason = "lidar_obstacle" if blocked else None
    if frame.depth is None or frame.rgb is None:
        return Scene(points, tuple(candidates), reason or "camera_missing")
    if frame.rgb.dtype != np.uint8 or frame.rgb.shape != (*frame.depth.shape, 3):
        raise ValueError("unaligned_rgb")
    xyz = project(frame.depth, mount)
    x, y, z = xyz.transpose(2, 0, 1)
    if near_blind(frame.depth, mount) or any(part.mean() < 0.10 for part in np.array_split(np.isfinite(x), 3, axis=1)):
        return Scene(points, tuple(candidates), reason or "depth_blind")
    elevated = (z >= 0.05) & (z <= 1.05)
    # The Xtion's near limit plus its forward offset exceeds the laser stop radius.
    # Look farther ahead for low obstacles before they enter the camera's blind spot.
    corridor = (x <= 0.90) & (np.abs(y) <= 0.39)
    if np.any(elevated & (corridor | (x * x + y * y <= stop_radius**2))):
        reason = reason or "depth_obstacle"
    return Scene(points, tuple(_profiles(candidates, frame.rgb, xyz)), reason)
