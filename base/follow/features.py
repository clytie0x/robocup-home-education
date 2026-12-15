"""Measure a segmented lower-body crop, registered to a LiDAR leg pair."""

from dataclasses import dataclass
from math import dist

import cv2
import numpy as np

Point = tuple[float, float]


@dataclass(frozen=True)
class Profile:
    # Separate the lower legs and shoes. Each row sums to one.
    colors: tuple[tuple[float, ...], tuple[float, ...]]
    widths: tuple[float, float, float]


@dataclass(frozen=True)
class Person:
    xy: Point  # LiDAR leg centre in the robot frame, metres forward and left
    profile: Profile | None = None  # Keep uncertain people visible to the tracker.
    merged: bool = False


def _histogram(pixels):
    hue, saturation, value = cv2.cvtColor(pixels[:, None, :], cv2.COLOR_RGB2HSV)[:, 0].T
    # Hue is unreliable for dark or neutral clothing. Use brightness bins there.
    hue_bin = ((hue.astype(int) + 7) % 180) // 15
    bins = np.where((saturation < 45) | (value < 40), 12 + value // 64, hue_bin)
    return tuple((np.bincount(bins, minlength=16) / len(pixels)).tolist())


def observe(lidar_xy: Point, rgb: np.ndarray, xy_m: np.ndarray) -> Person:
    """Use aligned RGB and depth projected into robot coordinates, with NaN or zero background.

    Supply an upright crop from below the knees through the shoes. The caller must
    mask other people. Report unresolved clusters as Person(xy, merged=True).
    """
    unknown = Person(lidar_xy)
    if (not isinstance(rgb, np.ndarray) or not isinstance(xy_m, np.ndarray)
            or rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8
            or xy_m.shape != (*rgb.shape[:2], 2) or xy_m.dtype.kind != "f"):
        return unknown
    h, w = rgb.shape[:2]
    if h < 12 or w < 6:
        return unknown
    mask = np.isfinite(xy_m).all(axis=2) & (xy_m[:, :, 0] > 0)
    if mask.sum() < 0.15 * h * w:
        return unknown
    points = xy_m[mask]
    centre = np.median(points, axis=0)
    if np.percentile(np.abs(points[:, 0] - centre[0]), 90) > 0.25:
        return Person(lidar_xy, merged=True)
    if dist(centre, lidar_xy) > 0.20:
        return unknown
    # Physical widths, not the pixel width that grows as a person comes closer.
    left = xy_m[:, :, 1]
    spans = np.where(mask, left, -np.inf).max(axis=1) - np.where(mask, left, np.inf).min(axis=1)
    widths = []
    for band in np.array_split(spans, 3):
        good = band[(band >= 0.05) & (band <= 0.75)]
        if len(good) < len(band) * 0.7:
            return unknown
        widths.append(float(np.median(good)))
    split = 3 * h // 4
    legs, shoes = rgb[:split][mask[:split]], rgb[split:][mask[split:]]
    if min(len(legs), len(shoes)) < 12:
        return unknown
    return Person(lidar_xy, Profile((_histogram(legs), _histogram(shoes)), tuple(widths)))
