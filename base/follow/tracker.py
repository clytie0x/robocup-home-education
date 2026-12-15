"""One selected person per run. Every update needs a fresh, complete scene."""

from dataclasses import dataclass
from math import cos, dist, hypot, isfinite, sin

import numpy as np

from .features import Person, Point, Profile

MAX_AGE = 0.25  # seconds, oldest sensor measurement in a fused frame
MAX_HOLD = 1.0  # seconds since the last confirmed observation
CONFIRM_FRAMES = 3
MIN_SCORE = 0.80
MIN_LEAD = 0.15
CONFLICT_RADIUS = 0.65  # metres, wider than the motion gate


@dataclass(frozen=True)
class Decision:
    state: str
    reason: str


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float  # radians, counterclockwise in the local odometry frame

    def world(self, xy: Point) -> Point:
        c, s = cos(self.yaw), sin(self.yaw)
        x, y = xy
        return self.x + c * x - s * y, self.y + s * x + c * y


class Motion:
    """Constant velocity Kalman filter in odometry coordinates, shared covariance for x and y."""

    def __init__(self, point: Point, at: float):
        self.at = at
        self.measured = point
        self.mean = np.array([point, (0.0, 0.0)], dtype=float)
        self.cov = np.diag([0.04**2, 0.6**2])

    def predict(self, at):
        dt = at - self.at
        transition = np.array([[1.0, dt], [0.0, 1.0]])
        acceleration = np.array([dt**2 / 2, dt])
        cov = transition @ self.cov @ transition.T + 1.5**2 * np.outer(acceleration, acceleration)
        return transition @ self.mean, cov

    def correct(self, point, at):
        mean, cov = self.predict(at)
        gain = cov[:, 0] / (cov[0, 0] + 0.04**2)
        self.mean = mean + np.outer(gain, point - mean[0])
        self.cov = cov - np.outer(gain, cov[0])
        self.at = at
        self.measured = point


def _similarity(ref: Profile, sample: Profile) -> tuple[float, float]:
    # Histogram intersection, with separate clothing and shoe colours.
    legs, shoes = np.minimum(ref.colors, sample.colors).sum(axis=1)
    width_error = np.abs(np.subtract(ref.widths, sample.widths))
    geometry = max(0.0, 1.0 - float(width_error.mean()) / 0.20)
    return float(0.7 * legs + 0.3 * shoes), geometry


def _valid(person: Person) -> bool:
    if (not isinstance(person, Person) or not isinstance(person.merged, bool)
            or len(person.xy) != 2 or not all(isfinite(v) for v in person.xy) or person.xy[0] <= 0):
        return False
    if person.profile is None:
        return True
    colors = np.asarray(person.profile.colors)
    widths = np.asarray(person.profile.widths)
    return (colors.shape == (2, 16) and np.isfinite(colors).all() and (colors >= 0).all()
            and np.allclose(colors.sum(axis=1), 1) and widths.shape == (3,)
            and ((0.05 <= widths) & (widths <= 0.75)).all())


class Tracker:
    """Instantiate explicitly at competition start, or again after LOST to reselect."""

    def __init__(self):
        self.last_frame = None
        self.lost = False
        self.motion = None
        self.reference = None
        self.anchor = None
        self.standby_xy = None
        self.since = None
        self.started = False
        self.recovery = None
        self._last_lidar = None
        self._target = None

    def target_at(self, now: float) -> Point | None:
        """Read the latest target at control time. None always means STOP."""
        if self._target is not None and self.last_frame <= now < self.last_frame + MAX_AGE:
            return self._target
        return None

    def _stop(self, reason):
        self.recovery = None
        self.since = None
        if self.motion is None:
            return Decision("SEARCH", reason)
        self.lost = True
        return Decision("LOST", reason)

    def _hold(self, reason):
        self.recovery = []
        return Decision("WAIT", reason)

    def update(self, *, now: float, captured: float, pose: Pose, people: list[Person], clear: bool) -> Decision:
        """Consume one synchronized frame. clear is the independent path-clear signal."""
        self._target = None
        if self.lost:
            return Decision("LOST", "reselect_required")
        try:
            return self._update(now, captured, pose, people, clear)
        except (AttributeError, TypeError, ValueError, OverflowError, FloatingPointError):
            return self._stop("invalid_measurement")

    def _update(self, now, captured, pose, people, clear):
        if not (isfinite(now) and isfinite(captured) and captured <= now < captured + MAX_AGE):
            return self._stop("stale_frame")
        if self.last_frame is not None and not self.last_frame < captured < self.last_frame + MAX_AGE:
            self.last_frame = max(self.last_frame, captured)
            return self._stop("frame_gap")
        self.last_frame = captured
        if (not isinstance(pose, Pose) or not all(isfinite(v) for v in (pose.x, pose.y, pose.yaw))
                or not isinstance(people, (tuple, list)) or not all(map(_valid, people))):
            return self._stop("invalid_measurement")
        if self.motion is None:
            return self._select(captured, pose, people)

        dt = captured - self.motion.at
        if dt > MAX_HOLD:
            return self._stop("hold_timeout")
        predicted, _ = self.motion.predict(captured)
        gate = min(0.55, 0.12 + 1.5 * dt)
        matches = []
        near = []
        for person in people:
            point = pose.world(person.xy)
            error = dist(point, predicted[0])
            if person.merged and error <= CONFLICT_RADIUS:
                return self._stop("merged_cluster")
            if error > gate:
                continue
            near.append(person)
            if person.profile is None:
                continue
            appearance, geometry = _similarity(self.reference, person.profile)
            position = 1 - error / gate
            measured_velocity = np.subtract(point, self.motion.measured) / dt
            velocity_error = dist(measured_velocity, self.motion.mean[1])
            velocity = max(0.0, 1 - velocity_error / (1.6 + 0.08 / dt))
            score = 0.30 * position + 0.20 * velocity + 0.35 * appearance + 0.15 * geometry
            matches.append((score, appearance, geometry, velocity, person))

        if not near:
            return self._stop("no_continuity")
        if len(near) != len(matches) and (len(near) > 1 or _overlap(near[0], people, CONFLICT_RADIUS)):
            return self._stop("uncertain_overlap")
        matches.sort(key=lambda m: m[0], reverse=True)
        winner = matches[0][-1] if matches else near[0]
        point = pose.world(winner.xy)
        # Keep the provisional path separate from the confirmed Kalman state.
        # Check every step, even with no RGB-D or while the path is blocked.
        last, when = self._last_lidar
        if dist(point, last) > 0.08 + 1.8 * (captured - when):
            return self._stop("lidar_jump")
        self._last_lidar = point, captured
        if not matches:
            return self._hold("missing_rgbd")
        score, appearance, geometry, velocity, _ = matches[0]
        if len(matches) > 1 and score - matches[1][0] < MIN_LEAD:
            return self._stop("ambiguous_identity")
        # A lookalike can enter from just outside the motion gate. Never let it inherit the lock.
        for other in people:
            if other is winner or dist(winner.xy, other.xy) > CONFLICT_RADIUS:
                continue
            if other.profile is None or other.merged:
                return self._stop("uncertain_overlap")
            a, g = _similarity(self.reference, other.profile)
            if a >= 0.75 and g >= 0.65:
                return self._stop("lookalike")
        if appearance < 0.75 or geometry < 0.65 or velocity < 0.35 or score < MIN_SCORE:
            return self._hold("weak_match")
        if clear is not True or len(near) > 1 or _overlap(winner, people):
            return self._hold("blocked_or_crossing")
        if self.recovery is not None:
            # Two people can each resemble the reference yet differ from each other.
            for previous in self.recovery:
                a, g = _similarity(previous, winner.profile)
                if a < 0.75 or g < 0.65:
                    return self._stop("inconsistent_recovery")
            self.recovery.append(winner.profile)
            if len(self.recovery) < CONFIRM_FRAMES:
                return Decision("WAIT", "confirming")
            self.recovery = None
        self.motion.correct(point, captured)
        self.started |= dist(point, self.anchor) >= 0.10 and dist(winner.xy, self.standby_xy) >= 0.10
        if not self.started:
            return Decision("READY", "waiting_for_departure")
        self._target = tuple(winner.xy)
        return Decision("FOLLOW", "confirmed")

    def _select(self, at, pose, people):
        zone = [p for p in people if 1.0 <= p.xy[0] <= 1.5 and abs(p.xy[1]) <= 0.30]
        if len(zone) != 1:
            return self._stop("selection_zone")
        person = zone[0]
        if person.merged or person.profile is None or _overlap(person, people, CONFLICT_RADIUS):
            return self._stop("unclear_selection")
        point = pose.world(person.xy)
        if self.since is None:
            self.anchor, self.reference, self.since = point, person.profile, at
        appearance, geometry = _similarity(self.reference, person.profile)
        if dist(point, self.anchor) > 0.10 or appearance < 0.80 or geometry < 0.70:
            return self._stop("selection_changed")
        if at < self.since + 2.0:
            return Decision("SELECT", "hold_still")
        self.motion = Motion(point, at)
        self.standby_xy = tuple(person.xy)
        self._last_lidar = point, at
        return Decision("READY", "locked")


def _overlap(target, people, radius=0.45):
    x, y = target.xy
    for other in people:
        if other is target:
            continue
        ox, oy = other.xy
        # Also catch a nearer person on the same camera ray, outside the motion gate.
        if dist(other.xy, target.xy) <= radius or (ox < x and abs(ox * y - oy * x) < 0.25 * hypot(x, y)):
            return True
    return False
