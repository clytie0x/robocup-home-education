"""Single-threaded, offline control loop. Nothing here opens or writes a serial port."""

from dataclasses import dataclass
from math import atan2, dist, isfinite, remainder, tau

from .perception import Scene, perceive
from .sensors import Frame, Mount
from .tracker import MAX_AGE, Decision, Tracker

MAX_SKEW = 0.060
MAX_SPEED = 0.12
MAX_TURN = 0.49
FOLLOW_DISTANCE = 1.10
# Conservative circle enclosing the footprint, margin, reaction travel, and braking.
# Nominal numbers from base/params.json, not verified stopping distances.
STOP_RADIUS = 0.29 + 0.10 + MAX_SPEED * (0.40 + 0.27 + MAX_AGE) + MAX_SPEED**2 / (2 * 0.10)


@dataclass(frozen=True)
class Command:
    speed: float = 0.0
    turn: float = 0.0

    def packet(self) -> bytes:
        """Preview the STM32 wire representation. Never round up or reverse."""
        if not (0 <= self.speed <= MAX_SPEED and -MAX_TURN <= self.turn <= MAX_TURN):
            return b"S#"
        v, w = int(self.speed * 100), int(abs(self.turn) * 100)
        if not v and not w:
            return b"S#"
        sign = "-" if self.turn < 0 else "+"
        return f"F{v:03}|{sign}{w:03}#".encode("ascii")


STOP = Command()


def steer(target, previous: Command, dt: float) -> Command:
    """Turn first on large errors. Stop immediately inside the desired gap."""
    if target is None or not 0 < dt < MAX_AGE:
        return STOP
    x, y = target
    if not (isfinite(x) and isfinite(y)) or x <= FOLLOW_DISTANCE:
        return STOP
    heading = atan2(y, x)
    speed = 0.0 if abs(heading) > 0.25 else min(MAX_SPEED, 0.55 * (x - FOLLOW_DISTANCE))
    turn = 0.0 if abs(heading) < 0.035 else max(-MAX_TURN, min(MAX_TURN, 1.4 * heading))
    speed = min(speed, previous.speed + 0.25 * dt)
    # Do not keep steering in the old direction when the heading changes sign.
    if turn * previous.turn < 0:
        turn = 0.0
    turn = max(-abs(previous.turn) - 0.70 * dt, min(abs(previous.turn) + 0.70 * dt, turn))
    proposal = Command(speed, turn)
    return STOP if proposal.packet() == b"S#" else proposal


class Follower:
    """One explicit selection per instance. Faults and LOST require a new instance."""

    def __init__(self, mount: Mount):
        self.mount = mount
        self.tracker = Tracker()
        self.decision = Decision("SEARCH", "start")
        self.scene: Scene | None = None
        self._command = STOP
        self._now = None
        self._times = {}
        self._pose = None
        self._captured = None

    def stop(self, reason="operator_stop"):
        self._command = STOP
        self.decision = Decision("FAULT", reason)
        return self._command

    def command_at(self, now: float) -> Command:
        """Poll on every control tick, including ticks without a new sensor frame."""
        if self.decision.state in ("FAULT", "LOST") or self._now is None:
            return STOP
        if (not isinstance(now, (int, float)) or not isfinite(now)
                or now < self._now or now >= self._captured + MAX_AGE):
            return self.stop("watchdog")
        self._now = now
        return self._command

    def _validate(self, frame, now, moving):
        if frame.estop is not False:
            raise ValueError("emergency_stop")
        if type(frame.faults) is not int or frame.faults not in (0, 4):
            raise ValueError("wheel_fault")
        # STM32 reports bit 2 before the first drive packet and after an idle stop.
        if moving and frame.faults == 4:
            raise ValueError("wheel_timeout")
        if not isfinite(now) or (self._now is not None and now < self._now):
            raise ValueError("clock_error")
        times = {"scan": frame.scan_at, "odom": frame.odom_at}
        if frame.rgb is not None:
            times["rgb"] = frame.rgb_at
        if frame.depth is not None:
            times["depth"] = frame.depth_at
        if any(not isfinite(at) or at > now or now >= at + MAX_AGE for at in times.values()):
            raise ValueError("stale_input")
        if any(at <= self._times.get(name, -float("inf")) for name, at in times.items()):
            raise ValueError("repeated_input")
        captured = min(times.values())
        if max(times.values()) - captured > MAX_SKEW:
            raise ValueError("unsynchronized")
        pose = frame.pose
        if not all(isfinite(v) for v in (pose.x, pose.y, pose.yaw)):
            raise ValueError("invalid_odometry")
        if self._pose is not None:
            dt = frame.odom_at - self._times["odom"]
            delta = dist((pose.x, pose.y), (self._pose.x, self._pose.y))
            angle = abs(remainder(pose.yaw - self._pose.yaw, tau))
            if delta > 0.04 + 2 * MAX_SPEED * dt or angle > 0.06 + 2 * MAX_TURN * dt:
                raise ValueError("odometry_jump")
        self._times.update(times)
        self._pose = pose
        return captured

    def step(self, frame: Frame, now: float) -> Command:
        previous, self._command = self._command, STOP
        self.scene = None
        if self.decision.state in ("FAULT", "LOST"):
            return STOP
        try:
            captured = self._validate(frame, now, previous != STOP)
            if self._captured is not None and now >= self._captured + MAX_AGE:
                return self.stop("watchdog")
            self.scene = perceive(frame, self.mount, STOP_RADIUS)
            self.decision = self.tracker.update(now=now, captured=captured, pose=frame.pose,
                                                people=self.scene.people, clear=self.scene.obstacle is None)
            dt = captured - self._captured if self._captured is not None else 0.0
            self._captured, self._now = captured, now
            if self.decision.state == "FOLLOW" and self.scene.obstacle is None:
                self._command = steer(self.tracker.target_at(now), previous, dt)
            return self._command
        except (ValueError, AttributeError, TypeError, OverflowError, FloatingPointError) as error:
            return self.stop(str(error) if isinstance(error, ValueError) else "invalid_input")
