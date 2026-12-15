"""Run a repeatable sensor simulation with no hardware or robot commands."""

import argparse
from pathlib import Path
from zipfile import BadZipFile

import numpy as np

from .control import Follower
from .features import Person, observe
from .recording import load, save
from .report import snapshot, write_report
from .sensors import Mount
from .simulation import course, demo
from .tracker import Pose, Tracker


def sample(x, y=0.0, *, color=(30, 70, 210), shoes=(22, 22, 22), width=0.30):
    """An idealized aligned crop. No ground-truth identity is passed to the tracker."""
    rgb = np.empty((32, 24, 3), dtype=np.uint8)
    rgb[:24] = color
    rgb[24:] = shoes
    xy = np.empty((32, 24, 2), dtype=float)
    xy[:, :, 0] = x
    xy[:, :, 1] = np.linspace(y + width / 2, y - width / 2, 24)
    return observe((x, y), rgb, xy)


def scenario():
    for _ in range(21):
        yield "selection", [sample(1.2)]
    for i in range(1, 9):
        yield "departure", [sample(1.2 + i * 0.04)]
    for y in (-0.12, 0.0, 0.12):
        yield "crossing", [sample(1.02, y, color=(200, 40, 20)), sample(1.56 + (y + 0.12) / 3)]
    for i in range(4):
        yield "clear", [sample(1.68 + i * 0.04)]
    yield "camera gap", [Person((1.84, 0.0))]
    for i in range(4):
        yield "visible", [sample(1.88 + i * 0.04)]
    yield "lookalike", [sample(2.04), sample(2.04, 0.30)]
    yield "one remains", [sample(2.08)]


def identity_demo():
    tracker = Tracker()
    previous = None
    for tick, (event, people) in enumerate(scenario()):
        at = tick / 10
        result = tracker.update(now=at, captured=at, pose=Pose(0, 0, 0), people=people, clear=True)
        if (event, result) != previous:
            target = tracker.target_at(at)
            output = "STOP" if target is None else f"target {target[0]:.2f}, {target[1]:.2f} m"
            print(f"{at:.1f}s  {event:14} {result.state:7} {result.reason:24} {output}")
        previous = event, result


def main(argv=None):
    parser = argparse.ArgumentParser(description="Pi competition follower. Offline only, no motor output.")
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument("--identity", action="store_true", help="original crop-level tracker demo")
    choice.add_argument("--crossing", action="store_true", help="simulate full occlusion by a passer-by")
    choice.add_argument("--course", action="store_true", help="feed proposed speeds back into simulated odometry")
    choice.add_argument("--replay", type=Path, metavar="FOLDER", help="recorded run with run.json")
    parser.add_argument("--record", type=Path, metavar="NEW_FOLDER", help="save synthetic sensor inputs")
    parser.add_argument("--report", type=Path, metavar="NEW_HTML", help="save a private offline viewer")
    args = parser.parse_args(argv)
    if args.identity:
        if args.record or args.report:
            parser.error("the identity demo has no raw sensor frames")
        return identity_demo()
    if args.record and args.replay:
        parser.error("record only from the simulator")
    try:
        mount = Mount()
        source = course(mount) if args.course else demo(mount, crossing=args.crossing)
        frames = ((frame.scan_at, frame) for frame in source)
        if args.record:
            save(args.record, mount, frames)
        if args.replay or args.record:
            mount, frames = load(args.replay or args.record)
        follower = Follower(mount)
        report = []
        previous = None
        for index, (now, frame) in enumerate(frames, start=1):
            command = follower.step(frame, now)
            decision = follower.decision
            obstacle = follower.scene.obstacle if follower.scene else None
            key = (decision, obstacle, command.packet())
            if key != previous:
                print(f"{index:4}  {now:7.3f}s  {decision.state:7}  {obstacle or decision.reason:23} "
                      f"{command.packet().decode()}")
                previous = key
            if args.report:
                report.append(snapshot(follower, frame, now))
            if decision.state == "FAULT":
                break
        print(f"{index} frames, end of input: S# (simulation only)")
        if args.report:
            write_report(args.report, report, "replay" if args.replay else "synthetic")
        if follower.decision.state == "FAULT":
            raise SystemExit(1)
    except (OSError, ValueError, TypeError, KeyError, EOFError, BadZipFile) as error:
        parser.exit(1, f"STOP S# | {error}\n")


if __name__ == "__main__":
    main()
