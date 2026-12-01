"""Run the locked speed study using the ladder's final-rung simulator."""
import argparse
import csv
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from hmc import hri, run
from hmc.flow import HmcFlow
from hmc.ladder import STEPS
from hmc.maps import MAPS
from hmc.task import LINE_UP_FOR, State, Task
from hmc.world import PERSON_RADIUS, ROBOT_RADIUS, TIME_LIMIT, body_clearance, distance

SPEED = 0.12
BAGS = ("red", "blue", "green")
POLICIES = ("current", "skip-queue", "budget-queue")


class SimulatedExecutive(Task):
    """Connect HmcFlow to the simulator's follow, bag and return handlers."""

    policy = "current"

    def __init__(self, world, speech):
        super().__init__(world, speech)
        self.flow = HmcFlow()
        self.command_trace = []
        self.finding = False
        self.returning = False
        self.pick = False
        self._queue_decided = False
        self._next_status = 0.0
        self._received(self.flow.start(0.0, report={"link": True}, top_speed=world.robot.max_speed))

    def _received(self, outputs):
        commands = [data["action"] for kind, data in outputs if kind == "cmd"]
        self.command_trace.extend(commands)
        if "find_bag" in commands:
            self.finding = True
        if "go_back" in commands:
            self.returning = True
        if "pick_bag" in commands:
            self.pick = True
        return commands

    def _heard(self, line):
        return self._received(self.flow.on_heard(line, self.world.time))

    def _event(self, event):
        return self._received(self.flow.on_event(event, self.world.time))

    def _announce_ready(self, dt):
        if "follow_me" in self._heard("follow me"):
            super()._announce_ready(dt)

    def _follow(self, dt):
        super()._follow(dt)
        if self.state is State.FOLLOW and self.follower.operator_now is not None:
            if self.flow.state in ("ENROLLING", "LOST_SEARCH"):
                self._event("locked")

    def _go(self, next_state):
        now = self.world.time
        if next_state is State.PERCEIVE_BAG:
            if self.flow.state == "ENROLLING":
                self._event("locked")
            self._heard("this is the car")
            self._heard("yes")
            self._heard("take the bag")
            if not self.finding or self.flow.state != "POINTING":
                return
        elif next_state is State.SEARCH:
            self._event("lost_person")
        elif next_state is State.PICK:
            if self.flow.state == "POINTING":
                x, y = self.body.pos
                bx, by = self.bag_tracker.last()
                c, s = math.cos(self.body.heading), math.sin(self.body.heading)
                forward = c * (bx - x) + s * (by - y)
                left = c * (by - y) - s * (bx - x)
                self._event(f"bag_reached|OK|{forward},{left}")
            if not self.pick or self.flow.state != "PICKING":
                return
        elif self.state is State.PICK and next_state is State.RETURN:
            self._event("grab_success")
            if not self.returning:
                return
        elif self.state is State.PICK and next_state is State.GO_TO_BAG:
            self.pick = False
            self._event("grab_failed|PICK_MISSED|")
        elif next_state is State.DONE:
            if "drop_bag" in self._event("at_start"):
                self._event("drop_done")
        super()._go(next_state)

    def _return(self, dt):
        if not self._queue_decided:
            self._queue_decided = True
            points = [self.body.pos, *self.follower.route.back()]
            travel = sum(distance(a, b) for a, b in zip(points, points[1:]))
            late = TIME_LIMIT - self.world.time < travel / SPEED + LINE_UP_FOR
            if self.policy == "skip-queue" or (self.policy == "budget-queue" and late):
                self.queue.done = True
                self.lined_up = True
        super()._return(dt)

    def step(self, dt):
        now = self.world.time
        if now >= self._next_status and self.state is not State.ANNOUNCE_READY:
            self._next_status = now + 0.5
            x, y = self.body.pos
            self._received(self.flow.on_event({"name": "pose", "x": x, "y": y, "heading": self.body.heading}, now))
            self._received(self.flow.on_tick(now))
        super().step(dt)


class ContactCounter:
    def __init__(self):
        self.episodes = 0
        self.touching = False

    def __call__(self, world, _task):
        robot = world.robot
        clearances = [o.shape.clearance for o in world.obstacles]
        people = [*world.people, *world.bystanders, world.operator]
        clearances.extend(lambda p, q=person.pos: distance(p, q) - PERSON_RADIUS for person in people)
        overlap = any(fn(robot.pos) < ROBOT_RADIUS and body_clearance(robot, fn) < 0.0 for fn in clearances)
        self.episodes += overlap and not self.touching
        self.touching = overlap


def simulate(job, policy, ideal=False):
    map_name, bag, seed = job
    options = {} if ideal else dict(STEPS["5 +odometry, scan match"])
    record = ContactCounter()
    SimulatedExecutive.policy = policy
    previous = run.Task
    run.Task = SimulatedExecutive
    try:
        result = run.run_scenario(
            map_name=map_name, target_bag=bag, seed=seed, base="real",
            robot_speed=1.0 if ideal else SPEED, on_step=record, **options,
        )
    finally:
        run.Task = previous
    record(result.world, result.task)
    task = result.task
    return {
        "map": map_name, "bag": bag, "seed": seed, "policy": policy,
        "score": result.sheet.total(), "timeout": int(task.state is State.TIMEOUT),
        "contacts": record.episodes, "sim_state": task.state.value, "executive_state": task.flow.state,
        "outcome": task.flow.outcome or "", "time_s": round(result.world.time, 3),
        "return_reached": int(task._queue_decided),
        **{f"row_{key}": value for key, value in result.sheet.counts.items()},
    }, task.command_trace


def run_cell(args):
    job, policies = args
    baseline, _ = simulate(job, "current")
    return [baseline] + [
        simulate(job, policy)[0] if baseline["return_reached"] else dict(baseline, policy=policy)
        for policy in policies if policy != "current"
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("dev", "test"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--winner", choices=POLICIES, default="current")
    parser.add_argument("--workers", type=int, default=12)
    args = parser.parse_args()
    first = 0 if args.phase == "dev" else 20
    policies = POLICIES if args.phase == "dev" else ("current", args.winner)
    jobs = [((name, bag, seed), policies) for name in MAPS for bag in BAGS for seed in range(first, first + 20)]
    rows = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for n, batch in enumerate(pool.map(run_cell, jobs), 1):
            rows.extend(batch)
            if n % 18 == 0:
                print(f"{args.phase}: {n}/{len(jobs)} cells", flush=True)
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with args.output.open("x", newline="", encoding="utf-8") as out:
        writer = csv.DictWriter(out, fields, restval=0)
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
