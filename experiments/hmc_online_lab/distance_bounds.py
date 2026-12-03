"""A straight-line lower bound for the full mission at the measured speed cap."""

import json
import math

from hmc.manipulation import PICK_RANGE
from hmc.maps import MAPS
from hmc.scoresheet import CAR_RADIUS, START_RADIUS

SPEED = 0.12
TIME_LIMIT = 300


def visit_bound(initial, home, target, radius):
    return max(0.0, math.dist(initial, target) - radius) + max(
        0.0, math.dist(home, target) - radius - START_RADIUS
    )


def calculate():
    for layout, setup in sorted(MAPS.items()):
        for colour in ("blue", "red", "green"):
            world = setup(target_bag=colour, robot_speed=SPEED)
            car = visit_bound(world.robot.pos, world.start, world.car, CAR_RADIUS)
            bag = visit_bound(world.robot.pos, world.start, world.bags[colour].pos, PICK_RANGE)
            # Both visits are required; taking the larger lower bound does not double-count travel.
            metres = max(car, bag)
            yield {
                "map": layout, "bag": colour, "car_only_m": round(car, 3),
                "bag_only_m": round(bag, 3), "minimum_travel_s": round(metres / SPEED, 3),
                "impossible_at_cap": metres > SPEED * TIME_LIMIT,
                "minimum_speed_m_s_before_delays": round(metres / TIME_LIMIT, 4),
            }


if __name__ == "__main__":
    print(json.dumps(list(calculate()), indent=2))
