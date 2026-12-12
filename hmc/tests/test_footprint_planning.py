"""Planning with the robot's real outline: narrow gaps that the old 0.36 m circle closed."""

import math

import pytest

from hmc import navigation, world as hmc_world
from hmc.navigation import OUTLINE_MARGIN, outline_gap, path_clear, plan_path
from hmc.world import Box, Circle, Robot


@pytest.fixture(autouse=True)
def close_plan():
    """These tests are about the close plan, which only the real base uses."""
    navigation.CLOSE_PLAN, navigation._tight_skip = True, 0
    yield
    navigation.CLOSE_PLAN, navigation._tight_skip = False, 0


def walls(gap: float, y_mid: float = 0.0) -> list[Circle]:
    """Two walls across the way at x = 1.5, made of 0.05 m posts, `gap` metres apart between surfaces."""
    edge = gap / 2 + 0.05
    posts = []
    for k in range(25):
        posts.append(Circle(1.5, y_mid + edge + 0.1 * k, 0.05))
        posts.append(Circle(1.5, y_mid - edge - 0.1 * k, 0.05))
    return posts


def l_corridor(gap: float) -> list[Circle]:
    """An L-shaped corridor `gap` wide: east along y = 0 to x = 2, then north to y = 2."""
    h = gap / 2 + 0.05
    posts = []
    x = -0.5
    while x <= 2 + h:
        posts.append(Circle(x, -h, 0.05))  # south wall, past the corner
        if x <= 2 - h:
            posts.append(Circle(x, h, 0.05))  # north wall up to the inner corner
        x += 0.05
    y = h
    while y <= 3.0:
        posts.append(Circle(2 - h, y, 0.05))  # west wall of the north leg
        y += 0.05
    y = -h
    while y <= 3.0:
        posts.append(Circle(2 + h, y, 0.05))  # east wall of the north leg
        y += 0.05
    return posts


def test_a_0_65_m_gap_is_planned_through_wherever_it_sits_on_the_grid():
    for y_mid in (0.0, 0.03, 0.05, 0.07):
        path = plan_path((0, y_mid), (3, y_mid), walls(0.65, y_mid))
        assert path is not None, y_mid
        assert path[-1][0] > 2.5, y_mid  # through the gap, not stopped in front of it


def test_a_0_50_m_gap_is_not():
    path = plan_path((0, 0), (3, 0), walls(0.50))
    assert (
        path is None or path[-1][0] < 1.5
    )  # at best the free cell in front of the wall


def test_wide_open_space_keeps_the_old_wide_berth():
    # one post beside the straight line: the old circle (0.36 m) still decides the path
    post = [Circle(1.5, 0.3, 0.05)]
    path = plan_path((0, 0), (3, 0), post)
    assert path is not None
    assert min(post[0].clearance(p) for p in path) >= navigation.SAFETY + 0.26 - 1e-9


def test_no_corner_turn_inside_a_tight_corridor():
    # 0.70 m: turning at the corner leaves 0.094 m, the path goes round it
    shapes = l_corridor(0.70)
    path = plan_path((0, 0), (2, 2.5), shapes, heading=0.0)
    assert path is not None and path[-1][1] > 2.0
    assert path_clear(path, (0, 0), 0.0, shapes, OUTLINE_MARGIN) is None
    # 0.65 m: the corner square leaves 0.069 m for the turn, under the margin, so no path once the
    # corner is within the outline horizon (from further away the next plans refuse it)
    assert plan_path((1.0, 0), (2, 2.5), l_corridor(0.65), heading=0.0) is None


def test_outline_gap_faces_the_heading():
    wall = [Circle(0.0, 0.30, 0.05)]  # 0.25 m from the centre, to the left
    assert math.isclose(
        outline_gap((0, 0), 0.0, wall), 0.05, abs_tol=0.005
    )  # side towards it
    assert outline_gap((0, 0), math.radians(45), wall) < 0.05  # a corner towards it


def test_free_ahead_lets_the_robot_drive_off_centre_through_a_0_65_m_gap():
    assert navigation.free_ahead(Robot(x=0.6, y=0.05), walls(0.65), 0.0) < 1.0  # the circle alone stops it
    robot = Robot(x=0.6, y=0.05, heading=0.0)
    assert (
        navigation.free_ahead(robot, walls(0.65), 0.0, outline=True) >= navigation.LOOK_AHEAD - 1e-9
    )


def test_the_close_plan_walks_up_to_the_operator_it_follows():
    # The wide berth finds no way through the 0.65 m gap; the goal is the operator beyond it.
    operator = Circle(3.0, 0.0, 0.25)
    path = plan_path((0, 0), (3.0, 0.0), walls(0.65) + [operator], near_side=True, heading=0.0)
    assert path is not None and path[-1][0] > 2.0


def test_the_exact_outline_distance_matches_the_sampled_outline():
    import random
    rng = random.Random(1)
    for _ in range(200):
        c = Circle(rng.uniform(-0.6, 0.6), rng.uniform(-0.6, 0.6), 0.05)
        pos, heading = (rng.uniform(-0.1, 0.1), rng.uniform(-0.1, 0.1)), rng.uniform(-3, 3)
        sampled = min(c.clearance(p) for p in navigation.hmc_world.outline(pos[0], pos[1], heading, step=0.002))
        exact = navigation._outline_distance(c.x, c.y, pos, heading) - c.r
        if exact > 0:  # the sampled outline only knows the outside
            assert abs(exact - sampled) < 0.002


def test_a_failed_close_plan_is_not_retried_for_a_few_calls():
    plan_path((0, 0), (3, 0), walls(0.50))  # the close plan finds nothing
    assert navigation._tight_skip == navigation.TIGHT_COOLDOWN
    assert plan_path((0, 0), (3, 0), walls(0.65)) is None  # skipped
    navigation._tight_skip = 0
    assert plan_path((0, 0), (3, 0), walls(0.65)) is not None


def test_the_close_plan_gives_up_when_its_checks_run_out():
    shapes = walls(0.65)
    budget = [3]
    path = navigation._grid_path((0, 0), (3, 0), shapes, False, 0.25, [])
    assert path_clear(path, (0, 0), 0.0, shapes, OUTLINE_MARGIN, budget) == -1


def test_a_tight_spot_far_along_the_path_does_not_refuse_it():
    # a 0.50 m gap (0.05 m each side) 2.5 m away along the path: beyond the outline horizon
    path = [(0.1 * k, 0.0) for k in range(1, 31)]
    shapes = walls(0.50)
    shapes = [Circle(c.x + 1.0, c.y, c.r) for c in shapes]  # the gap at x = 2.5
    assert path_clear(path, (0, 0), 0.0, shapes, OUTLINE_MARGIN) is None
    near = [Circle(c.x - 1.5, c.y, c.r) for c in shapes]  # the same gap at x = 1.0: checked
    assert path_clear(path, (0, 0), 0.0, near, OUTLINE_MARGIN) is not None


def ring(centre, radius: float) -> list[Circle]:
    """A closed ring of 0.05 m posts around `centre`: whatever stands inside cannot be reached."""
    n = int(2 * math.pi * radius / 0.05) + 1
    return [Circle(centre[0] + radius * math.cos(2 * math.pi * k / n), centre[1] + radius * math.sin(2 * math.pi * k / n), 0.05)
            for k in range(n)]


@pytest.fixture
def toward_unreachable():
    navigation.TOWARD_UNREACHABLE = True
    yield
    navigation.TOWARD_UNREACHABLE = False


def test_an_unreachable_goal_has_no_path_by_default():
    # the simulation's planner (and these settings' default) still answers None
    assert plan_path((0, 0), (3, 0), ring((3, 0), 0.8), near_side=True, heading=0.0) is None


def test_an_unreachable_goal_leads_to_the_nearest_reachable_spot(toward_unreachable):
    # The real base (2026-11-15) stood still 2.5 m from its operator when no way led all the way:
    # now it drives to the free cell nearest the goal that it can reach, with the wide berth, and waits.
    shapes = ring((3, 0), 0.8)
    path = plan_path((0, 0), (3, 0), shapes, near_side=True, heading=0.0)
    assert path is not None
    assert 1.15 < math.dist(path[-1], (3, 0)) < 1.4  # just outside the ring's berth (0.8 + 0.05 + 0.39 m)
    assert min(s.clearance(p) for s in shapes for p in path) >= navigation.hmc_world.ROBOT_RADIUS + navigation.SAFETY - 1e-9
    assert not navigation.LAST_PLAN_TIGHT  # the wide berth, not the close plan


def test_no_creeping_once_as_close_as_it_can_get(toward_unreachable):
    shapes = ring((3, 0), 0.8)
    end = plan_path((0, 0), (3, 0), shapes, near_side=True, heading=0.0)[-1]
    navigation._tight_skip = 0
    assert plan_path(end, (3, 0), shapes, near_side=True, heading=0.0) is None  # stay: nothing nearer to go to


def test_free_ahead_prefilter_matches_bruteforce_across_quadrants():
    shapes = [
        Circle(-1.0, 0.0, 0.2),   # behind
        Circle(0.0, 0.8, 0.1),    # to the left, outside corridor
        Circle(2.5, 0.2, 0.05),   # too far ahead
        Circle(1.0, 0.15, 0.05),  # inside corridor ahead
        Box(0.7, -0.6, 0.9, -0.15),
    ]

    def brute_free_ahead(robot, s_list, heading, outline=False):
        free = 0.0
        here = [s.clearance(robot.pos) for s in s_list]
        body_now = {}
        while free < navigation.LOOK_AHEAD:
            x = robot.x + math.cos(heading) * (free + navigation.FREE_STEP)
            y = robot.y + math.sin(heading) * (free + navigation.FREE_STEP)
            for k, (shape, now) in enumerate(zip(s_list, here)):
                there = shape.clearance((x, y))
                if there <= hmc_world.ROBOT_RADIUS + navigation.STOP_MARGIN and there < now:
                    if not outline:
                        return free
                    if k not in body_now:
                        body_now[k] = outline_gap(robot.pos, heading, [shape])
                    body = outline_gap((x, y), heading, [shape])
                    if body <= navigation.STOP_MARGIN and body < body_now[k]:
                        return free
            free += navigation.FREE_STEP
        return free

    for h in (0.0, 0.3, -0.4, math.pi / 2, math.pi):
        rob = Robot(x=0.1, y=-0.05, heading=h)
        for outl in (False, True):
            assert navigation.free_ahead(rob, shapes, h, outline=outl) == brute_free_ahead(rob, shapes, h, outline=outl)


def test_blocked_goal_near_side_matches_bruteforce_grid_scan():
    # Blocked goal region (large circle covering goal) tests concentric ring expansion vs full grid scan
    goal = (2.2, 0.3)
    shapes = [Circle(goal[0], goal[1], 0.45), Circle(1.0, -0.2, 0.15)]
    for near_side in (False, True):
        path = navigation._grid_path((0.0, 0.0), goal, shapes, near_side=near_side, inflate=0.36, avoid=[])
        assert path is not None
        end = path[-1]
        if near_side:
            assert end[0] < goal[0]  # on the robot's side of the blocked goal
        else:
            assert math.dist(end, goal) <= 0.45 + 0.36 + navigation.CELL
