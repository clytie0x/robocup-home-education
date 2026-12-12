"""Moving the robot: follow a person, or go to a point, without touching obstacles.

The robot has no map. Every plan is made only from the shapes that perception sees now.
We lay a grid over the area around the robot and the goal, mark the cells that are too
close to a shape, and search for the shortest free path with A*.
"""

import functools
import heapq
import math

from hmc import world as hmc_world
from hmc.world import Circle, Point, Robot, Shape, distance, wrap_angle

FOLLOW_DISTANCE = 1.5  # metres to keep behind the operator
GOAL_TOLERANCE = 0.5  # metres, "close enough" for go_to

CELL = 0.1  # metres, size of one grid cell
# Extra room, because the robot cuts corners between cells. Small enough that the robot
# still fits through a 0.915 m door, the width the rulebook recommends.
SAFETY = 0.1
# A cell is blocked when a shape is closer than this. This is the simulation's value:
# the code reads hmc_world.ROBOT_RADIUS when it runs, so the robot can set its own.
INFLATE = hmc_world.ROBOT_RADIUS + SAFETY
MARGIN = 3.0  # metres of grid around the robot and the goal
REPLAN_EVERY = 0.5  # seconds
# Plan again as soon as the number of shapes changes. On the robot its noisy LiDAR changes it
# nearly every cycle, so it planned every 0.1 s at 0.12 s a plan on the Pi and ran out of time;
# there it waits for REPLAN_EVERY (must_stop and free_ahead still check every cycle).
REPLAN_ON_NEW_SHAPES = True
REPLAN_IF_GOAL_MOVED = 0.3  # metres
WAYPOINT_REACHED = 0.15  # metres
# We aim at a waypoint up to this far ahead. The base cannot change its turn rate at
# once, so aiming at the next cell, just in front of it, would make it wobble.
AIM_AHEAD = 0.4  # metres
STOP_MARGIN = SAFETY / 2  # metres left after a full stop: room for moving people and noisy shapes, with slack to drive along the planner's safety zone
LOOK_AHEAD = 1.5  # metres; more than the 1.0 m the robot needs to stop from 1 m/s
# Step of the look ahead. A full cell (0.1 m) could report up to 0.1 m more room than
# there is, and with noise the robot then braked into a person standing in a crowd.
FREE_STEP = 0.02  # metres
# The shortest range at which the robot is sure to see any obstacle: the hard-to-see
# object of the rulebook, seen only up close (sensors.py, task spec).
SURE_SEEN = 1.5  # metres
SWEEP_STEP = math.radians(15)  # headings checked between where we face and where we turn to
# When no path keeps that wide berth, the planner tries again closer, the way the real robot
# fits its 0.40 m square through a 0.65 m gap: the grid keeps the half-width plus TIGHT_SLACK
# from every shape (so a gap 0.15 m wider than the body always has a free cell, at any grid
# offset), and the real outline, checked along the path, keeps OUTLINE_MARGIN.
TIGHT_SLACK = 0.05  # metres
# Off in the simulation's own base (1 m/s): under hard noise it let the robot touch more often
# (107 against 110 of 120, 2026-11-14). The real base (0.12 m/s) and hmc.run's "real" base turn it on.
CLOSE_PLAN = False
OUTLINE_MARGIN = 0.07  # metres: the 0.03 m the robot must keep, plus room for not driving the line exactly
OUTLINE_STEP = 0.05  # metres between two outline checks along a segment
CORNER_STEP = math.radians(5)  # headings checked where the path turns
TIGHT_ROUNDS = 3  # tries to plan around the spots where the outline did not fit
# Outline checks one close plan may spend (on the Pi a plan with 200 shapes took 0.29 s at 5 rounds).
CHECK_BUDGET = 400
# The outline is checked along the first OUTLINE_HORIZON of the path only. The robot plans again
# long before it gets further (every 0.5 s at most); a long detour around a chair was refused on
# 2026-11-14 for a tight spot 2 m beyond where the robot would plan again.
OUTLINE_HORIZON = 1.5  # metres along the path
# After a close plan found nothing, the next calls skip it (the planner is called about every
# 0.1 s on the robot, and a failed close plan cost 0.19 s on the Pi): about half a second.
TIGHT_COOLDOWN = 4
_tight_skip = 0  # calls still to skip
NEAR = 0.3  # metres: a shape farther than this from the corner circle cannot come within the margin
# True when the last plan_path needed the close plan. The Navigator then judges the room ahead by
# the real outline too, or the circle would stop it in front of the gap it just planned through.
LAST_PLAN_TIGHT = False
# When no way leads to the goal, plan to the reachable cell nearest to it (with the wide berth) and
# wait there. The real base stood still 2.5 m from its operator on 2026-11-15 because stray remembered
# circles closed every way across open floor; it should come as close as it can instead. Off in the
# simulation (its runs stay byte-identical); the real base (body.py, plan_server.py) turns it on.
TOWARD_UNREACHABLE = False
ESCAPE = 1.0  # metres from the start the way out of the safety zone may run
TOWARD_GAIN = 2 * CELL  # metres the reachable cell must be nearer to the goal than we are, or we stay

Cell = tuple[int, int]


def plan_path(start: Point, goal: Point, shapes: list[Shape],
              near_side: bool = False, heading: float | None = None) -> list[Point] | None:  # fmt: skip
    """Shortest free path from start to goal as a list of points, or None if there is none.

    If the goal itself is blocked (for example a person we want to walk behind), the
    path ends at the free cell closest to the goal instead. With near_side, it ends at
    the free cell on our side of the goal (see follow_step).
    First with the wide berth (the circle around the robot plus SAFETY); only when that
    finds nothing, closer, with the real outline checked along the path (TIGHT_SLACK).
    `heading` is where the robot faces at the start, for the turn onto the first segment.
    """
    global LAST_PLAN_TIGHT, _tight_skip
    LAST_PLAN_TIGHT = False
    # With TOWARD_UNREACHABLE the wide search also notes the way to the reachable cell nearest the
    # goal; it is the answer only when neither the wide nor the close plan reaches the goal itself.
    toward: dict | None = {} if TOWARD_UNREACHABLE else None
    path = _grid_path(start, goal, shapes, near_side, hmc_world.ROBOT_RADIUS + SAFETY, [], toward=toward)
    if path is not None or not CLOSE_PLAN:
        return path if path is not None or toward is None else toward.get("path")
    if _tight_skip > 0:
        _tight_skip -= 1
        return None if toward is None else toward.get("path")
    path = _close_plan(start, goal, shapes, near_side, heading)
    if path is None:
        _tight_skip = TIGHT_COOLDOWN
        return None if toward is None else toward.get("path")
    LAST_PLAN_TIGHT = True
    return path


def _close_plan(start: Point, goal: Point, shapes: list[Shape], near_side: bool,
                heading: float | None) -> list[Point] | None:  # fmt: skip
    """The close plan of plan_path: the half-width on the grid, the outline along the path."""
    avoid: list[Point] = []
    # The goal itself (the operator we follow) is not checked: the robot stops short of it anyway.
    others = [s for s in shapes if s.clearance(goal) > 0]
    budget = [CHECK_BUDGET]
    marked: dict = {}
    for _ in range(TIGHT_ROUNDS):
        path = _grid_path(start, goal, shapes, near_side, hmc_world.INSCRIBED + TIGHT_SLACK, avoid, marked)
        if path is None:
            return None
        bad = path_clear(path, start, heading, others, OUTLINE_MARGIN, budget)
        if bad == -1:
            return None  # out of checks: no close plan this time, the next replan tries again
        if bad is None:
            return path
        points = [start] + path
        a, b = points[bad], points[bad + 1]
        # block the middle of the segment that did not fit, or its end if the middle is where we stand
        mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        avoid.append(b if distance(mid, start) < CELL else mid)
    return None


@functools.lru_cache(maxsize=4)
def _footprint_edges(footprint):
    reach = max(math.hypot(px, py) for px, py in footprint)
    edges = tuple(
        (ax, ay, bx - ax, by - ay, (bx - ax) ** 2 + (by - ay) ** 2)
        for (ax, ay), (bx, by) in zip(footprint, footprint[1:] + footprint[:1])
    )
    return reach, edges


def _footprint_geometry():
    return _footprint_edges(tuple(hmc_world.FOOTPRINT))


def _outline_dist_cs(px: float, py: float, pos_x: float, pos_y: float, c: float, s: float, edges) -> float:
    dx, dy = px - pos_x, py - pos_y
    x, y = c * dx + s * dy, -s * dx + c * dy  # in the robot frame
    best, inside = math.inf, True
    for ax, ay, ex, ey, norm2 in edges:
        t = ((x - ax) * ex + (y - ay) * ey) / norm2
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0
        d = math.hypot(x - ax - t * ex, y - ay - t * ey)
        if d < best:
            best = d
        if inside and ex * (y - ay) - ey * (x - ax) < 0.0:
            inside = False
    return -best if inside else best


def outline_gap(pos: Point, heading: float, shapes: list[Shape]) -> float:
    """Smallest clearance of the robot's real outline at pos, facing heading, to the shapes.

    Shapes farther than the outline can reach plus NEAR only give a lower bound, which is
    above NEAR, so the answer is exact wherever it is below NEAR.
    """
    reach, edges = _footprint_geometry()
    px, py = pos
    c, s = math.cos(heading), math.sin(heading)
    near, gap = [], math.inf
    for shape in shapes:
        here = shape.clearance(pos)
        if here >= reach + NEAR:
            d = here - reach
            if d < gap:
                gap = d
        elif isinstance(shape, Circle):
            d = _outline_dist_cs(shape.x, shape.y, px, py, c, s, edges) - shape.r  # exact, and 10 times cheaper
            if d < gap:
                gap = d
        else:
            near.append(shape)
    if near:
        body = hmc_world.outline(px, py, heading)
        d = min(shape.clearance(p) for shape in near for p in body)
        if d < gap:
            gap = d
    return gap


def _outline_distance(px: float, py: float, pos: Point, heading: float) -> float:
    """Distance from the point to the robot's outline at pos, facing heading; negative inside."""
    _, edges = _footprint_geometry()
    return _outline_dist_cs(px, py, pos[0], pos[1], math.cos(heading), math.sin(heading), edges)


def path_clear(path: list[Point], start: Point, start_heading: float | None,
               shapes: list[Shape], margin: float, budget: list[int] | None = None) -> int | None:  # fmt: skip
    """Index of the first segment of start + path where the outline comes within margin, else None.

    Only the segments that start within OUTLINE_HORIZON of the start along the path are checked.

    budget, if given, is a one-item list of outline checks left; when it runs out the answer is -1.

    Along a segment the robot faces the segment; where the path turns, it turns on the spot
    through the headings between (CORNER_STEP). On the first segment a shape the robot already
    stands closer to than margin only has to get no closer.
    """
    points = [start] + path
    reach, _ = _footprint_geometry()
    along_path = 0.0
    max_r = 0.0
    sx, sy = start
    for a, b in zip(points, points[1:]):
        length = distance(a, b)
        if length < 1e-9:
            continue
        if along_path >= OUTLINE_HORIZON:
            break
        along_path += length
        ra = math.hypot(a[0] - sx, a[1] - sy)
        rb = math.hypot(b[0] - sx, b[1] - sy)
        if ra > max_r:
            max_r = ra
        if rb > max_r:
            max_r = rb
    thresh = max_r + reach + margin + 1e-6
    near_shapes = [s for s in shapes if s.clearance(start) <= thresh]

    facing = start_heading
    along_path = 0.0
    for i, (a, b) in enumerate(zip(points, points[1:])):
        length = distance(a, b)
        if length < 1e-9:
            continue
        if along_path >= OUTLINE_HORIZON:
            return None  # far enough: the next plans check the rest
        along_path += length
        along = math.atan2(b[1] - a[1], b[0] - a[0])
        least = margin
        if i == 0:
            least = min(margin, outline_gap(a, along if facing is None else facing, near_shapes)) - 1e-6
        checks: list[tuple[Point, float]] = []
        if facing is not None:
            turn = wrap_angle(along - facing)
            n = int(abs(turn) / CORNER_STEP)
            checks += [(a, facing + turn * k / (n + 1)) for k in range(1, n + 1)]
        n = max(1, math.ceil(length / OUTLINE_STEP))
        checks += [((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n), along) for k in range(n + 1)]
        if budget is not None:
            budget[0] -= len(checks)
            if budget[0] < 0:
                return -1
        if any(outline_gap(p, h, near_shapes) < least for p, h in checks):
            return i
        facing = along
    return None


_STEP_DIRS = ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))
_STEP_DISTS = tuple(math.hypot(di, dj) for di, dj in _STEP_DIRS)


def _grid_path(start: Point, goal: Point, shapes: list[Shape], near_side: bool,
               inflate: float, avoid: list[Point], marked: dict | None = None,
               toward: dict | None = None) -> list[Point] | None:  # fmt: skip
    """A* on a grid whose cells closer than inflate to a shape, or holding an avoid point, are blocked.

    marked, if given, keeps the cells the shapes block between calls with the same shapes and
    inflate (the close plan's rounds), so they are worked out once.
    toward, if given and the goal cannot be reached, gets "path": the way to the reachable cell
    nearest to the goal, or None when that cell is not TOWARD_GAIN nearer to it than the start.
    """
    x0 = min(start[0], goal[0]) - MARGIN
    y0 = min(start[1], goal[1]) - MARGIN
    width = int((max(start[0], goal[0]) + MARGIN - x0) / CELL) + 1
    height = int((max(start[1], goal[1]) + MARGIN - y0) / CELL) + 1
    size = width * height
    x_coords = [x0 + i * CELL for i in range(width)]
    y_coords = [y0 + j * CELL for j in range(height)]

    def cell_of(p: Point) -> Cell:
        return (int(round((p[0] - x0) / CELL)), int(round((p[1] - y0) / CELL)))

    def centre(c: Cell) -> Point:
        return (x0 + c[0] * CELL, y0 + c[1] * CELL)

    # Mark blocked cells. Only look at the cells near each shape, which keeps it fast.
    if marked is not None and "cells" in marked:
        blocked = bytearray(marked["cells"])
    else:
        blocked = bytearray(size)
        for shape in shapes:
            bx0, by0, bx1, by1 = shape.bounds()
            i_lo = max(int(round((bx0 - inflate - x0) / CELL)), 0)
            i_hi = min(int(round((bx1 + inflate - x0) / CELL)), width - 1)
            j_lo = max(int(round((by0 - inflate - y0) / CELL)), 0)
            j_hi = min(int(round((by1 + inflate - y0) / CELL)), height - 1)
            if isinstance(shape, Circle):
                sx, sy, sr = shape.x, shape.y, shape.r
                thresh = sr + inflate
                thresh2 = thresh * thresh + 1e-12
                for i in range(i_lo, i_hi + 1):
                    dx = x_coords[i] - sx
                    dx2 = dx * dx
                    if dx2 >= thresh2:
                        continue
                    base = i * height
                    for j in range(j_lo, j_hi + 1):
                        if blocked[base + j]:
                            continue
                        dy = y_coords[j] - sy
                        if dx2 + dy * dy < thresh2 and math.hypot(dx, dy) - sr < inflate:
                            blocked[base + j] = 1
            else:
                for i in range(i_lo, i_hi + 1):
                    cx = x_coords[i]
                    base = i * height
                    for j in range(j_lo, j_hi + 1):
                        if not blocked[base + j] and shape.clearance((cx, y_coords[j])) < inflate:
                            blocked[base + j] = 1
        if marked is not None:
            marked["cells"] = bytes(blocked)
    for p in avoid:
        ai, aj = cell_of(p)
        if 0 <= ai < width and 0 <= aj < height:
            blocked[ai * height + aj] = 1

    # If we ended up inside the safety zone, there would be no way out. So free the cells
    # around us that are no closer to anything than we are now: we may only move away.
    start_cell = cell_of(start)
    sx_start, sy_start = start
    here_clear = min((s.clearance(start) for s in shapes), default=math.inf)
    # Beyond that disc the way out goes on through the cells joined to it, up to ESCAPE away, until a free
    # cell: the disc alone could end inside the zones of other shapes and trap us (run 20261115-023855).
    if here_clear < inflate:
        close_reach = here_clear + max(inflate, ESCAPE) + 1e-9
        close_shapes = [s for s in shapes if s.clearance(start) < close_reach]
        reach = int(inflate / CELL) + 1
        out = bytearray(size)
        todo = []
        si, sj = start_cell
        if 0 <= si < width and 0 <= sj < height:
            s_idx = si * height + sj
            out[s_idx] = 1
            todo.append((si, sj))
        for i in range(max(0, si - reach), min(width - 1, si + reach) + 1):
            cx = x_coords[i]
            base = i * height
            for j in range(max(0, sj - reach), min(height - 1, sj + reach) + 1):
                if math.hypot(cx - sx_start, y_coords[j] - sy_start) <= inflate and all(
                    s.clearance((cx, y_coords[j])) >= here_clear for s in close_shapes
                ):
                    idx = base + j
                    blocked[idx] = 0
                    if not out[idx]:
                        out[idx] = 1
                        todo.append((i, j))
        while todo:
            ci, cj = todo.pop()
            for di in (-1, 0, 1):
                ni = ci + di
                if not (0 <= ni < width):
                    continue
                n_base = ni * height
                cx = x_coords[ni]
                for dj in (-1, 0, 1):
                    nj = cj + dj
                    if not (0 <= nj < height):
                        continue
                    n_idx = n_base + nj
                    if out[n_idx]:
                        continue
                    out[n_idx] = 1
                    cy = y_coords[nj]
                    if blocked[n_idx] and math.hypot(cx - sx_start, cy - sy_start) <= ESCAPE and all(
                        s.clearance((cx, cy)) >= here_clear for s in close_shapes
                    ):
                        blocked[n_idx] = 0
                        todo.append((ni, nj))
    start_idx = start_cell[0] * height + start_cell[1]
    if 0 <= start_cell[0] < width and 0 <= start_cell[1] < height:
        blocked[start_idx] = 0  # we are already here, so we must be able to leave
    goal_cell = cell_of(goal)
    gi, gj = goal_cell
    if 0 <= gi < width and 0 <= gj < height and blocked[gi * height + gj]:
        gx, gy = goal
        max_r = max(gi, width - 1 - gi, gj, height - 1 - gj)
        free = []
        best_d = math.inf
        limit_r = max_r
        extra = CELL if near_side else 0.0
        r = 1
        while r <= limit_r:
            i0, i1 = max(0, gi - r), min(width - 1, gi + r)
            ring_cells = []
            for j in (gj - r, gj + r):
                if 0 <= j < height:
                    for i in range(i0, i1 + 1):
                        if not blocked[i * height + j]:
                            ring_cells.append((i, j))
            for i in (gi - r, gi + r):
                if 0 <= i < width:
                    base = i * height
                    for j in range(max(0, gj - r + 1), min(height - 1, gj + r - 1) + 1):
                        if not blocked[base + j]:
                            ring_cells.append((i, j))
            if ring_cells:
                free.extend(ring_cells)
                ring_best = min(math.hypot(x_coords[i] - gx, y_coords[j] - gy) for i, j in ring_cells)
                if ring_best < best_d:
                    best_d = ring_best
                    limit_r = min(max_r, int(math.ceil((best_d + extra) / CELL)) + 2)
            r += 1
        goal_cell = min(free, key=lambda c: (math.hypot(x_coords[c[0]] - gx, y_coords[c[1]] - gy), c))
        if near_side:
            # The free cells around a person form a ring, all almost as close to the
            # goal. Take the one on our side, or the path end jumps around the person.
            nearest = math.hypot(x_coords[goal_cell[0]] - gx, y_coords[goal_cell[1]] - gy)
            ring = [c for c in free if math.hypot(x_coords[c[0]] - gx, y_coords[c[1]] - gy) <= nearest + CELL]
            goal_cell = min(ring, key=lambda c: (math.hypot(x_coords[c[0]] - sx_start, y_coords[c[1]] - sy_start), c))

    def way_to(idx: int) -> list[Point]:
        path = [idx]
        while came_from[path[-1]] != -1:
            path.append(came_from[path[-1]])
        return [(x_coords[k // height], y_coords[k % height]) for k in reversed(path[:-1])]  # drop the start cell

    # A* search. Steps go to the 8 neighbours. A diagonal step needs both side cells free.
    neighbors = tuple(
        (di, dj, di * height + dj, CELL * d, di * height, dj)
        for (di, dj), d in zip(_STEP_DIRS, _STEP_DISTS)
    )
    goal_idx = goal_cell[0] * height + goal_cell[1]
    goal_cx, goal_cy = centre(goal_cell)
    goal_x, goal_y = goal
    came_from = [-1] * size
    cost = [math.inf] * size
    cost[start_idx] = 0.0
    frontier = [(math.hypot(sx_start - goal_cx, sy_start - goal_cy), start_idx)]
    best = start_idx  # the reached cell nearest to the goal, for toward
    best_dist = math.hypot(x_coords[start_cell[0]] - goal_x, y_coords[start_cell[1]] - goal_y) if (
        0 <= start_cell[0] < width and 0 <= start_cell[1] < height
    ) else distance(centre(start_cell), goal)
    # Toward the goal, not round the houses: only cells whose way is no longer than the goal is far
    # (the recorded case found a cell 0.9 m from the operator, but over a 4.8 m detour out of view).
    detour = distance(start, goal)
    closed = bytearray(size)
    while frontier:
        _, current = heapq.heappop(frontier)
        if current == goal_idx:
            return way_to(current)
        if closed[current]:
            continue
        closed[current] = 1
        cur_cost = cost[current]
        ci, cj = divmod(current, height)
        if cur_cost <= detour:
            cd = math.hypot(x_coords[ci] - goal_x, y_coords[cj] - goal_y)
            if cd < best_dist:
                best = current  # the cost of a popped cell is final (the guess never overestimates)
                best_dist = cd
        for di, dj, d_idx, step_cost, di_off, dj_off in neighbors:
            ni, nj = ci + di, cj + dj
            if not (0 <= ni < width and 0 <= nj < height):
                continue
            nxt = current + d_idx
            if blocked[nxt] or closed[nxt]:
                continue
            if di and dj and (blocked[current + di_off] or blocked[current + dj_off]):
                continue
            new_cost = cur_cost + step_cost
            if new_cost < cost[nxt]:
                cost[nxt] = new_cost
                came_from[nxt] = current
                guess = new_cost + math.hypot(x_coords[ni] - goal_cx, y_coords[nj] - goal_cy)
                heapq.heappush(frontier, (guess, nxt))
    # The search ran out: every cell we can reach was visited, and best is the nearest to the goal.
    if toward is not None:
        gain = distance(start, goal) - best_dist
        toward["path"] = way_to(best) if best != start_idx and gain >= TOWARD_GAIN else None
    return None


class Navigator:
    """Drives the robot along a planned path and replans when the world changes."""

    def __init__(self) -> None:
        self.path: list[Point] = []
        self._goal: Point | None = None
        self._shape_count = -1
        self._planned_at = -math.inf
        self.tight = False  # the path came from the close plan (LAST_PLAN_TIGHT)
        global _tight_skip
        _tight_skip = 0  # a new run starts without the last run's cooldown (the ladder runs many in one process)

    def _needs_plan(self, goal: Point, shapes: list[Shape], now: float) -> bool:
        return (
            self._goal is None
            or distance(goal, self._goal) > REPLAN_IF_GOAL_MOVED
            or (REPLAN_ON_NEW_SHAPES and len(shapes) != self._shape_count)  # we just saw something new
            or now - self._planned_at >= REPLAN_EVERY - 1e-9
        )

    def step(
        self,
        robot: Robot,
        goal: Point,
        shapes: list[Shape],
        now: float,
        dt: float,
        stop_distance: float = GOAL_TOLERANCE,
        near_side: bool = False,
    ) -> bool:
        """One step toward the goal. Returns True once we are within stop_distance."""
        if distance(robot.pos, goal) <= stop_distance + 1e-9:
            robot.brake(dt)
            return True
        if self._needs_plan(goal, shapes, now):
            self.path = plan_path(robot.pos, goal, shapes, near_side, robot.heading) or []  # no path: wait here
            self.tight = LAST_PLAN_TIGHT
            self._goal, self._shape_count, self._planned_at = goal, len(shapes), now
        # Keep the last waypoint, the goal itself, until we are there.
        while len(self.path) > 1 and distance(robot.pos, self.path[0]) <= WAYPOINT_REACHED:
            self.path.pop(0)
        if self.path:
            aim = self.path[0]
            for point in self.path:
                if distance(robot.pos, point) > AIM_AHEAD:
                    break
                aim = point
            # Brake in time for the goal, not for every waypoint on the way. The robot
            # also needs room to stop when the plan changes (it rolls on while it brakes),
            # so it slows down when something is close in front of it, both where it
            # faces now and where it is turning to.
            free_there = free_ahead(robot, shapes, _heading_to(robot, aim), self.tight)
            if free_there == 0.0:
                # The straight line to the far waypoint cuts too close to something:
                # aim at the next waypoint instead, the planner says it is free.
                aim = self.path[0]
                free_there = free_ahead(robot, shapes, _heading_to(robot, aim), self.tight)
            # While it turns toward the aim it also rolls through every heading in between,
            # so check those too. Checking only the two ends let a fast robot swing into
            # something beside its path before it could brake.
            here = robot.heading
            turn = wrap_angle(_heading_to(robot, aim) - here)
            steps = int(abs(turn) / SWEEP_STEP)
            swept = min(
                (free_ahead(robot, shapes, here + turn * k / (steps + 1), self.tight) for k in range(1, steps + 1)),
                default=math.inf,
            )
            stop_in = min(
                distance(robot.pos, goal) - stop_distance,
                free_ahead(robot, shapes, robot.heading, self.tight),
                free_there,
                swept,
                # Never drive faster than we can stop within what we are sure to see:
                # a hard-to-see object shows up only SURE_SEEN metres from its edge.
                SURE_SEEN - hmc_world.ROBOT_RADIUS - STOP_MARGIN,
            )
            robot.drive_toward(aim, dt, stop_in=stop_in)
        else:
            robot.brake(dt)
        return distance(robot.pos, goal) <= stop_distance + 1e-9


def _heading_to(robot: Robot, point: Point) -> float:
    return math.atan2(point[1] - robot.y, point[0] - robot.x)


def _compute_full_free(look_ahead: float, free_step: float) -> float:
    free = 0.0
    while free < look_ahead:
        free += free_step
    return free


_DEFAULT_LOOK_AHEAD = LOOK_AHEAD
_DEFAULT_FREE_STEP = FREE_STEP
_FULL_FREE = _compute_full_free(LOOK_AHEAD, FREE_STEP)


def free_ahead(robot: Robot, shapes: list[Shape], heading: float, outline: bool = False) -> float:
    """How far the robot can roll straight on in this heading before it gets too close.

    A shape only counts when rolling on brings us closer to it, so we can still drive
    along a wall or away from something we are already close to (like the planner).
    With outline, a shape the circle flags still counts only if the real outline gets that close.
    """
    rx, ry = robot.x, robot.y
    cos_h, sin_h = math.cos(heading), math.sin(heading)
    limit = hmc_world.ROBOT_RADIUS + STOP_MARGIN
    max_reach = LOOK_AHEAD + FREE_STEP + limit + 1e-9
    active = []
    for shape in shapes:
        if isinstance(shape, Circle):
            dx, dy = shape.x - rx, shape.y - ry
            if dx * cos_h + dy * sin_h <= -1e-9:
                continue  # behind the robot along this ray: rolling ahead moves away
            if abs(-dx * sin_h + dy * cos_h) - shape.r > limit + 1e-9:
                continue  # outside the swept corridor of width limit
            now = math.hypot(dx, dy) - shape.r
            if now <= max_reach:
                active.append((shape, now, True))
        else:
            now = shape.clearance((rx, ry))
            if now <= max_reach:
                active.append((shape, now, False))
    if not active:
        if LOOK_AHEAD == _DEFAULT_LOOK_AHEAD and FREE_STEP == _DEFAULT_FREE_STEP:
            return _FULL_FREE
        return _compute_full_free(LOOK_AHEAD, FREE_STEP)

    free = 0.0
    body_now: dict[int, float] = {}  # outline gap now, per active shape, worked out only when needed
    while free < LOOK_AHEAD:
        step = free + FREE_STEP
        x = rx + cos_h * step
        y = ry + sin_h * step
        for k, (shape, now, is_circle) in enumerate(active):
            there = (math.hypot(x - shape.x, y - shape.y) - shape.r) if is_circle else shape.clearance((x, y))
            if there <= limit and there < now:
                if not outline:
                    return free
                # The circle around the robot is too close; the real outline may still pass
                # (a side of the square beside a door post). It decides, by the same rule.
                if k not in body_now:
                    body_now[k] = outline_gap((rx, ry), heading, [shape])
                body = outline_gap((x, y), heading, [shape])
                if body <= STOP_MARGIN and body < body_now[k]:
                    return free
        free = step
    return free


def follow_step(navigator: Navigator, robot: Robot, operator_pos: Point,
                shapes: list[Shape], now: float, dt: float,
                follow_distance: float = FOLLOW_DISTANCE) -> bool:  # fmt: skip
    """One step of following: close the gap, but stop follow_distance away."""
    # The real robot stops so close (0.8 m) that it drives right up to the free ring
    # around the operator, where it matters which ring cell the path ends at. The
    # simulation (1.5 m) keeps its old choice, so its six maps stay byte-identical.
    ring = hmc_world.PERSON_RADIUS + hmc_world.ROBOT_RADIUS + SAFETY
    near_side = follow_distance < ring + 0.3
    return navigator.step(robot, operator_pos, shapes, now, dt, follow_distance, near_side)
