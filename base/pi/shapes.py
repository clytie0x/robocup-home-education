"""Obstacle circles for the planner, in the odometry frame."""
import math

import numpy as np

from hmc.world import Circle

import footprint
import lidar

RADIUS = 0.05  # m
LIDAR_CELL = 0.1  # m, one circle per cell
DEPTH_CELL = 0.05
DEPTH_KEEP = 10.0  # s a depth point lives after it was last seen
PERSON_CLEAR = 0.45  # m around a person that is not an obstacle (the brain adds a person circle)
# A belt or table top above the LiDAR plane leaves the Xtion's view close by (above the image's top edge, and beside
# the robot after a turn), and the robot (robot_height) is taller than a barrier belt: such a remembered point this
# near is kept while the camera cannot see it. Lower things (a bag, a small object) age DEPTH_KEEP as before.
OVERHANG_M = 0.5  # m above the floor: well above the LiDAR plane and a bag's top
FREEZE_R = 1.5  # m from the turning centre
DEPTH_SIZE = (320, 240)  # px, the Xtion's depth image (camera.py)
VIEW_MARGIN = math.radians(2.0)  # this close to the image's edge counts as out of view


class ObstacleMemory:
    def __init__(self, p):
        self.p = p
        self._depth = {}  # cell -> (x, y, time last seen or kept, highest point above the floor or None), odometry frame

    def update(self, now, pose, scan, depth_points, people, heights=None):
        """Circles for this moment. people are (x, y) in the odometry frame.

        scan: (degrees, metres) as from lidar.py. depth_points: (N, 2) base-frame array, or
        None when there was no usable depth image (the remembered points still count). heights: each depth
        point's height above the floor (m), or None: an overhang (OVERHANG_M or higher) within FREEZE_R is kept
        while the camera cannot see it; everything else ages DEPTH_KEEP as before.
        """
        px0, py0, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        people_list = list(people)
        clear2 = PERSON_CLEAR * PERSON_CLEAR

        def near_person(x, y):
            return any((x - px) * (x - px) + (y - py) * (y - py) < clear2 for px, py in people_list) if people_list else False

        seen = set()
        if depth_points is not None:
            pts_iter = depth_points.tolist() if hasattr(depth_points, "tolist") else depth_points
            h_iter = None if heights is None else (heights.tolist() if hasattr(heights, "tolist") else heights)
            for i, (bx, by) in enumerate(pts_iter):
                x = px0 + c * bx - s * by
                y = py0 + s * bx + c * by
                if not near_person(x, y):
                    cell = (math.floor(x / DEPTH_CELL), math.floor(y / DEPTH_CELL))
                    z = None if h_iter is None else float(h_iter[i])
                    old = self._depth.get(cell)
                    if z is not None and old is not None and old[3] is not None:
                        z = max(z, old[3])
                    self._depth[cell] = (x, y, now, z)
                    seen.add(cell)

        p = self.p
        cam_x, cam_y, cam_h = p["camera_x"], p.get("camera_y", 0.0), p["camera_height"]
        width, height = DEPTH_SIZE
        half = math.radians(p["camera_hfov_deg"]) / 2
        top = math.atan(((height - 1) / 2) / ((width / 2) / math.tan(half)))
        pitch = math.radians(p["camera_pitch_deg"])
        half_lim, top_lim = half - VIEW_MARGIN, top - VIEW_MARGIN
        freeze_r2 = FREEZE_R * FREEZE_R
        for cell, (x, y, t, z) in list(self._depth.items()):
            if cell in seen or z is None or z < OVERHANG_M:
                continue
            dx_o, dy_o = x - px0, y - py0
            if dx_o * dx_o + dy_o * dy_o > freeze_r2:
                continue
            bx = c * dx_o + s * dy_o
            by = -s * dx_o + c * dy_o
            dx, dy, dz = bx - cam_x, by - cam_y, z - cam_h
            up = math.atan2(dz, math.hypot(dx, dy)) - pitch
            if abs(math.atan2(dy, dx)) > half_lim or up > top_lim:
                self._depth[cell] = (x, y, now, z)  # out of view close by: kept until the camera can check it
        self._depth = {cell: kept for cell, kept in self._depth.items() if now - kept[2] <= DEPTH_KEEP}

        lidar_cells = {}
        usable = lidar.usable(scan)
        if usable:
            arr = np.asarray(usable, dtype=float)
            rad = np.deg2rad(arr[:, 0])
            r = arr[:, 1]
            bases = np.column_stack((r * np.cos(rad) + p["lidar_x"], r * np.sin(rad)))
            own = footprint.own_mask(bases, p)  # the arm, cable and bag are not obstacles for the planner
            kept_b = bases[~own]
            if len(kept_b):
                bx, by = kept_b[:, 0], kept_b[:, 1]
                ox = px0 + c * bx - s * by
                oy = py0 + s * bx + c * by
                for x, y in zip(ox.tolist(), oy.tolist()):
                    if not near_person(x, y):
                        lidar_cells.setdefault((math.floor(x / LIDAR_CELL), math.floor(y / LIDAR_CELL)), (x, y))

        return [Circle(x, y, RADIUS) for x, y in lidar_cells.values()] + [
            Circle(x, y, RADIUS) for x, y, _, _ in self._depth.values() if not near_person(x, y)
        ]  # memory stays whole: a person passing by only hides points while near

    def _unseen_overhang(self, base, z):
        """True for an overhang (z of OVERHANG_M or more) within FREEZE_R that the depth camera cannot see now: above
        the top edge of its image (pinhole, tilted up by camera_pitch_deg) or outside its width."""
        p = self.p
        if z < OVERHANG_M or math.hypot(*base) > FREEZE_R:
            return False
        dx, dy, dz = base[0] - p["camera_x"], base[1] - p.get("camera_y", 0.0), z - p["camera_height"]
        width, height = DEPTH_SIZE
        half = math.radians(p["camera_hfov_deg"]) / 2
        top = math.atan(((height - 1) / 2) / ((width / 2) / math.tan(half)))  # the top edge, above the optical axis
        up = math.atan2(dz, math.hypot(dx, dy)) - math.radians(p["camera_pitch_deg"])
        return abs(math.atan2(dy, dx)) > half - VIEW_MARGIN or up > top - VIEW_MARGIN
