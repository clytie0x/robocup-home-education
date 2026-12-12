import math
import unittest

import numpy as np

import depth_obstacles
import params

P = dict(params.load(), camera_height=0.07, camera_pitch_deg=20.0, camera_x=0.205, robot_height=0.24)
W, H = 320, 240


def scene_depth(p, faces=(), wall_x=3.5):
    """Depth in mm of a flat floor, a far wall at base x = wall_x, and upright faces.

    A face is (x, y0, y1, z0, z1): a rectangle at base x, seen from the front.
    The camera is tilted up by camera_pitch_deg (the same pinhole convention as sensor_check).
    """
    pitch = math.radians(p["camera_pitch_deg"])
    f = (W / 2) / math.tan(math.radians(p["camera_hfov_deg"]) / 2)
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    rx, ry = (u - (W - 1) / 2) / f, (v - (H - 1) / 2) / f
    # ray = forward + rx * right + ry * down, in (x forward, y left, z up); depth is the forward share, so t = depth
    dx = math.cos(pitch) + ry * math.sin(pitch)
    dy = rx  # image is mirrored: image right is the robot's left
    dz = math.sin(pitch) - ry * math.cos(pitch)
    cam = (p["camera_x"], p["camera_y"], p["camera_height"])
    best = np.full(rx.shape, np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = -cam[2] / dz
        best = np.where((dz < 0) & (t > 0), t, best)
        for x, y0, y1, z0, z1 in [(wall_x, -9, 9, 0, 9)] + list(faces):
            t = (x - cam[0]) / dx
            y = cam[1] + t * dy
            z = cam[2] + t * dz
            hit = (dx > 0) & (t > 0) & (y >= y0) & (y <= y1) & (z >= z0) & (z <= z1)
            best = np.where(hit & (t < best), t, best)
    return np.where(np.isfinite(best), best * 1000, 0).astype(np.uint16)


class DepthObstacleTest(unittest.TestCase):
    def test_floor_is_not_an_obstacle_and_a_box_is(self):
        floor = depth_obstacles.points(scene_depth(P), P)
        self.assertEqual(floor.shape, (0, 2))  # the wall at 3.5 m is out of range, the floor is flat
        box = depth_obstacles.points(scene_depth(P, [(1.2, -0.15, 0.15, 0, 0.12)]), P)
        self.assertGreater(len(box), 5)
        self.assertTrue(np.all(np.abs(box[:, 0] - 1.2) < 0.05), box[:, 0])
        self.assertTrue(np.all(np.abs(box[:, 1]) < 0.2))

    def test_a_box_on_the_left_appears_on_the_left(self):
        depth = scene_depth(P, [(1.2, 0.2, 0.6, 0, 0.12)])
        box = depth_obstacles.points(depth, P)
        self.assertGreater(len(box), 5)
        self.assertTrue(np.all(np.abs(box[:, 1] - 0.4) < 0.25), box[:, 1])
        # the box's pixels sit on the image's right half
        near = (depth > 0) & (depth < 1100)  # the box face; floor starts further out
        self.assertGreater(np.nonzero(near)[1].min(), W // 2)

    def test_one_blind_third_makes_the_image_blind(self):
        depth = scene_depth(P)
        depth[:, : W // 3] = 0
        self.assertIsNone(depth_obstacles.points(depth, P))

    def test_level_camera_sees_the_box_too(self):
        level = dict(P, camera_pitch_deg=0.0)
        self.assertEqual(depth_obstacles.points(scene_depth(level), level).shape, (0, 2))
        box = depth_obstacles.points(scene_depth(level, [(1.2, -0.15, 0.15, 0, 0.12)]), level)
        self.assertGreater(len(box), 5)
        self.assertTrue(np.all(np.abs(box[:, 0] - 1.2) < 0.05))

    def test_things_above_the_robot_are_ignored(self):
        shelf = depth_obstacles.points(scene_depth(P, [(1.2, -0.3, 0.3, 0.5, 0.6)]), P)
        self.assertIsNotNone(shelf)
        self.assertEqual(len(shelf), 0)

    def test_a_blind_depth_image_is_none_not_empty(self):
        self.assertIsNone(depth_obstacles.points(np.zeros((240, 320), np.uint16), P))

    def test_unmeasured_camera_pose_is_an_error(self):
        with self.assertRaises(ValueError):
            depth_obstacles.points(scene_depth(P), dict(P, camera_height=None))

    def test_retractable_barrier_belt_is_seen_with_real_robot_height(self):
        real = params.load()
        # A 7 cm tall retractable barrier belt 0.85..0.92 m above the floor at x = 1.8 m
        belt = depth_obstacles.points(scene_depth(real, [(1.8, -0.4, 0.4, 0.85, 0.92)]), real)
        self.assertIsNotNone(belt)
        self.assertGreater(len(belt), 5)
        self.assertTrue(np.all(np.abs(belt[:, 0] - 1.8) < 0.08), belt[:, 0])

    def test_the_height_of_each_cell_comes_on_request(self):
        real = params.load()
        depth = scene_depth(real, [(1.8, -0.4, 0.4, 0.85, 0.92)])
        belt = depth_obstacles.points(depth, real, heights=True)
        self.assertEqual(belt.shape[1], 3)
        self.assertTrue(np.all((belt[:, 2] > 0.84) & (belt[:, 2] < 0.93)), belt[:, 2])  # the cell's highest pixel
        np.testing.assert_allclose(belt[:, :2], depth_obstacles.points(depth, real))  # the same cells as before
        self.assertIsNone(depth_obstacles.points(np.zeros((240, 320), np.uint16), real, heights=True))

    def test_isolated_flying_depth_pixels_are_dropped(self):
        depth = scene_depth(P)
        depth[100, 160] = 1200  # 1 stray pixel in mid-air
        depth[100, 161] = 1200  # 2 stray pixels (< MIN_CELL_PIXELS)
        pts = depth_obstacles.points(depth, P)
        self.assertEqual(len(pts), 0)

    def test_grid_dedup_matches_unique_reference_across_scenes(self):
        import footprint
        real = params.load()

        def ref_points(depth, p, heights=False):
            valid = depth > 0
            if any(third.mean() < depth_obstacles.MIN_VALID_SHARE for third in np.array_split(valid, 3, axis=1)):
                return None
            near = valid & (depth < depth_obstacles.MAX_RANGE * 1000)
            right, down = depth_obstacles._rays(depth.shape, p["camera_hfov_deg"])
            z = depth[near] / 1000.0
            pitch = math.radians(p["camera_pitch_deg"])
            ahead = p["camera_x"] + z * math.cos(pitch) + (down[near] * z) * math.sin(pitch)
            left = p["camera_y"] + right[near] * z
            up = p["camera_height"] + z * math.sin(pitch) - (down[near] * z) * math.cos(pitch)
            keep = (up > depth_obstacles.MIN_HEIGHT) & (up < p["robot_height"])
            xy = np.column_stack([ahead[keep], left[keep]])
            if len(xy) == 0:
                return np.empty((0, 3)) if heights else xy
            cells = np.floor(xy / depth_obstacles.CELL).astype(np.int64)
            _, first, inverse, counts = np.unique(cells, axis=0, return_index=True, return_inverse=True, return_counts=True)
            top = np.full(len(first), -np.inf)
            np.maximum.at(top, inverse.ravel(), up[keep])
            good = np.flatnonzero(counts >= depth_obstacles.MIN_CELL_PIXELS)
            good = good[np.argsort(first[good])]
            xy, top = xy[first[good]], top[good]
            kept = footprint.drop_self(xy, p, sensor="depth")
            if not heights:
                return kept
            return np.column_stack([kept, top[~footprint.own_mask(xy, p)]]) if len(xy) else np.empty((0, 3))

        scenes = [
            scene_depth(real),
            scene_depth(real, [(0.26, -0.05, 0.05, 0.1, 0.4), (1.2, -0.4, 0.4, 0.0, 0.8), (1.8, -0.9, -0.2, 0.5, 0.95)]),
            scene_depth(real, [(1.1, 0.1, 0.5, 0.2, 0.6)]),
        ]
        # Also include stray pixels below MIN_CELL_PIXELS
        scenes[2][120, 100] = 1100
        scenes[2][120, 101] = 1100
        for depth in scenes:
            for h in (False, True):
                got = depth_obstacles.points(depth, real, heights=h)
                got_last = dict(depth_obstacles.points.last)
                exp = ref_points(depth, real, heights=h)
                exp_last = dict(footprint.LAST["depth"])
                np.testing.assert_allclose(got, exp, atol=1e-12)
                self.assertEqual(got_last["count"], exp_last["count"])
                self.assertEqual(got_last["nearest"], exp_last["nearest"])


if __name__ == "__main__":
    unittest.main()
