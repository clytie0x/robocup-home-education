"""Properties of the Pi's sensing and stop checks over ANY input, not a few picked ones.

- wheels.feed_frames: firmware replies cut at ANY points across reads give exactly the replies, the
  same as the uncut stream (44e309d: a reply split across two reads was taken as stale odometry,
  and runs stopped on prefixes such as 'Ox:+000.');
- lidar: the same packets cut at ANY points, with noise between them, give the same samples and
  the same revolution as one pass (test_lidar.py tries six fixed chunk sizes);
- safety.must_stop: more obstacles never make it safe to go, a faster forward speed never needs
  less room, and any NaN means stop;
- wheels.clamp_curvature: the command stays inside the base's limits and keeps its turning radius.
"""
import math
import unittest
from pathlib import Path

try:
    from hypothesis import given, settings, strategies as st
except ModuleNotFoundError as exc:
    if exc.name != "hypothesis":
        raise
    raise unittest.SkipTest("Hypothesis is needed for the sensing property tests") from None

import lidar
import params
import safety
import wheels

HERE = Path(__file__).resolve().parent
LIDAR_PACKETS = bytes.fromhex((HERE / "fixtures" / "lidar-4-packets.hex").read_text().strip())
P = params.load()


def cut(data, points):
    """data in pieces at the given cut points."""
    points = sorted({min(max(p, 0), len(data)) for p in points})
    pieces, last = [], 0
    for point in points + [len(data)]:
        pieces.append(data[last:point])
        last = point
    return pieces


@st.composite
def odom_frame(draw):
    n = [draw(st.integers(-99999, 99999)) for _ in range(3)]
    field = ["%s%03d.%02d" % ("-" if v < 0 else "+", abs(v) // 100, abs(v) % 100) for v in n]
    return ("Ox:%s,y:%s,th:%s#" % tuple(field)).encode()


@st.composite
def status_frame(draw):
    left, right = draw(st.integers(-9999999, 9999999)), draw(st.integers(-9999999, 9999999))
    pl, pr = draw(st.integers(-100, 100)), draw(st.integers(-100, 100))
    return ("Eleft:%+08d,right:%+08d,pwm:%+04d,%+04d,flags:%02X#" % (left, right, pl, pr,
                                                                    draw(st.integers(0, 255)))).encode()


FRAMES = st.lists(st.one_of(odom_frame(), status_frame()), min_size=1, max_size=8)
SEPARATORS = st.sampled_from([b"", b"\r\n", b"\n", b"\r"])


class WheelReplies(unittest.TestCase):
    @settings(max_examples=1000, deadline=None)
    @given(FRAMES, st.lists(SEPARATORS, min_size=8, max_size=8), st.lists(st.integers(0, 400), max_size=12))
    def test_replies_cut_anywhere_come_out_whole_and_in_order(self, frames, separators, points):
        stream = b"".join(frame + sep for frame, sep in zip(frames, separators))
        buf, lines = bytearray(), []
        for piece in cut(stream, points):
            buf, got = wheels.feed_frames(buf, piece)
            lines += got
        self.assertEqual(lines, frames)
        self.assertEqual(bytes(buf), b"", "nothing left over once every reply is complete")
        for line in lines:  # and each one is read as what it says
            (wheels.parse_odom if line.startswith(b"O") else wheels.parse_status)(line.decode())


NOISE = st.binary(max_size=30)


class LidarStream(unittest.TestCase):
    @settings(max_examples=500, deadline=None)
    @given(st.lists(NOISE, min_size=4, max_size=4), st.lists(st.integers(0, 2000), max_size=15),
           st.integers(1, 3))
    def test_packets_cut_anywhere_give_the_same_samples(self, noise, points, repeats):
        data = b"".join(n + LIDAR_PACKETS for n in noise[:repeats + 1])
        whole = lidar.parse_samples(data)
        stream = lidar.ScanStream(clock=lambda: 0.0)
        one = lidar.ScanStream(clock=lambda: 0.0)
        one.feed(data)
        samples = []
        rest = b""
        for piece in cut(data, points):
            got, rest = lidar._extract(rest + piece)
            samples += got
            stream.feed(piece)
        self.assertEqual(samples, whole)
        self.assertEqual(stream.current, one.current)
        self.assertEqual(stream.last, one.last)


COORD = st.floats(-3.0, 3.0, allow_nan=False)
POINTS = st.lists(st.tuples(COORD, COORD), max_size=25)
SPEED = st.floats(0.0, 0.2)
TURN = st.floats(-0.6, 0.6)


class StopCheck(unittest.TestCase):
    @settings(max_examples=600, deadline=None)
    @given(POINTS, POINTS, SPEED, TURN)
    def test_more_obstacles_never_make_it_safe_to_go(self, points, more, v, w):
        if safety.must_stop(points, v, w, P):
            self.assertTrue(safety.must_stop(points + more, v, w, P), "adding %r made it safe" % (more,))

    @settings(max_examples=600, deadline=None)
    @given(POINTS, SPEED, SPEED)
    def test_a_faster_straight_run_never_needs_less_room(self, points, v1, v2):
        slow, fast = sorted((v1, v2))
        if safety.must_stop(points, slow, 0.0, P):
            self.assertTrue(safety.must_stop(points, fast, 0.0, P))

    @settings(max_examples=300, deadline=None)
    @given(POINTS, st.integers(0, 24), SPEED, TURN, st.sampled_from(["x", "y", "v", "w"]))
    def test_any_nan_means_stop(self, points, at, v, w, where):
        points = list(points) or [(1.0, 0.0)]
        if where in ("x", "y"):
            x, y = points[at % len(points)]
            points[at % len(points)] = (math.nan, y) if where == "x" else (x, math.nan)
        v = math.nan if where == "v" else v
        w = math.nan if where == "w" else w
        self.assertTrue(safety.must_stop(points, v, w, P))

    def test_standing_still_never_needs_a_stop(self):
        self.assertFalse(safety.must_stop([(0.21, 0.0), (0.0, 0.2)], 0.0, 0.0, P))


class CurvatureClamp(unittest.TestCase):
    @settings(max_examples=2000, deadline=None)
    @given(st.floats(0.0, 10.0, exclude_min=True), st.floats(-10.0, 10.0))
    def test_inside_the_limits_with_the_same_radius(self, v, w):
        v2, w2 = wheels.clamp_curvature(v, w, P)
        self.assertLessEqual(v2, P["max_speed"] * (1 + 1e-12))
        self.assertLessEqual(abs(w2), P["max_turn_rate"] * (1 + 1e-12))
        self.assertLessEqual(v2, v)
        self.assertLessEqual(abs(w2), abs(w))
        self.assertAlmostEqual(v2 * w, w2 * v, delta=1e-12 * max(1.0, abs(v * w)))  # radius v / w kept


if __name__ == "__main__":
    unittest.main()
