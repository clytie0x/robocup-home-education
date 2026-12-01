"""The Pi and the firmware agree on the wire, for every value, not just the ones a test happened to pick.

The firmware's protocol.c is compiled here as a small library and called through ctypes, so this is
the real C code, the same file that is flashed. Hypothesis then checks both directions:

- firmware to Pi: every reply the firmware can write (O#, E#, P#, D#, K#), for ANY float it may hold
  (NaN, infinities, huge, tiny), fits the 64-byte reply buffer, and the Pi's own parser reads it back
  as the value, rounded, or held at the edge of the field. CBMC cannot see inside snprintf, so this
  is how the proofs in base/firmware/proofs get the formatters' contract ("a reply fits its buffer");
- Pi to firmware: every drive packet wheels.packet() and reverse_packet() can build parses on the
  firmware as the same speeds;
- the firmware's parser accepts exactly the grammar in protocol.h, checked against a regular
  expression written from that comment (so trailing junk such as "F027|+034xyz" is refused).

Needs a C compiler (CI has gcc; base/firmware's make test uses it too).
"""
import ctypes
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
FIRMWARE = HERE.parent.parent / "firmware"
if not (FIRMWARE / "protocol.c").is_file() or not (FIRMWARE / "tools/bringup.py").is_file():
    raise unittest.SkipTest("the firmware source and bringup tools are only in the repository")

from hypothesis import given, settings, strategies as st  # noqa: E402

sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "tools"))
sys.path.insert(0, str(FIRMWARE / "tools"))

import params  # noqa: E402
import wheel_test  # noqa: E402
import wheels  # noqa: E402
from bringup import P_REPLY  # noqa: E402

CC = shutil.which("gcc") or shutil.which("cc")
REPLY = 64  # PROTOCOL_MAX_REPLY
P = params.load()


class Message(ctypes.Structure):
    """protocol.h's message, field for field."""
    _fields_ = [("kind", ctypes.c_int), ("v_mps", ctypes.c_float), ("w_radps", ctypes.c_float),
                ("max_speed_mps", ctypes.c_float), ("name", ctypes.c_char * 16), ("value", ctypes.c_float)]


# protocol.h's msg_kind, in order
KINDS = ["DRIVE", "STOP", "ODOM", "POSE", "RESET", "MAX_SPEED", "ENCODERS", "BOOTLOADER", "BOOTLOADER_FORCE",
         "VERSION", "DIAG", "PARAM_SET", "PARAM_GET", "PARAM_BAD"]


def build_library(out):
    subprocess.run([CC, "-std=c99", "-O2", "-shared", "-fPIC", "-o", str(out),
                    str(FIRMWARE / "protocol.c"), "-lm"], check=True)
    lib = ctypes.CDLL(str(out))
    if os.name == "nt":
        from _ctypes import FreeLibrary

        # Windows locks a DLL while loaded. Module cleanups run in reverse registration order.
        unittest.addModuleCleanup(FreeLibrary, lib._handle)
    f, i32, u32, buf = ctypes.c_float, ctypes.c_int32, ctypes.c_uint32, ctypes.c_char_p
    lib.format_odom.argtypes = [buf, f, f, f]
    lib.format_pose.argtypes = [buf, f, f, f, u32]
    lib.format_encoders.argtypes = [buf, i32, i32, f, f, ctypes.c_uint]
    lib.format_param.argtypes = [buf, buf, f]
    lib.format_diag.argtypes = [buf, ctypes.POINTER(f), ctypes.POINTER(f), ctypes.POINTER(f)]
    lib.parse_message.argtypes = [buf, ctypes.c_int, ctypes.POINTER(Message)]
    return lib


LIB = None


def setUpModule():
    global LIB
    if CC:
        folder = tempfile.TemporaryDirectory(prefix="firmware-link-")
        unittest.addModuleCleanup(folder.cleanup)
        try:
            LIB = build_library(Path(folder.name) / "libprotocol.so")
        except BaseException:
            unittest.doModuleCleanups()
            raise


def tearDownModule():
    global LIB
    LIB = None
    unittest.doModuleCleanups()  # pytest calls this hook without running unittest's module cleanups

# Any float32 the firmware could hold, the odd ones included.
F32 = st.one_of(st.floats(width=32), st.sampled_from([math.nan, math.inf, -math.inf, 0.0, -0.0, 1e-45, 3.4e38]))
I32 = st.integers(-2 ** 31, 2 ** 31 - 1)


def f32(x):
    """x as the float32 the C code receives."""
    return ctypes.c_float(x).value


def call(fn, *args):
    out = ctypes.create_string_buffer(REPLY + 16)  # room past the end, so an overrun shows instead of crashing
    n = fn(out, *args)
    raw = out.raw
    text = raw[:raw.index(b"\0")].decode("ascii")
    return n, text, raw


def held(x, scale, limit):
    """protocol.c's scaled(): x * scale rounded half away from zero, held within +-limit, NaN as 0."""
    s = f32(f32(x) * scale)
    if math.isnan(s):
        return 0
    if s > limit:
        return limit
    if s < -limit:
        return -limit
    return int(math.copysign(math.floor(abs(s) + 0.5), s))


def c_remainder(a, b):
    """C's %, which truncates toward zero (Python's % floors)."""
    return int(math.fmod(a, b))


@unittest.skipIf(CC is None, "no C compiler to build protocol.c")
class FirmwareToPi(unittest.TestCase):
    def fits(self, n, text, raw):
        self.assertEqual(n, len(text), "the length returned is the length written")
        self.assertLess(n, REPLY, "a reply fits the 64-byte buffer: %r" % text)
        self.assertEqual(raw[REPLY:], b"\0" * 16, "nothing written past the buffer")

    @settings(max_examples=2000, deadline=None)
    @given(F32, F32, F32)
    def test_every_odometry_reply_is_read_back_by_the_pi(self, x, y, th):
        n, text, raw = call(LIB.format_odom, x, y, th)
        self.fits(n, text, raw)
        got = wheels.parse_odom(text)
        for sent, read in zip((x, y, th), got):
            self.assertEqual(round(read * 100), held(sent, 100.0, 99999), "%r -> %r" % (sent, text))

    @settings(max_examples=2000, deadline=None)
    @given(I32, I32, F32, F32, st.integers(0, 2 ** 32 - 1))
    def test_every_encoder_reply_is_read_back_by_the_pi(self, left, right, pwm_l, pwm_r, flags):
        n, text, raw = call(LIB.format_encoders, left, right, pwm_l, pwm_r, flags)
        self.fits(n, text, raw)
        got = wheels.parse_status(text)
        self.assertEqual(got["left"], c_remainder(left, 10 ** 7))
        self.assertEqual(got["right"], c_remainder(right, 10 ** 7))
        self.assertEqual(got["pwm"], [held(pwm_l, 1.0, 100), held(pwm_r, 1.0, 100)])
        self.assertEqual(got["flags"], flags & 0xFF)
        wheel_test.parse_e(text)  # the wheel test tool reads it too

    @settings(max_examples=1000, deadline=None)
    @given(F32, F32, F32, st.integers(0, 2 ** 32 - 1))
    def test_every_pose_reply_matches_the_bringup_tools_pattern(self, x, y, th, t):
        n, text, raw = call(LIB.format_pose, x, y, th, t)
        self.fits(n, text, raw)
        self.assertRegex(text, P_REPLY)
        self.assertEqual(int(text.split("t:")[1][:-1]), t)

    @settings(max_examples=1000, deadline=None)
    @given(st.lists(F32, min_size=6, max_size=6))
    def test_every_diagnostic_reply_is_read_back_by_the_wheel_test(self, v):
        pair = ctypes.c_float * 2
        n, text, raw = call(LIB.format_diag, pair(*v[0:2]), pair(*v[2:4]), pair(*v[4:6]))
        self.fits(n, text, raw)
        got = wheel_test.parse_d(text)
        self.assertEqual(got["target"], [held(v[0], 1000.0, 9999), held(v[1], 1000.0, 9999)])
        self.assertEqual(got["pwm"], [held(v[4], 1.0, 100), held(v[5], 1.0, 100)])

    @settings(max_examples=1000, deadline=None)
    @given(st.from_regex(r"[a-z0-9_]{1,15}", fullmatch=True), st.floats(-6000, 6000, width=32))
    def test_every_parameter_reply_fits_and_says_its_value(self, name, value):
        # the firmware only formats a bounded parameter (params.c: every bound is within +-6000)
        n, text, raw = call(LIB.format_param, name.encode(), value)
        self.fits(n, text, raw)
        m = re.fullmatch(r"K([a-z0-9_]+)=([+-]\d+\.\d{6})#", text)
        self.assertIsNotNone(m, text)
        self.assertEqual(m.group(1), name)
        self.assertAlmostEqual(float(m.group(2)), value, delta=max(1e-6, abs(value) * 1e-6))


def parse(text):
    """The firmware's parse_message on text (no '#'): None if refused, else (kind, message)."""
    data = text.encode("latin-1") if isinstance(text, str) else text
    m = Message()
    if not LIB.parse_message(data, len(data), ctypes.byref(m)):
        return None
    return KINDS[m.kind], m


@unittest.skipIf(CC is None, "no C compiler to build protocol.c")
class PiToFirmware(unittest.TestCase):
    @settings(max_examples=2000, deadline=None)
    @given(st.floats(0, 5), st.floats(-5, 5))
    def test_every_forward_packet_parses_as_the_same_speeds(self, v, w):
        data = wheels.packet(v, w, P)
        got = parse(data[:-1])
        self.assertTrue(data.endswith(b"#"))
        if data == b"S#":
            self.assertEqual(got[0], "STOP")
            return
        kind, m = got
        self.assertEqual(kind, "DRIVE")
        self.assertAlmostEqual(m.v_mps, int(data[1:4]) / 100, places=6)
        self.assertAlmostEqual(m.w_radps, int(data[5:9]) / 100, places=6)
        self.assertGreaterEqual(m.v_mps, 0.0)
        self.assertLessEqual(m.v_mps, P["max_speed"] * (P["linear_cmd_scale"] or 1.0) + 1e-6)
        self.assertLessEqual(abs(m.w_radps), P["max_turn_rate"] * P["angular_cmd_scale"] + 1e-6)

    @settings(max_examples=1000, deadline=None)
    @given(st.floats(0.0, wheels.REVERSE_MAX, exclude_min=True), st.floats(-5, 5))
    def test_every_backward_packet_parses_as_backward(self, speed, w):
        data = wheels.reverse_packet(speed, w, P)
        kind, m = parse(data[:-1])
        if data == b"S#":
            self.assertEqual(kind, "STOP")
            return
        self.assertEqual(kind, "DRIVE")
        self.assertLessEqual(m.v_mps, 0.0)
        self.assertGreaterEqual(m.v_mps, -wheels.REVERSE_MAX - 1e-6)


# protocol.h's grammar, written again as regular expressions: the firmware must accept exactly these.
# [0-9], not \d: Python's \d also matches other scripts' digits.
GRAMMAR = [
    ("DRIVE", re.compile(r"[FB][0-9]{3}\|[+-][0-9]{3}")),
    ("MAX_SPEED", re.compile(r"M[0-9]{3}")),
    ("STOP", re.compile(r"S")), ("ODOM", re.compile(r"O")), ("RESET", re.compile(r"R")),
    ("ENCODERS", re.compile(r"E")), ("POSE", re.compile(r"P")), ("BOOTLOADER", re.compile(r"U")),
    ("VERSION", re.compile(r"V")), ("DIAG", re.compile(r"D")), ("BOOTLOADER_FORCE", re.compile(r"Uforce")),
    ("PARAM_GET", re.compile(r"K[a-z0-9_]{1,15}\?")),
    # a value: optional sign, digits with at most one '.', at least 1 and at most 9 digits
    ("PARAM_SET", re.compile(r"K[a-z0-9_]{1,15}=[+-]?(?=[0-9.]*[0-9])(?!(?:[0-9.]*[0-9]){10})[0-9]*\.?[0-9]*")),
]


def expected_kind(text):
    for kind, pattern in GRAMMAR:
        if pattern.fullmatch(text):
            return kind
    if text.startswith("K"):
        return "PARAM_BAD"  # any other K message gets K!syntax#, so the Pi always hears back
    return None


ALPHABET = "FBMSOREPUVDKfo rce0123456789|+-.?=_abz#\x00\x80"
BYTE = st.characters(min_codepoint=0, max_codepoint=255)  # what one byte on the serial line can be


def near(pattern):
    """Texts close to a valid message, made only of single bytes."""
    return st.from_regex(pattern, fullmatch=True, alphabet=BYTE)


NEAR_VALID = st.one_of(
    near(r"[FB][0-9]{3}\|[+-][0-9]{3}.?"),
    near(r"M[0-9]{2,4}"),
    near(r"K[a-z0-9_A]{0,17}(\?|=[+-]?[0-9.]{0,12})?.?"),
    near(r"Uforc?e?.?"),
    st.text(alphabet=ALPHABET, max_size=34),
)


@unittest.skipIf(CC is None, "no C compiler to build protocol.c")
class Grammar(unittest.TestCase):
    @settings(max_examples=3000, deadline=None)
    @given(NEAR_VALID)
    def test_the_firmware_accepts_exactly_the_documented_messages(self, text):
        data = text.encode("latin-1")
        got = parse(data)
        want = expected_kind(text)
        self.assertEqual(got[0] if got else None, want, "%r" % text)
        if want == "DRIVE":
            sign = -1 if text[0] == "B" else 1
            self.assertAlmostEqual(got[1].v_mps, sign * int(text[1:4]) / 100, places=5)
        if want == "PARAM_SET":
            self.assertTrue(math.isfinite(got[1].value) and abs(got[1].value) < 1e9)


if __name__ == "__main__":
    unittest.main()
