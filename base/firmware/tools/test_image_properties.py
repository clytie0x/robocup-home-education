"""image.check (on the Pi, before update.py writes anything) and boot_app_valid (stage1, in C, on the
chip before it starts the application) must agree on every image, not just on the few in test_update.py.

If the Pi's check passed an image stage1 then refused, an update would leave the base in the ROM
bootloader, with no wheels until the next flash. boot.c is compiled here as a small library and called
through ctypes, so this is the real C code. For ANY image Hypothesis makes up (sealed, then cut, grown,
with a bad stack pointer or reset vector, with any byte changed), and whatever the flash holds after it:

- image.check passes it  =>  stage1 starts it;
- an image whose file length matches its header is judged the same way by both;
- a sealed image past the application space is named as too big (f535a4b: it was called a length
  mismatch, and people looked for a bad copy);
- any single changed byte of a sealed image is refused.
"""
import ctypes
import os
import shutil
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path

from hypothesis import example, given, settings, strategies as st

import image

FIRMWARE = Path(__file__).resolve().parent.parent
CC = shutil.which("gcc") or shutil.which("cc")


def build_boot(out):
    subprocess.run([CC, "-std=c99", "-O2", "-shared", "-fPIC", "-o", str(out), str(FIRMWARE / "boot.c")], check=True)
    lib = ctypes.CDLL(str(out))
    if os.name == "nt":
        from _ctypes import FreeLibrary

        # Windows locks a DLL while loaded. Module cleanups run in reverse registration order.
        unittest.addModuleCleanup(FreeLibrary, lib._handle)
    lib.boot_app_valid.argtypes = [ctypes.c_char_p, ctypes.c_uint32, ctypes.c_uint32]
    lib.boot_app_valid.restype = ctypes.c_int
    return lib


BOOT = None


def setUpModule():
    global BOOT
    if CC:
        folder = tempfile.TemporaryDirectory(prefix="boot-")
        unittest.addModuleCleanup(folder.cleanup)
        try:
            BOOT = build_boot(Path(folder.name) / "libboot.so")
        except BaseException:
            unittest.doModuleCleanups()
            raise


def tearDownModule():
    global BOOT
    BOOT = None
    unittest.doModuleCleanups()  # pytest calls this hook without running unittest's module cleanups


def stage1_starts(img, after=b""):
    """What stage1 decides with img written at APP_BASE and the rest of the application flash holding
    `after` (repeated) and then erased bytes."""
    flash = bytearray(b"\xff" * image.APP_SPACE)
    flash[:len(img)] = img[:image.APP_SPACE]
    if after:
        tail = (after * (image.APP_SPACE // len(after) + 1))[:image.APP_SPACE - len(img)]
        flash[len(img):] = tail
    return BOOT.boot_app_valid(bytes(flash), image.APP_BASE, image.APP_SPACE) == 1


def raw_app(size, sp=0x20005000, reset=image.APP_BASE + 0x201, body=b""):
    raw = bytearray(size)
    raw[0x200:0x200 + len(body)] = body[:max(0, size - 0x200)]
    struct.pack_into("<II", raw, 0, sp, reset)
    struct.pack_into("<II", raw, image.HEADER_OFFSET, image.APP_MAGIC, 0)
    return bytes(raw)


SIZES = st.one_of(st.integers(0x110, 0x2000), st.integers(image.APP_SPACE - 64, image.APP_SPACE + 64))
SP = st.one_of(st.just(0x20005000), st.sampled_from([0x20000000, 0x20000004, 0x20005004, 0x20004FFE, 0, 0xFFFFFFFF]),
               st.integers(0, 2 ** 32 - 1))
RESET = st.one_of(st.just(image.APP_BASE + 0x201),
                  st.sampled_from([image.APP_BASE + 0x100, image.APP_BASE + 0x101, image.APP_BASE + 0x200, 0]),
                  st.integers(0, 2 ** 32 - 1))


@st.composite
def images(draw):
    """A sealed application, then perhaps damaged the ways a file can be."""
    size = draw(SIZES)
    if size % 4:
        size += 4 - size % 4  # (seal pads anyway)
    sealed = bytearray(image.seal(raw_app(size, draw(SP), draw(RESET), draw(st.binary(max_size=64)))))
    damage = draw(st.sampled_from(["none", "byte", "cut", "grow", "length"]))
    if damage == "byte":
        at = draw(st.integers(0, len(sealed) - 1))
        sealed[at] ^= draw(st.integers(1, 255))
    elif damage == "cut":
        del sealed[draw(st.integers(0, len(sealed) - 1)):]
    elif damage == "grow":
        sealed += draw(st.binary(min_size=1, max_size=16))
    elif damage == "length" and len(sealed) >= image.HEADER_OFFSET + 8:
        struct.pack_into("<I", sealed, image.HEADER_OFFSET + 4, draw(st.integers(0, 2 ** 32 - 1)))
    return bytes(sealed)


@unittest.skipIf(CC is None, "no C compiler to build boot.c")
class PiAndStage1Agree(unittest.TestCase):
    @settings(max_examples=1500, deadline=None)
    @given(images(), st.binary(max_size=8))
    @example(image.seal(raw_app(0x400)), b"")
    def test_what_the_pi_passes_stage1_starts(self, img, after):
        if image.check(img) is None:
            self.assertTrue(stage1_starts(img, after), "the Pi would write an image stage1 refuses")

    @settings(max_examples=1500, deadline=None)
    @given(images(), st.binary(max_size=8))
    def test_an_image_whose_length_matches_its_file_is_judged_the_same(self, img, after):
        if len(img) < image.HEADER_OFFSET + 8:
            return
        length = struct.unpack_from("<I", img, image.HEADER_OFFSET + 4)[0]
        if length + 4 != len(img):
            return  # the file says something else than its header: only the Pi can see that, and refuses
        self.assertEqual(image.check(img) is None, stage1_starts(img, after), image.check(img))


class SealAndCheck(unittest.TestCase):
    # from 0x210 bytes: raw_app's reset vector (+0x201) must lie inside the image, or check refuses it (rightly)
    @settings(max_examples=300, deadline=None)
    @given(st.integers(0x210, image.APP_SPACE + 256).map(lambda n: n + (-n % 4)))
    @example(image.APP_SPACE - 4)
    @example(image.APP_SPACE)
    def test_a_sealed_image_passes_exactly_when_it_fits(self, size):
        sealed = image.seal(raw_app(size))
        problem = image.check(sealed)
        if len(sealed) <= image.APP_SPACE:
            self.assertIsNone(problem)
        else:
            self.assertIn("past the %d-byte application space" % image.APP_SPACE, problem)

    @settings(max_examples=1000, deadline=None)
    @given(st.integers(0x210, 0x1000).map(lambda n: n + (-n % 4)), st.data())
    def test_any_changed_byte_is_refused(self, size, data):
        sealed = bytearray(image.seal(raw_app(size)))
        at = data.draw(st.integers(0, len(sealed) - 1))
        sealed[at] ^= data.draw(st.integers(1, 255))
        self.assertIsNotNone(image.check(bytes(sealed)))


if __name__ == "__main__":
    unittest.main()
