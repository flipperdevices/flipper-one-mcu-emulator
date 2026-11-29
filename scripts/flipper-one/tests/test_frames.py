"""Display frames from the host: the host model sends what the Linux
flipper-one-display driver sends (144 rows of 258 bytes, SPI mode 3), the
firmware receives them with pio_get_frame and the CPU app shows them; the
panel capture (M33MU_JD9853_FRAME) is compared byte by byte.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

The firmware lays byte i of a frame on panel column (i + 1) mod 258 of the
row (pio_get_frame's +1: the 256 pixels sit between the two padding bytes
the panel's RGB-triplet controller needs).  One emulator serves the class.
"""

import os
import re
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
W, H = 258, 144
SIZE = W * H


def pattern(name):
    """The bytes the host model sends for a pattern (rp2350_host.c)."""
    if name == "index":
        return bytes(i & 0xFF for i in range(SIZE))
    if name == "gradient":
        return bytes((i % W) if i % W < 256 else 0 for i in range(SIZE))
    if name == "checker":
        return bytes(0 if i % W >= 256 else (0xFF if ((i % W) // 8 + (i // W) // 8) & 1 else 0) for i in range(SIZE))
    if name.startswith("fill:"):
        return bytes([int(name[5:], 0)]) * SIZE
    raise ValueError(name)


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class FramesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_HOST": "1", "M33MU_HOST_LOG": "host.log", "M33MU_I2C1_MASTER": "live",
                                "M33MU_JD9853_FRAME": "panel.pgm"}).start()
        dev = Device(cls.emu)
        dev.boot()
        dev.cli("desktop stop_app")  # self check holds the desktop after boot
        cls.emu.run(0.3)
        dev.cli("desktop start_app cpu_app_start")
        cls.emu.run(5.0)
        rtt = codec.clean(cls.emu.log().encode())
        cls.has_host = bool(re.search(r"\[Host\] Host state: 2", rtt))

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def setUp(self):
        if not self.has_host:
            self.skipTest("the host did not come up (a firmware without the host service?)")
        self.emu.host("frame_len", 0)
        self.emu.host("spi_hz", 33000000)

    def panel(self):
        with open(os.path.join(self.emu.workdir, "panel.pgm"), "rb") as f:
            return f.read()[-SIZE:]

    def send(self, name, hz=33000000):
        self.emu.host("spi_hz", hz)
        self.emu.host("frame", name)
        self.emu.run(SIZE * 8 / hz + 0.1)

    def assert_shown(self, name):
        sent, shown = pattern(name), self.panel()
        wrong = [j for j in range(1, SIZE) if shown[j] != sent[j - 1]]
        self.assertEqual(wrong[:5], [], f"{name}: {len(wrong)} bytes off the +1 layout")

    def test_layout(self):
        self.send("index")
        self.assert_shown("index")

    def test_consecutive_frames_keep_the_layout(self):
        for name in ("gradient", "checker", "index", "gradient"):
            with self.subTest(frame=name):
                self.send(name)
                self.assert_shown(name)

    def test_a_short_frame_is_dropped(self):
        self.send("gradient")
        self.emu.host("frame_len", SIZE - 1)
        self.send("fill:0x33")
        self.assert_shown("gradient")

    def test_a_long_frame_is_cut(self):
        self.emu.host("frame_len", SIZE + 1)
        self.send("fill:0x44")
        self.assertEqual(set(self.panel()[1:]), {0x44})

    def test_slow_clock(self):
        self.send("checker", hz=4000000)
        self.assert_shown("checker")

    def test_the_pio_clock_limit(self):
        # pio_get_frame's loop takes 4 PIO cycles per bit at clkdiv 1: 37.5 MHz
        # at 150 MHz; the device tree asks for 33 MHz
        self.send("index")
        self.send("fill:0x22", hz=37000000)
        self.assertEqual(self.panel()[100], 0x22)
        self.send("fill:0x23", hz=38000000)
        self.assertEqual(self.panel()[100], 0x22, "a frame too fast for the PIO is dropped")


if __name__ == "__main__":
    unittest.main()
