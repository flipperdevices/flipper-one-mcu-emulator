"""PWM outputs: the Power LED (GPIO10/24/35) and the display backlight
driver (STI9287CA, EN/PWM on GPIO13), driven through the firmware's `led`
CLI, the host CPU's registers over I2C1 and a touch.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

One emulator serves the class.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")

POWER, ALL_OFF = 4, 16                   # `led <type> <color>`
RED, GREEN, BLUE = 0, 1, 2

HOST = 0x69
BACKLIGHT_LEVEL, BACKLIGHT_TIMEOUT, BACKLIGHT_CONTROL = 0x0350, 0x0352, 0x0354  # i2c_registers_map.h
PING = 1 << 1
FULL_MA = 0.25 / 13


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class PwmTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_PWM_LOG": "pwm.log", "M33MU_I2C1_MASTER": "live"}).start()
        cls.dev = Device(cls.emu)
        cls.dev.boot()
        cls.boot_light = cls.emu.backlight()

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def led(self, kind, color):
        self.assertEqual(self.dev.cli(f"led {kind} {color}"), "")
        self.emu.read_until_quiet(0.3, quiet=0.1)

    def host(self, address, value):
        line = self.emu.i2c1(f"write {HOST:02x} {address >> 8:02x} {address & 0xff:02x} "
                             f"{value & 0xff:02x} {value >> 8:02x}")
        self.assertIn("OK", line)

    def test_power_led_colours(self):
        for color, want in ((RED, (1, 0, 0)), (GREEN, (0, 1, 0)), (BLUE, (0, 0, 1))):
            with self.subTest(color=color):
                self.led(POWER, color)
                rgb = self.emu.power_led()
                self.assertEqual(tuple(int(c > 0) for c in rgb), want, rgb)
        self.led(ALL_OFF, RED)
        self.assertEqual(self.emu.power_led(), (0, 0, 0))

    def test_backlight_on_after_boot(self):
        on, ma, pins = self.boot_light
        self.assertTrue(on)
        self.assertGreater(ma, 0)
        self.assertEqual(pins["backlight_fb"]["mode"], "released")
        self.assertIn("driver on", self.emu.log("pwm.log"))

    def test_level_timeout_and_touch(self):
        self.host(BACKLIGHT_TIMEOUT, 5)          # 0.5 s
        self.host(BACKLIGHT_LEVEL, 128)
        self.host(BACKLIGHT_CONTROL, PING)
        self.emu.run(0.05)
        on, ma, pins = self.emu.backlight()
        self.assertTrue(on)
        self.assertAlmostEqual(ma, FULL_MA * 1000 * pins["backlight_en"]["high"], places=1)
        self.assertAlmostEqual(pins["backlight_en"]["high"], 128 / 257, places=3)
        self.emu.run(1.0)
        self.assertFalse(self.emu.backlight()[0])
        self.assertIn("driver shut down", self.emu.log("pwm.log"))
        self.emu.dev_set("i2c0", 0x56, "touch", "10,10")
        self.emu.run(0.1)
        self.emu.dev_set("i2c0", 0x56, "release", "1")
        self.assertTrue(self.emu.backlight()[0])
        self.host(BACKLIGHT_TIMEOUT, 100)        # back to 10 s


if __name__ == "__main__":
    unittest.main()
