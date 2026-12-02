"""The status LEDs: three WS2812 chains on GPIO29-31 behind the LED boost
(GPIO11) and their load switches (Control Expander P1_7..P1_5), driven
through the firmware's `led` CLI and by the host CPU over I2C1.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

One emulator serves the class; every test starts with all LEDs off.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")

# `led <type> <color>` numbers (led_cli.c)
NET, BATTERY_OUTLINE, USB_WATT2, ALL_OFF = 0, 5, 12, 16
RED, GREEN, BLUE = 0, 1, 2

HOST = 0x69               # the MCU as an I2C1 slave
LED_LINK1 = 0x0310        # I2C_LED_LINK1_COLOR_REG_ADDRESS, RGB565


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class StatusLedsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_WS2812_LOG": "ws2812.log", "M33MU_I2C1_MASTER": "live"}).start()
        cls.dev = Device(cls.emu)
        cls.dev.boot()

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def led(self, kind, color):
        self.assertEqual(self.dev.cli(f"led {kind} {color}"), "")
        self.emu.read_until_quiet(0.3, quiet=0.1)

    def log(self):
        return self.emu.log("ws2812.log")[self.mark:]

    def setUp(self):
        self.led(ALL_OFF, RED)
        self.mark = len(self.emu.log("ws2812.log"))

    def test_boot_leaves_them_off(self):
        for powered, leds in self.emu.leds():
            self.assertFalse(powered)
            self.assertEqual(set(leds), {0})

    def test_one_led_lights_its_chain_only(self):
        self.led(NET, RED)
        (p1, c1), (p2, c2), (p3, c3) = self.emu.leds()
        self.assertTrue(p1)
        self.assertFalse(p2 or p3)
        r, g, b = c1[0] >> 16, (c1[0] >> 8) & 0xff, c1[0] & 0xff
        self.assertGreater(r, 0)
        self.assertEqual((g, b), (0, 0))
        self.assertEqual(c1[1:], [0, 0, 0])
        self.assertIn("LATCH   chain1 96 bits", self.log())
        self.assertNotIn("lost without power", self.log())

    def test_led_positions_in_the_chains(self):
        self.led(USB_WATT2, BLUE)
        self.led(BATTERY_OUTLINE, GREEN)
        _, c3 = self.emu.leds()[2]
        self.assertEqual([c != 0 for c in c3], [False, False, True, False, False, False])
        self.assertEqual(c3[2] & 0xffff00, 0)
        _, c2 = self.emu.leds()[1]
        # the outline is two LEDs
        self.assertEqual([c != 0 for c in c2], [True, True, False, False, False, False])

    def test_all_off_cuts_the_power(self):
        self.led(NET, RED)
        self.led(USB_WATT2, BLUE)
        self.led(ALL_OFF, RED)
        for powered, leds in self.emu.leds():
            self.assertFalse(powered)
            self.assertEqual(set(leds), {0})
        self.assertIn("chain1 off", self.log())
        self.assertIn("chain3 off", self.log())

    def test_host_sets_a_link_led(self):
        red565 = 0xF800
        line = self.emu.i2c1(f"write {HOST:02x} {LED_LINK1 >> 8:02x} {LED_LINK1 & 0xff:02x} "
                             f"{red565 & 0xff:02x} {red565 >> 8:02x}")
        self.assertIn("ok", line.lower())
        self.emu.read_until_quiet(0.3, quiet=0.1)
        powered, c1 = self.emu.leds()[0]
        self.assertTrue(powered)
        self.assertGreater(c1[0] >> 16, 0)
        self.assertEqual(c1[0] & 0xffff, 0)


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class ExpanderResetTest(unittest.TestCase):
    """KEY_LED_EXPANDER_RSTn (GPIO43) is open drain with a pull-up on the
    board: anything pulling it low resets the Control Expander, whose outputs,
    the chains' load switches, go back to inputs.  Its own emulator: the
    firmware does not know its expander lost the settings."""

    def setUp(self):
        self.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                            os.path.join(BUILD, "partition_table.uf2"),
                            env={"M33MU_WS2812_LOG": "ws2812.log"}).start()
        self.dev = Device(self.emu)
        self.dev.boot()

    def tearDown(self):
        self.emu.close()

    def test_reset_line_pulled_low_cuts_the_power(self):
        self.assertEqual(self.dev.cli(f"led {NET} {RED}"), "")
        self.emu.read_until_quiet(0.3, quiet=0.1)
        self.assertTrue(self.emu.leds()[0][0])
        self.emu.gpio(43, 0)
        self.emu.read_until_quiet(0.1, quiet=0.05)
        self.emu.gpio(43, None)
        self.emu.read_until_quiet(0.1, quiet=0.05)
        self.assertFalse(self.emu.leds()[0][0])
        self.assertIn("chain1 off", self.emu.log("ws2812.log"))


if __name__ == "__main__":
    unittest.main()
