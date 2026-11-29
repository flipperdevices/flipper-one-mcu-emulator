"""The upper USB ports: the HD3SS3220 on the VCC5V0_DEVICE rail and the two
power switches, driven through the firmware's CLI (`expander_ext`, `i2c read`).

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

One emulator serves the class; every test starts with the rail and the
switches off and nothing plugged into the upper Type-C.
"""

import os
import re
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")

# expander_ext outputs
TYPE_A_EN, RAIL, NMUX_EN = 2, 3, 8


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class UpperPortsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_HD3SS3220_LOG": "upports.log"}).start()
        cls.dev = Device(cls.emu)
        cls.dev.boot()
        cls.boot_rtt = codec.clean(cls.emu.log().encode())
        cls.boot_log = cls.emu.log("upports.log")

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def ext(self, output, value):
        self.assertIn("Setting expander GPIO out", self.dev.cli(f"expander_ext {output} {value}"))

    def set(self, name, value):
        self.emu.dev_set("pio", 0x47, name, value)

    def reg(self, address):
        """A HD3SS3220 register read by the firmware; None if the read failed."""
        out = self.dev.cli(f"i2c read main 47 {address:02x} 1")
        m = re.search(r"register 0x[0-9A-Fa-f]+: ([0-9A-Fa-f]{2})", out)
        return int(m.group(1), 16) if m else None

    def log(self):
        return self.emu.log("upports.log")[self.mark:]

    def setUp(self):
        self.set("attach", "none")
        for name in ("flip", "active_cable", "usba_fault", "typec_fault"):
            self.set(name, 0)
        self.set("current", "default")
        self.ext(TYPE_A_EN, 0)
        self.ext(NMUX_EN, 1)
        self.ext(RAIL, 0)
        self.emu.run(0.05)
        self.mark = len(self.emu.log("upports.log"))

    def plug(self, partner, seconds=0.3, **settings):
        for name, value in settings.items():
            self.set(name, value)
        self.set("attach", partner)
        self.emu.run(seconds)

    def test_boot_probe_sees_the_mux_only_with_its_rail(self):
        rail_up = "VCC5V0_DEVICE on" in self.boot_log
        self.assertEqual("HD3SS3220 device ready" in self.boot_rtt, rail_up)
        self.assertEqual("HD3SS3220 device not ready" in self.boot_rtt, not rail_up)

    def test_the_mux_answers_only_with_the_rail(self):
        self.assertIsNone(self.reg(0x00))
        self.ext(RAIL, 1)
        out = self.dev.cli("i2c read main 47 00 8")
        self.assertIn("32 32 33 42 53 55 54 00", out)
        self.assertEqual(self.reg(0xA0), 0x02)

    def test_a_device_makes_it_dfp_and_turns_the_switch_on(self):
        self.ext(RAIL, 1)
        self.ext(NMUX_EN, 0)
        self.plug("snk")
        self.assertEqual(self.reg(0x09), 0x70)  # Attached.SRC, CC1, interrupt
        self.assertIn("INT_N     low", self.log())
        self.assertIn("TYPE-C SW on", self.log())
        self.assertIn("TYPE-C SW PG high", self.log())

    def test_the_type_c_switch_needs_mux_en(self):
        self.ext(RAIL, 1)
        self.plug("snk")
        self.assertEqual(self.reg(0x09) & 0xC0, 0x40)
        self.assertNotIn("TYPE-C SW on", self.log())
        self.ext(NMUX_EN, 0)
        self.emu.run(0.01)
        self.assertIn("TYPE-C SW on", self.log())

    def test_a_host_makes_it_ufp(self):
        self.ext(RAIL, 1)
        self.plug("src", current="3.0", flip=1)
        self.assertEqual(self.reg(0x08) & 0x30, 0x30)  # CURRENT_MODE_DETECT high
        self.assertEqual(self.reg(0x09), 0x90)  # Attached.SNK, CC2, interrupt
        self.assertNotIn("TYPE-C SW on", self.log())

    def test_the_interrupt_clears_on_a_write_of_one(self):
        self.ext(RAIL, 1)
        self.plug("snk")
        self.assertIn("Written", self.dev.cli("i2c write main 47 09 10"))
        self.assertEqual(self.reg(0x09) & 0x10, 0)
        self.assertIn("INT_N     released", self.log())

    def test_the_rail_going_off_resets_the_mux(self):
        self.ext(RAIL, 1)
        self.plug("snk")
        self.ext(RAIL, 0)
        self.assertIsNone(self.reg(0x09))
        self.ext(RAIL, 1)
        self.assertEqual(self.reg(0x09), 0x00)  # not attached yet: the debounce again
        self.emu.run(0.3)
        self.assertEqual(self.reg(0x09) & 0xC0, 0x40)

    def test_the_usb_a_switch_follows_its_enable(self):
        self.ext(TYPE_A_EN, 1)
        self.emu.run(0.01)
        self.assertNotIn("USB-A SW  on", self.log())  # no rail, no switch
        self.ext(RAIL, 1)
        self.emu.run(0.01)
        self.assertIn("USB-A SW  on", self.log())
        self.set("usba_fault", 1)
        self.assertIn("USB-A SW  off (fault)", self.log())
        self.assertTrue(self.log().rstrip().endswith("USB-A SW  PG low"))

    def test_power_good_reads_high_without_the_rail(self):
        # PG is pulled up to VCC3V3_CONTROL: an unpowered switch reads as good
        out = self.dev.cli("i2c read main 20 00 1")  # the Main Expander's input port 0
        m = re.search(r"register 0x00: ([0-9A-Fa-f]{2})", out)
        self.assertIsNotNone(m, out)
        self.assertEqual(int(m.group(1), 16) & 0x60, 0x60)
        self.ext(RAIL, 1)
        self.emu.run(0.01)
        out = self.dev.cli("i2c read main 20 00 1")
        self.assertEqual(int(re.search(r"register 0x00: ([0-9A-Fa-f]{2})", out).group(1), 16) & 0x60, 0)


if __name__ == "__main__":
    unittest.main()
