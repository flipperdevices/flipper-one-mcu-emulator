"""The IQS7211E trackpad on the control bus (I2C0 0x56, RDY on GPIO9): the
firmware's init up to event mode and the touches it reports (`input dump`).

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

One emulator serves the class.
"""

import os
import re
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")

INIT = ("SYS      ACK_RESET", "SYS      TP_RE_ATI", "ATI      done", "CONFIG   event mode")


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class TrackpadTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_IQS7211E_LOG": "iqs7211e.log"}).start()
        cls.dev = Device(cls.emu)
        cls.dev.boot()
        cls.boot_rtt = codec.clean(cls.emu.log().encode())
        cls.boot_log = cls.emu.log("iqs7211e.log")

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def set(self, name, value="1"):
        self.emu.dev_set("i2c0", 0x56, name, value)

    def log(self):
        return self.emu.log("iqs7211e.log")[self.mark:]

    def setUp(self):
        self.set("release")
        self.emu.read_until_quiet(0.5, quiet=0.2)
        self.mark = len(self.emu.log("iqs7211e.log"))

    def dump(self, *inputs):
        """`input dump` while the inputs are set one by one; its touch lines."""
        self.emu.write(b"input dump\r")
        out = self.emu.read_until_quiet(0.5, quiet=0.2)
        for name, value in inputs:
            self.set(name, value)
            out += self.emu.read_until_quiet(0.5, quiet=0.2)
        self.emu.write(b"\x03")
        out += self.emu.read_until(codec.at_prompt, 2.0)
        return re.findall(r"touch: (\w+) x=(\d+) y=(\d+)", codec.clean(out))

    def assert_init(self, log):
        at = 0
        for step in INIT:
            found = log.find(step, at)
            self.assertGreaterEqual(found, 0, f"no '{step}' after the reset:\n{log}")
            at = found

    def test_boot_reaches_event_mode(self):
        self.assertIn("IQS7211E device ready at address 0x56", self.boot_rtt)
        self.assertNotRegex(self.boot_rtt, r"\[E\]\[(Iqs7211e|InputTouch)\]")
        self.assert_init(self.boot_log)
        self.assertNotIn("timed out", self.boot_log)

    def test_touch_move_release(self):
        events = self.dump(("touch", "100,200"), ("touch", "120,210"), ("release", "1"))
        self.assertEqual([e[0] for e in events], ["Start", "Move", "End"])
        self.assertEqual(events[0][1:], ("100", "200"))
        self.assertEqual(events[1][1:], ("120", "210"))
        self.assertNotIn("timed out", self.log())

    def test_resolution_clamps(self):
        # the X/Y resolution the firmware writes in its settings bound the fingers
        events = self.dump(("touch", "60000,60000"), ("release", "1"))
        self.assertEqual(events[0][0], "Start")
        self.assertLess(int(events[0][1]), 60000)
        self.assertLess(int(events[0][2]), 60000)

    def test_chip_reset_is_initialised_again(self):
        self.set("reset")
        self.emu.read_until_quiet(1.0, quiet=0.3)
        log = self.log()
        self.assertIn("RESET    external", log)
        self.assert_init(log.split("RESET    external", 1)[1])
        events = self.dump(("touch", "10,20"), ("release", "1"))
        self.assertEqual([e[0] for e in events], ["Start", "End"])


if __name__ == "__main__":
    unittest.main()
