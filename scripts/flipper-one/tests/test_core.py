"""The core and its timers: a TIMER alarm wakes a sleeping core when it is
due, not at the next SysTick or run-for deadline; a lockup during a run is
reported by Emulator.run() and ends with a reset; the random numbers come
from the seed f1emu gives.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v
"""

import os
import re
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, LockupError, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
VTOR = 0xE000ED08


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class CoreTest(unittest.TestCase):
    def setUp(self):
        self.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                            os.path.join(BUILD, "partition_table.uf2"),
                            env={"M33MU_TIMER_TRACE": "1"}).start()
        Device(self.emu).boot()

    def tearDown(self):
        self.emu.close()

    def test_alarms_fire_on_time(self):
        # the firmware's sleeps (pico-sdk alarms) during the boot
        fired = re.findall(r"fired low=0x([0-9a-f]+) target=0x([0-9a-f]+)", self.emu.log("m33mu.log"))
        self.assertTrue(fired, "no TIMER alarm fired during the boot")
        self.assertEqual([int(low, 16) - int(target, 16) for low, target in fired], [0] * len(fired))

    def test_random_numbers_from_the_seed(self):
        self.assertIn("[RNG] host seed 0x00000001 (from --rng-seed)", self.emu.log("m33mu.log"))

    def test_lockup_is_reported(self):
        self.assertEqual(self.emu.lockup()["count"], 0)
        # exceptions vector through an unmapped table: the next one locks the core up
        self.assertEqual(self.emu.gdb.packet(f"M{VTOR:x},4:{struct.pack('<I', 0xF0000000).hex()}"), "OK")
        with self.assertRaises(LockupError):
            self.emu.run(0.1)
        self.assertEqual(self.emu.lockup()["locked"], True)
        self.emu.run(0.1)  # still locked up, no new lockup: nothing raised
        self.emu.gdb.must("reset")
        self.emu.read_until(codec.at_prompt, 5.0)
        self.assertEqual((self.emu.lockup()["locked"], self.emu.lockup()["count"]), (False, 1))


if __name__ == "__main__":
    unittest.main()
