"""The firmware's PIO I2C master (the main bus) as the CLI drives it
(`i2c write main ...`): a byte the device refuses must fail the write.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_pio_i2c.py -v

The FUSB302 model refuses the data bytes written to one register
(`nack_write <reg>:<n>`) and stores none of them. Its MASK register (0x0A) is
the target: the PD stack writes it only when it configures the chip.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
FUSB = ("pio", 0x22)


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class PioI2cTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2")).start()
        cls.dev = Device(cls.emu)
        cls.dev.boot()

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def setUp(self):
        self.addCleanup(self.emu.dev_set, *FUSB, "nack_write", "0:0")

    def test_a_refused_byte_before_the_last_fails_the_write(self):
        self.emu.dev_set(*FUSB, "nack_write", "0x0a:1")
        out = self.dev.cli("i2c write main 22 0a 0000")
        self.assertIn("Failed", out)
        self.assertNotIn("Written", out)

    def test_a_refused_last_byte_fails_the_write(self):
        # the write's last byte carries the Final flag, and the PIO program
        # ignores a NAK on a Final byte: the refusal reads as success
        self.emu.dev_set(*FUSB, "nack_write", "0x0a:1")
        out = self.dev.cli("i2c write main 22 0a 00")
        self.assertIn("Failed", out)
        self.assertNotIn("Written", out)

    def test_a_scan_goes_on_after_an_absent_address(self):
        # one bus hold for the whole scan: after the first address nobody
        # answers the state machine must take the next probe, not time out
        out = self.dev.cli("i2c search main", timeout=5.0)
        self.assertIn("20 | @", out)
        self.assertIn("@", out.split("60 |")[1])


if __name__ == "__main__":
    unittest.main()
