"""Type-C tests of the firmware's PD stack against the FUSB302 model.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

They need a firmware with the UCSI PD stack (lib/usb: log tags UcsiTc,
UcsiPe); with an older one they are skipped. One emulator serves the class;
every test starts from nothing plugged.
"""

import os
import re
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class TypeCTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_FUSB302_LOG": "fusb302.log"}).start()
        cls.dev = Device(cls.emu)
        cls.dev.boot()
        if "[UcsiTc]" not in cls.rtt():
            cls.emu.close()
            raise unittest.SkipTest("the firmware has no UCSI PD stack")

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    @classmethod
    def rtt(cls):
        return codec.clean(cls.emu.log().encode())

    def set(self, name, value):
        self.emu.dev_set("pio", 0x22, name, value)

    def setUp(self):
        self.set("partner", "none")
        self.set("flip", 0)
        self.set("emarker", 0)
        self.set("rp", "default")
        self.emu.run(0.5)
        self.mark = len(self.rtt())

    def since(self):
        return self.rtt()[self.mark:]

    def plug(self, partner, seconds=1.0, **settings):
        for name, value in settings.items():
            self.set(name, value)
        self.set("partner", partner)
        self.emu.run(seconds)
        return self.since()

    def test_attach_as_sink_to_a_type_c_source(self):
        log = self.plug("src", rp="1.5")
        self.assertIn("togss settled: cc1, role SNK", log)
        self.assertIn("-> Attached.SNK", log)
        self.assertIn("sink limit: 1500 mA (type-c Rp)", log)

    def test_attach_as_source_to_a_sink(self):
        log = self.plug("snk")
        self.assertIn("togss settled: cc1, role SRC", log)
        self.assertIn("vbus source on", log)
        self.assertIn("-> Attached.SRC", log)

    def test_flipped_cable(self):
        log = self.plug("snk", flip=1)
        self.assertIn("togss settled: cc2, role SRC", log)
        self.assertIn("-> Attached.SRC", log)

    def test_dual_role_partner(self):
        log = self.plug("drp", seconds=1.5)
        self.assertRegex(log, r"-> Attached\.(SRC|SNK)")

    def test_unplug_a_sink(self):
        self.plug("snk")
        self.set("partner", "none")
        self.emu.run(0.5)
        log = self.since()
        self.assertIn("vbus source off", log)
        self.assertRegex(log, r"Attached\.SRC -> Unattached")

    def test_unplug_a_source(self):
        self.plug("src")
        self.set("partner", "none")
        self.emu.run(0.5)
        self.assertRegex(self.since(), r"Attached\.SNK -> Unattached")

    def test_e_marked_cable_alone_does_not_attach(self):
        # Ra on the VCONN pin and nothing else: TOG_RD_ONLY keeps the toggle
        # going (docs/fusb302-model.md, item 18)
        log = self.plug("ra")
        self.assertNotIn("togss settled", log)
        self.assertNotIn("AttachWait", log)

    def test_e_marked_cable_to_a_sink(self):
        log = self.plug("snk", emarker=1, flip=1)
        self.assertIn("togss settled: cc2, role SRC", log)
        self.assertIn("-> Attached.SRC", log)

    def test_type_c_source_without_pd_gets_hard_resets(self):
        # no Source_Capabilities ever comes: the sink's SinkWaitCapTimer runs
        # out and it sends a Hard Reset, which the chip reports as sent
        self.plug("src", seconds=1.5)
        self.assertRegex(self.since(), re.compile(r"hard reset .*SnkWaitForCaps -> PendingHardResetSent", re.S))
        self.assertIn("I_HARDSENT", self.emu.log("fusb302.log"))


if __name__ == "__main__":
    unittest.main()
