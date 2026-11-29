"""Type-C and PD tests of the firmware's PD stack against the FUSB302 model.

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
        self.set("pd", 1)
        self.set("pdos", "5000:3000,9000:3000")
        self.set("req", 1)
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
        self.plug("src", seconds=1.5, pd=0)
        self.assertRegex(self.since(), re.compile(r"hard reset .*SnkWaitForCaps -> PendingHardResetSent", re.S))
        self.assertIn("I_HARDSENT", self.emu.log("fusb302.log"))

    # ---- PD ----

    def fusb_log(self):
        return self.emu.log("fusb302.log")

    def test_contract_as_sink(self):
        log = self.plug("src", seconds=1.5)
        self.assertIn("contract: 9000 mV 3000 mA, we are sink/UFP", log)
        self.assertIn("sink limit: 3000 mA (pd contract)", log)

    def test_contract_as_source(self):
        mark = len(self.fusb_log())
        log = self.plug("snk")
        self.assertIn("contract: 5000 mV 3000 mA, we are source/DFP", log)
        self.assertIn("PARTNER PD contract: 5000 mV", self.fusb_log()[mark:])

    def test_hard_reset_from_the_partner(self):
        # the receiver hangs after a Hard Reset until SW_RESET
        # (docs/fusb302-model.md, item 14): the firmware re-arms the chip
        self.plug("src", seconds=1.5)
        mark, fmark = len(self.rtt()), len(self.fusb_log())
        self.set("send", "Hard_Reset")
        self.emu.run(1.5)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("(I_HARDRST)", fusb)
        self.assertLess(fusb.index("(I_HARDRST)"), fusb.index("SW_RESET"))
        self.assertIn("contract: 9000 mV 3000 mA", self.rtt()[mark:])

    def test_sink_detach_at_rp_3a(self):
        # at Rp 3.0 A a live Rd already reads as BC_LVL 3, so the detach is
        # the comparator's (docs/fusb302-model.md, item 24)
        log = self.plug("snk")
        self.assertIn("source rp -> 3.0A", log)
        self.set("partner", "none")
        self.emu.run(0.5)
        self.assertIn("Attached.SRC -> Unattached (src detach: comp above mdac)", self.since())

    @unittest.expectedFailure
    def test_get_source_cap_extended_is_acknowledged(self):
        # AUTO_CRC does not answer type 0x11 (item 1), the firmware sends
        # GoodCRC itself, but it hears of the frame only through an interrupt:
        # without GCRCSENT only I_CRC_CHK is raised, and the firmware masks it,
        # so the partner retries, gives up and Soft_Resets
        self.plug("src", seconds=1.5)
        mark = len(self.fusb_log())
        self.set("send", "Get_Source_Cap_Extended")
        self.emu.run(0.1)
        self.assertNotIn("no GoodCRC to Get_Source_Cap_Extended", self.fusb_log()[mark:])


if __name__ == "__main__":
    unittest.main()
