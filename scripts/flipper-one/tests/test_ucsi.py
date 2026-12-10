"""UCSI from the host's side: an OPM on I2C1 (f1emu.Ucsi) against the PD stack
and the FUSB302 model.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

Needs a firmware with the UCSI PD stack exposed on the I2C slave (VERSION
reads non-zero); skipped otherwise. One emulator serves the class; every test
starts from nothing plugged, connector changes acknowledged.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, Ucsi  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")

CONNECT_CHANGE = 1 << 14


def pdo_mv_ma(pdo):
    return ((pdo >> 10) & 0x3FF) * 50, (pdo & 0x3FF) * 10


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class UcsiTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_I2C1_MASTER": "live", "M33MU_FUSB302_LOG": "fusb302.log"}).start()
        Device(cls.emu).boot()
        cls.opm = Ucsi(cls.emu)
        if cls.opm.version() == 0:
            cls.emu.close()
            raise unittest.SkipTest("the firmware exposes no UCSI")
        cls.opm.reset()
        cls.opm.set_notifications(0xFFFF)

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def set(self, name, value):
        self.emu.dev_set("pio", 0x22, name, value)

    def status(self):
        """GET_CONNECTOR_STATUS of connector 1, the change acknowledged."""
        st = self.opm.connector_status(1)
        self.opm.ack(connector_change=True)
        return st

    def setUp(self):
        self.set("partner", "none")
        for name, value in (("flip", 0), ("rp", "default"), ("pd", 1), ("pdos", "5000:3000,9000:3000"),
                            ("req", 1), ("fault", "clear")):
            self.set(name, value)
        self.emu.run(0.7)
        self.status()

    def plug(self, partner, seconds=1.5, **settings):
        for name, value in settings.items():
            self.set(name, value)
        self.set("partner", partner)
        self.emu.run(seconds)
        self.assertEqual(self.opm.wait_connector_change(), 1)
        return self.status()

    def fusb_log(self):
        return self.emu.log("fusb302.log")

    def test_a_connect_raises_the_alert(self):
        self.opm.alert()  # cleared by the read
        self.set("partner", "src")
        self.emu.run(1.5)
        self.assertTrue(self.opm.alert())
        self.assertFalse(self.opm.alert())
        self.assertEqual(self.opm.wait_connector_change(), 1)
        self.status()

    def test_version_and_capability(self):
        self.assertEqual(self.opm.version(), 0x0300)
        cap = self.opm.capability()
        self.assertFalse(cap.error)
        self.assertEqual(len(cap.data), 16)
        self.assertEqual(cap.data[4], 1)  # bNumConnectors

    def test_attach_as_sink(self):
        st = self.plug("src")
        self.assertTrue(st["change"] & CONNECT_CHANGE)
        self.assertTrue(st["connected"])
        self.assertFalse(st["provider"])
        self.assertEqual(st["power_op_mode"], "PD")
        self.assertEqual(st["partner_type"], "DFP")
        self.assertEqual(st["rdo"] >> 28 & 7, 2)  # the 9 V PDO
        self.assertTrue(st["sink_path"])

    def test_partner_source_pdos(self):
        self.plug("src", pdos="5000:3000,9000:2000,15000:1500")
        pdos = [p for p in self.opm.pdos(1, partner=True, source=True) if p]
        self.assertEqual([pdo_mv_ma(p) for p in pdos], [(5000, 3000), (9000, 2000), (15000, 1500)])

    def test_attach_as_source(self):
        st = self.plug("snk")
        self.assertTrue(st["connected"])
        self.assertTrue(st["provider"])
        self.assertEqual(st["power_op_mode"], "PD")
        self.assertEqual(st["partner_type"], "UFP")

    @unittest.expectedFailure
    def test_type_c_only_source(self):
        # the firmware takes 3 A from Rp ("sink limit: 3000 mA (type-c only)")
        # but GET_CONNECTOR_STATUS only knows PD and USB default
        # (handle_get_connector_status in lib/usb/src/ucsi_ppm_cmd.c)
        st = self.plug("src", seconds=2.0, pd=0, rp="3.0")
        self.assertEqual(st["power_op_mode"], "Type-C 3A")

    def test_detach(self):
        self.plug("src")
        self.set("partner", "none")
        self.emu.run(0.5)
        self.assertEqual(self.opm.wait_connector_change(), 1)
        st = self.status()
        self.assertTrue(st["change"] & CONNECT_CHANGE)
        self.assertFalse(st["connected"])

    def test_set_pdr_swaps_to_source(self):
        self.plug("src")
        mark = len(self.fusb_log())
        self.assertFalse(self.opm.set_pdr(1, to_source=True).error)
        self.emu.run(1.5)
        st = self.status()
        self.assertTrue(st["provider"])
        self.assertTrue(st["connected"])
        self.assertIn("PARTNER PD now a sink", self.fusb_log()[mark:])

    def test_set_uor_swaps_to_dfp(self):
        self.plug("src")
        mark = len(self.fusb_log())
        self.assertFalse(self.opm.set_uor(1, to_dfp=True).error)
        self.emu.run(0.5)
        self.assertEqual(self.status()["partner_type"], "UFP")
        self.assertIn("DR_Swap done: now UFP", self.fusb_log()[mark:])

    def test_wait_to_a_request_is_asked_again(self):
        # the source puts a renegotiation off with Wait: the contract stands
        # and the same Request goes out again after tSinkRequest
        self.plug("src", seconds=1.5)
        self.set("fault", "rx:Request:wait:1")
        fmark = len(self.fusb_log())
        self.assertFalse(self.opm.set_power_level(1, sink_ma=1000).error)
        self.emu.run(0.4)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("fault: Request answered with Wait", fusb)
        self.assertEqual(fusb.count("PD ->   SOP Request"), 2)
        self.assertEqual(fusb.count("PARTNER PD -> Accept"), 1)
        st = self.status()
        self.assertEqual(st["power_op_mode"], "PD")
        self.assertEqual((st["rdo"] >> 10) & 0x3FF, 100)  # 1000 mA

    def test_connector_reset(self):
        # Hard Reset type: Type-C ErrorRecovery, the partner sees a detach
        self.plug("src")
        mark = len(self.fusb_log())
        self.assertFalse(self.opm.connector_reset(1).error)
        self.emu.run(2.5)
        self.assertIn("PARTNER idle (Rd gone)", self.fusb_log()[mark:])
        st = self.status()
        self.assertTrue(st["connected"])
        self.assertEqual(st["power_op_mode"], "PD")


if __name__ == "__main__":
    unittest.main()
