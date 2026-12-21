"""UCSI from the host's side: an OPM on I2C1 (f1emu.Ucsi) against the PD stack
and the FUSB302 model.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests/ucsi -v

Needs a firmware with the UCSI PD stack exposed on the I2C slave (VERSION
reads non-zero); skipped otherwise. One emulator serves the class; every test
starts from nothing plugged, connector changes acknowledged.
"""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))  # f1emu
sys.path.insert(0, os.path.join(HERE, ".."))  # runner, gaps

from f1emu import Device, Emulator, Ucsi, UcsiError  # noqa: E402
from f1emu.ucsi import fixed_pdo  # noqa: E402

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
                           env={"M33MU_I2C1_MASTER": "live", "M33MU_FUSB302_LOG": "fusb302.log",
                                "M33MU_BQ25798_LOG": "bq25798.log"}).start()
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

    def test_cancel_with_nothing_running(self):
        # no command is ever Busy; a CANCEL still completes, with Cancel Completed
        r = self.opm.cancel()
        self.assertTrue(r.cancelled)
        self.assertFalse(r.error)
        self.assertFalse(r.not_supported)
        self.assertEqual(r.data, b"")

    def test_cable_property_is_the_type_c_floor(self):
        # no SOP', so the answer is what any cable without an e-marker guarantees
        with self.assertRaises(UcsiError):
            self.opm.cable_property(1)
        self.plug("src")
        cable = self.opm.cable_property(1)
        self.assertEqual(cable["speed"], 480_000_000)
        self.assertEqual(cable["current_ma"], 3000)
        self.assertTrue(cable["vbus"])
        self.assertFalse(cable["active"])
        self.assertEqual(cable["plug"], "Type-C")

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

    def test_type_c_only_source(self):
        # without PD the sink limit comes from Rp, and GET_CONNECTOR_STATUS
        # says so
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

    def test_set_uor_while_our_dr_swap_accept_is_held_up(self):
        # the source asks for DR_Swap and the chip refuses our Accept for a
        # while; SET_UOR for DFP meanwhile waits for it, and once the Accept
        # makes us DFP no swap of ours goes out
        self.plug("src")
        mark = len(self.fusb_log())
        self.set("nack_write", "0x43:100000")
        self.set("send", "DR_Swap")
        self.emu.run(0.003)
        self.assertFalse(self.opm.set_uor(1, to_dfp=True).error)
        self.set("nack_write", "0:0")
        self.emu.run(0.5)
        fusb = self.fusb_log()[mark:]
        self.assertIn("PD ->   SOP Accept", fusb)
        self.assertNotIn("PD ->   SOP DR_Swap", fusb)
        self.assertEqual(self.status()["partner_type"], "UFP")

    def test_source_caps_during_our_dr_swap_park_the_swap(self):
        # the source repeats its advertisement just as our DR_Swap goes out
        # and never hears the swap: its AMS wins (PD R3.2 §6.9), the contract
        # is renegotiated, and the swap goes out again from Ready
        self.plug("src")
        self.set("fault", "rx:DR_Swap:ignore:1")
        mark = len(self.fusb_log())
        self.assertFalse(self.opm.set_uor(1, to_dfp=True).error)
        self.emu.run(0.002)
        self.set("send", "Source_Capabilities")
        self.emu.run(0.5)
        fusb = self.fusb_log()[mark:]
        self.assertEqual(fusb.count("PD <- DR_Swap"), 2)
        self.assertNotIn("Hard Reset", fusb)
        self.assertIn("DR_Swap done: now UFP", fusb)
        self.assertEqual(self.status()["partner_type"], "UFP")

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

    def test_set_sink_path_is_not_supported_yet(self):
        # the f2 firmware gives the core no input switch, so the command is
        # Not Supported rather than an error, and the path stays reported on
        self.plug("src")
        r = self.opm.set_sink_path(1, enable=False)
        self.assertTrue(r.not_supported)
        self.assertFalse(r.error)
        self.assertTrue(self.status()["sink_path"])

    def test_set_pdos_as_a_source(self):
        # the OPM replaces what we advertise; the sink hears the new list
        # and Requests from it. A partner set to ask for PDO 2 follows the
        # list: 9 V at the new current, then PDO 1 once 9 V is gone
        self.plug("snk", req=2)
        self.assertEqual((self.status()["rdo"] >> 28) & 7, 2)
        fmark = len(self.fusb_log())
        pdos = [fixed_pdo(5000, 3000), fixed_pdo(9000, 1520)]  # on the charger's 40 mA step
        self.assertFalse(self.opm.set_pdos(1, pdos, source=True).error)
        self.emu.run(0.5)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("Requests PDO 2: 9000 mV, 1520 mA", fusb)
        self.assertNotIn("Hard Reset", fusb)
        self.assertEqual([p for p in self.opm.pdos(1, partner=False, source=True) if p], pdos)
        self.assertEqual((self.status()["rdo"] >> 10) & 0x3FF, 152)

        fmark = len(self.fusb_log())
        self.assertFalse(self.opm.set_pdos(1, pdos[:1], source=True).error)
        self.emu.run(0.5)
        self.assertIn("Requests PDO 1: 5000 mV, 3000 mA", self.fusb_log()[fmark:])
        self.assertEqual((self.status()["rdo"] >> 28) & 7, 1)

    def test_set_pdos_too_close_to_the_bus(self):
        # under a 9 V contract a list with 8.5 V: the comparator cannot tell
        # 8.5 V from the 9 V on the bus, so that Request is refused and the
        # 9 V contract stands
        before = [p for p in self.opm.pdos(1, partner=False, source=True) if p]
        self.addCleanup(lambda: self.opm.set_pdos(1, before, source=True))
        self.assertFalse(self.opm.set_pdos(1, [fixed_pdo(5000, 3000), fixed_pdo(9000, 2200)], source=True).error)
        self.plug("snk", req=2)
        self.assertIn("contract: 9000 mV", self.fusb_log())
        fmark = len(self.fusb_log())
        pdos = [fixed_pdo(5000, 3000), fixed_pdo(8500, 2200)]
        self.assertFalse(self.opm.set_pdos(1, pdos, source=True).error)
        self.emu.run(0.5)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("Requests PDO 2: 8500 mV, 2200 mA", fusb)
        self.assertIn("SOP Reject", fusb)
        self.assertNotIn("SOP Accept", fusb)
        self.assertNotIn("Hard Reset", fusb)

    def test_ps_rdy_waits_for_the_bus_to_leave_the_old_voltage(self):
        # 9 V down to 7.5 V with VBUS held at 8.2 V, off 7.5 V's tolerance: no
        # PS_RDY while it is there, PS_RDY once VBUS comes down to 7.5 V
        before = [p for p in self.opm.pdos(1, partner=False, source=True) if p]
        self.addCleanup(lambda: self.opm.set_pdos(1, before, source=True))
        self.addCleanup(lambda: self.emu.dev_set("pio", 0x6b, "vbus", 0))
        self.assertFalse(self.opm.set_pdos(1, [fixed_pdo(5000, 3000), fixed_pdo(9000, 2200)], source=True).error)
        self.plug("snk", req=2)
        self.assertIn("contract: 9000 mV", self.fusb_log())
        self.emu.dev_set("pio", 0x6b, "vbus", 8200)
        fmark = len(self.fusb_log())
        pdos = [fixed_pdo(5000, 3000), fixed_pdo(7500, 2200)]
        self.assertFalse(self.opm.set_pdos(1, pdos, source=True).error)
        self.emu.run(0.15)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("Requests PDO 2: 7500 mV, 2200 mA", fusb)
        self.assertIn("PD ->   SOP Accept", fusb)
        self.assertNotIn("PD ->   SOP PS_RDY", fusb)
        self.emu.dev_set("pio", 0x6b, "vbus", 0)
        self.emu.run(0.3)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("PD ->   SOP PS_RDY", fusb)
        self.assertIn("contract: 7500 mV", fusb)
        self.assertNotIn("Hard Reset", fusb)

    def test_ps_rdy_waits_for_the_supply_to_settle(self):
        # 5 V up to 9 V, the bus there as soon as the charger is set: PS_RDY
        # still waits the charger's settle time after it is set, tSrcTransition
        # after the Accept, since the comparator's window is wider than the
        # tolerance the rail must be within
        before = [p for p in self.opm.pdos(1, partner=False, source=True) if p]
        self.addCleanup(lambda: self.opm.set_pdos(1, before, source=True))
        self.assertFalse(self.opm.set_pdos(1, [fixed_pdo(5000, 3000), fixed_pdo(9000, 2200)], source=True).error)
        fmark = len(self.fusb_log())
        self.plug("snk", req=2)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("contract: 9000 mV", fusb)
        self.assertNotIn("Hard Reset", fusb)

        def sent_us(what):
            line = next(l for l in fusb.splitlines() if l.split()[1:3] == ["PD", "->"] and what in l)
            return int(line.split()[0].split("=")[1])
        self.assertGreaterEqual(sent_us("SOP PS_RDY") - sent_us("SOP Accept"), 75000)
        # and no longer than a few comparator reads after it: each read waits
        # for the comparator to settle from its threshold, so the window's
        # look answers at once (a read too early answers for the setting
        # before, and the look fails until the timing happens to be right)
        self.assertLess(sent_us("SOP PS_RDY") - sent_us("SOP Accept"), 95000)

    def test_set_pdos_as_a_sink(self):
        # the OPM replaces what we are willing to sink; with a contract in
        # place we pick again from the source's list and Request if the
        # choice moved
        self.plug("src")  # 5 V and 9 V on offer, we take the 9 V
        self.assertEqual((self.status()["rdo"] >> 28) & 7, 2)
        fmark = len(self.fusb_log())
        self.assertFalse(self.opm.set_pdos(1, [fixed_pdo(5000, 3000)], source=False).error)
        self.emu.run(0.5)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("Request for PDO 1 (5000 mV) at 3000 mA: Accept", fusb)
        self.assertNotIn("Hard Reset", fusb)
        st = self.status()
        self.assertEqual((st["rdo"] >> 28) & 7, 1)
        self.assertEqual(st["power_op_mode"], "PD")

        fmark = len(self.fusb_log())
        self.assertFalse(self.opm.set_pdos(1, [fixed_pdo(5000, 3000), fixed_pdo(9000, 2000)], source=False).error)
        self.emu.run(0.5)
        self.assertIn("Request for PDO 2 (9000 mV) at 2000 mA: Accept", self.fusb_log()[fmark:])
        self.assertEqual((self.status()["rdo"] >> 10) & 0x3FF, 200)

    def test_set_pdos_the_product_will_not_deliver(self):
        # the firmware caps what a host may install: 12 V sourcing, 15 V
        # sinking, 3 A either way. Over that it is a policy conflict and
        # the list stays. Errors are read as Linux does (ucsi_run_command):
        # ACK the failed command, then GET_ERROR_STATUS, which clears them
        before = self.opm.pdos(1, partner=False, source=True)
        r = self.opm.set_pdos(1, [fixed_pdo(5000, 3000), fixed_pdo(20000, 3000)], source=True)
        self.assertTrue(r.error)
        self.assertEqual(self.opm.error_status(1), 1 << 11)  # PPM Policy Conflict
        self.assertEqual(self.opm.error_status(1), 0)
        self.assertEqual(self.opm.pdos(1, partner=False, source=True), before)
        r = self.opm.set_pdos(1, [fixed_pdo(5000, 5000)], source=False)
        self.assertTrue(r.error)
        self.assertEqual(self.opm.error_status(1), 1 << 11)
        # and a list without vSafe5V first is malformed, whatever the product says
        r = self.opm.set_pdos(1, [fixed_pdo(9000, 3000)], source=True)
        self.assertTrue(r.error)
        self.assertEqual(self.opm.error_status(1), 1 << 2)  # Invalid Command Specific Parameters
        self.assertEqual(self.opm.error_status(1), 0)

    def test_set_power_level_as_a_source(self):
        # the OPM caps what we advertise: the sink hears the new
        # Source_Capabilities and Requests within them; 0 lifts the cap
        self.plug("snk")
        fmark = len(self.fusb_log())
        self.assertFalse(self.opm.set_power_level(1, source=True, source_ma=1600).error)
        self.emu.run(0.5)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("Requests PDO 1: 5000 mV, 1600 mA", fusb)
        self.assertNotIn("Hard Reset", fusb)
        st = self.status()
        self.assertEqual(st["power_op_mode"], "PD")
        self.assertEqual((st["rdo"] >> 10) & 0x3FF, 160)

        fmark = len(self.fusb_log())
        self.assertFalse(self.opm.set_power_level(1, source=True).error)
        self.emu.run(0.5)
        self.assertIn("Requests PDO 1: 5000 mV, 3000 mA", self.fusb_log()[fmark:])
        self.assertEqual((self.status()["rdo"] >> 10) & 0x3FF, 300)

    def otg_current_ma(self, mark=0):
        """The charger's OTG current limit as last written after `mark` lines
        of its log (REG0D, 40 mA), None if not written since."""
        iotg = None
        for line in self.emu.log("bq25798.log").splitlines()[mark:]:
            parts = line.split()
            if "WR" not in parts:
                continue
            first = int(parts[parts.index("WR") + 1].split("=")[1], 16)
            data = [int(b, 16) for b in line.split(":", 1)[1].split()[:8] if len(b) == 2]
            if first <= 0x0D < first + len(data):
                iotg = data[0x0D - first] & 0x7F
        return None if iotg is None else iotg * 40

    def test_set_power_level_cap_off_the_charger_step(self):
        # the charger sets its OTG current in 40 mA steps: a 150 mA cap is
        # advertised as 120 mA, and the charger is set to what the sink took
        self.plug("snk")
        self.addCleanup(lambda: self.opm.set_power_level(1, source=True))
        fmark = len(self.fusb_log())
        bmark = len(self.emu.log("bq25798.log").splitlines())
        self.assertFalse(self.opm.set_power_level(1, source=True, source_ma=150).error)
        self.emu.run(0.5)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("Requests PDO 1: 5000 mV, 120 mA", fusb)
        self.assertNotIn("Hard Reset", fusb)
        self.assertEqual(self.otg_current_ma(bmark), 120)

    def test_set_pdos_off_the_charger_step(self):
        # a source current the charger cannot set is a policy conflict
        before = self.opm.pdos(1, partner=False, source=True)
        r = self.opm.set_pdos(1, [fixed_pdo(5000, 3000), fixed_pdo(9000, 2220)], source=True)
        self.assertTrue(r.error)
        self.assertEqual(self.opm.error_status(1), 1 << 11)  # PPM Policy Conflict
        self.assertEqual(self.opm.pdos(1, partner=False, source=True), before)

    def test_ppm_reset_lifts_the_power_level_cut(self):
        # the cut is host policy: after PPM_RESET the sink hears the full list
        self.plug("snk")
        self.assertFalse(self.opm.set_power_level(1, source=True, source_ma=1600).error)
        self.emu.run(0.5)
        self.assertEqual((self.status()["rdo"] >> 10) & 0x3FF, 160)
        fmark = len(self.fusb_log())
        self.opm.reset()
        self.opm.set_notifications(0xFFFF)
        self.emu.run(0.5)
        self.assertIn("Requests PDO 1: 5000 mV, 3000 mA", self.fusb_log()[fmark:])
        self.assertEqual((self.status()["rdo"] >> 10) & 0x3FF, 300)

    def test_a_later_set_uor_replaces_a_parked_one(self):
        # the source holds SinkTxNG, so the DR_Swap parks; asking for the
        # role we hold replaces it, and SinkTxOk sends nothing
        self.plug("src", rp="1.5")
        self.assertFalse(self.opm.set_uor(1, to_dfp=True).error)
        self.assertFalse(self.opm.set_uor(1, to_ufp=True).error)
        fmark = len(self.fusb_log())
        self.set("rp", "3.0")
        self.emu.run(0.3)
        self.assertNotIn("SOP DR_Swap", self.fusb_log()[fmark:])
        self.assertEqual(self.opm.error_status(1), 0)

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

    def test_soft_reset_ends_the_contract_for_the_opm(self):
        # the source Soft_Resets and then puts every Request off: the OPM
        # hears the contract is gone well before the sink's Hard Reset
        # (tTypeCSinkWaitCap) would tell it
        self.plug("src")
        self.set("fault", "rx:Request:wait")
        self.set("send", "Soft_Reset")
        self.emu.run(0.2)
        self.assertEqual(self.opm.wait_connector_change(timeout=0), 1)
        st = self.status()
        self.assertTrue(st["connected"])
        self.assertNotEqual(st["power_op_mode"], "PD")

if __name__ == "__main__":
    unittest.main()
