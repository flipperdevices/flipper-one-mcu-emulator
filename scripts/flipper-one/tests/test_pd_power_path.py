"""Our VBUS supply as the firmware's Power Path owns it: what it does when the
supply does not do what it was told, and when VBUS does not follow it.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_pd_power_path.py -v

A source whose VBUS does not come up after OTG goes on, or goes away while
OTG is on, is in Error Recovery (both CC open, OTG off). A Soft_Reset after
the supply went off for a PR_Swap cannot bring the swap back: Error Recovery.
OTG does not go on while VBUS is over vSafe0V (0.8 V by the charger's ADC):
a sink leaking 1.7 V onto VBUS that the pull-down takes to 0.6 V gets it, also
back after a Hard Reset (the pull-down held through tSrcRecover), one held at
0.93 V does not. Nor while the charger's VBUS
pull-down is on: an off of it the charger refused is asked again, and OTG
waits for it.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402
from f1emu import pd  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
BQ = ("pio", 0x6b)


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class PowerPathTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_PD_TRACE": "pd.trace"}).start()
        Device(cls.emu).boot()
        cls.tester = pd.Tester(cls.emu)

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def setUp(self):
        self.short(False)
        self.emu.dev_set(*BQ, "pd_nack", 0)
        self.tester.reset()

    def short(self, on):
        self.emu.dev_set(*BQ, "otg_short", 1 if on else 0)

    def events(self, mark, ev, after=0):
        return [e for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == ev
                and e["t"] >= after]

    def error_recovery(self, mark, after=0):
        """When the UUT opened both CC pins at or after `after`, or None."""
        return next((e["t"] for e in self.events(mark, "cc", after) if e["ours"] == ["open", "open"]), None)

    def otg_on_at(self, mark):
        return next((e["t"] for e in self.events(mark, "otg") if e["mv"] > 0), None)

    def otg_off_after(self, mark, t):
        return next((e["t"] for e in self.events(mark, "otg", t) if e["mv"] == 0), None)

    def otg_on_under_the_pulldown(self, mark):
        """The times OTG went on with the pull-down on since mark."""
        evs = [e for e in self.tester.trace.events() if isinstance(e, dict) and e["ev"] in ("otg", "pulldown")]
        since = self.tester.trace.events(mark)
        start = (since[0]["t"] if isinstance(since[0], dict) else since[0].t) if since else 0
        pulldown, otg, bad = False, False, []
        for e in evs:
            if e["ev"] == "pulldown":
                pulldown = e["on"]
            else:
                if e["mv"] > 0 and not otg and pulldown and e["t"] >= start:
                    bad.append(e["t"])
                otg = e["mv"] > 0
        return bad

    def hard_reset_with_the_pulldown_stuck(self, release_after=None):
        """A contract as source, then the partner's Hard Reset with the
        charger not answering while its pull-down is on, until
        `release_after` (s) or for good; the mark before the Hard Reset."""
        out, _ = self.tester.bring_up_source_uut()
        self.assertEqual(out, [])
        self.emu.dev_set(*BQ, "pd_nack", 1000000)
        mark = self.tester.trace.mark()
        self.tester.send("Hard_Reset")
        if release_after is not None:
            self.emu.run(release_after)
            self.emu.dev_set(*BQ, "pd_nack", 0)
            self.emu.run(2.0 - release_after)
        else:
            self.emu.run(2.0)
        return mark

    def test_vbus_that_does_not_come_up_is_error_recovery(self):
        """OTG on into a short: Error Recovery once tSrcTurnOn is over."""
        self.short(True)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.emu.run(1.0)
        on = self.otg_on_at(mark)
        self.assertIsNotNone(on, "OTG never went on")
        er = self.error_recovery(mark, on)
        self.assertIsNotNone(er, "no Error Recovery")
        self.assertLess(er - on, 400000, f"Error Recovery {(er - on) // 1000} ms after OTG on")
        self.assertIsNotNone(self.otg_off_after(mark, on), "OTG left on")
        caps = self.tester.trace.frames(mark, sender="uut", name="Source_Capabilities")
        self.assertFalse([f for f in caps if f.crc_ok], "Source_Capabilities with no VBUS behind them")

    def test_supply_waits_for_vbus_under_vsafe0v(self):
        """A sink attaches with 820 mV left on VBUS, over vSafe0V: OTG waits
        until VBUS is gone."""
        self.addCleanup(lambda: self.emu.dev_set(*BQ, "vbus", 0))
        self.emu.dev_set(*BQ, "vbus", 820)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.emu.run(0.5)
        self.assertIsNone(self.otg_on_at(mark), "OTG on over vSafe0V")
        self.emu.dev_set(*BQ, "vbus", 0)
        self.emu.run(0.5)
        self.assertIsNotNone(self.otg_on_at(mark), "OTG never went on")

    def leak(self, mv, kohm=11):
        self.addCleanup(lambda: self.emu.dev_set(*BQ, "vbus_leak", 0))
        self.emu.dev_set(*BQ, "vbus_leak_kohm", kohm)
        self.emu.dev_set(*BQ, "vbus_leak", mv)

    def test_supply_onto_a_sink_leaking_onto_vbus(self):
        """A sink leaks 1.7 V onto the open VBUS, 0.6 V under the pull-down:
        within vSafe0V by the charger's ADC, though over the comparator's
        0.42 V step: OTG goes on."""
        self.leak(1700)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.emu.run(1.0)
        on = self.otg_on_at(mark)
        self.assertIsNotNone(on, "OTG never went on")
        self.assertIsNone(self.error_recovery(mark, on), "Error Recovery")

    def test_supply_back_onto_a_leak_after_a_hard_reset(self):
        """The leaking sink Hard Resets a contract: VBUS drained with the
        pull-down, which stays on through tSrcRecover so the leak stays at
        0.6 V; OTG comes back, the pull-down off by then, no Error
        Recovery."""
        self.leak(1700)
        out, _ = self.tester.bring_up_source_uut()
        self.assertEqual(out, [])
        mark = self.tester.trace.mark()
        self.tester.send("Hard_Reset")
        self.emu.run(1.5)
        off = self.otg_off_after(mark, 0)
        self.assertIsNotNone(off, "OTG never went off")
        on = next((e["t"] for e in self.events(mark, "otg", off) if e["mv"] > 0), None)
        self.assertIsNotNone(on, "OTG never came back")
        self.assertIsNone(self.error_recovery(mark), "Error Recovery")
        self.assertEqual(self.otg_on_under_the_pulldown(mark), [])

    def test_no_supply_onto_a_leak_over_vsafe0v(self):
        """The same leak behind 5 kOhm, 0.93 V under the pull-down: OTG
        stays off."""
        self.leak(1700, 5)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.emu.run(0.5)
        self.assertIsNone(self.otg_on_at(mark), "OTG on over vSafe0V")

    def test_vbus_lost_under_our_supply_is_error_recovery(self):
        """A contract, then a short on VBUS: Error Recovery, OTG off."""
        out, _ = self.tester.bring_up_source_uut()
        self.assertEqual(out, [])
        mark = self.tester.trace.mark()
        self.short(True)
        self.emu.run(0.5)
        er = self.error_recovery(mark)
        self.assertIsNotNone(er, "no Error Recovery")
        self.assertIsNotNone(self.otg_off_after(mark, 0), "OTG left on")

    def test_soft_reset_after_the_supply_went_off_for_a_pr_swap(self):
        """PR_Swap Accepted, our supply off and our PS_RDY sent, then the
        partner's Soft_Reset in place of its PS_RDY: Error Recovery."""
        out, _ = self.tester.bring_up_source_uut()
        self.assertEqual(out, [])
        self.tester.set("snk_pdos", hex(pd.fixed_snk_pdo(5000, 3000, drp=True, unconstrained=True)))
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500, drp=True)))
        self.tester.fault("tx:PS_RDY:replace=Soft_Reset:1")
        mark = self.tester.trace.mark()
        self.tester.send("PR_Swap")
        self.emu.run(1.0)
        fr = [f for f in self.tester.trace.frames(mark) if f.crc_ok]
        acc = next((f for f in fr if f.sender == "uut" and f.name == "Accept"), None)
        self.assertIsNotNone(acc, "PR_Swap not Accepted")
        soft = next((f for f in fr if f.sender == "partner" and f.name == "Soft_Reset"), None)
        self.assertIsNotNone(soft, "the partner sent no Soft_Reset")
        self.assertIsNotNone(self.error_recovery(mark, soft.t), "no Error Recovery after the Soft_Reset")

    def test_otg_waits_for_a_refused_pulldown_off(self):
        """The offs of the pull-down after the Hard Reset's drain refused for
        a while: asked again, OTG back on only after it went off."""
        mark = self.hard_reset_with_the_pulldown_stuck(0.3)
        self.assertEqual(self.otg_on_under_the_pulldown(mark), [])
        off = [e["t"] for e in self.events(mark, "pulldown") if not e["on"]]
        self.assertTrue(off, "the pull-down never went off")
        self.assertIsNotNone(next((e for e in self.events(mark, "otg", off[0]) if e["mv"] > 0), None),
                             "OTG never came back")

    def test_pulldown_stuck_on_keeps_otg_off(self):
        """Every off of the pull-down refused: OTG stays off, Error
        Recovery."""
        mark = self.hard_reset_with_the_pulldown_stuck()
        self.assertEqual(self.otg_on_under_the_pulldown(mark), [])
        self.assertIsNotNone(self.error_recovery(mark), "no Error Recovery")


if __name__ == "__main__":
    unittest.main()
