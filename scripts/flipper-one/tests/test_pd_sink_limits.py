"""What the firmware lets its charger draw as a sink while the source moves
to new terms.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_pd_sink_limits.py -v

Before a rise in voltage the sink draws no more than iSnkStdby (500 mA)
within tSnkStdby (15 ms), PD R3.2 §7.2.3: from its Request on, as the Accept
that lets the source move may be lost. The new contract's current counts from
PS_RDY, and a transition that never gets one bounds the draw until VBUS has
left the voltages it may have reached.
"""

import os
import re
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402
from f1emu import pd  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
BQ = ("pio", 0x6b)
T_SNK_STDBY_US = 15000
I_SNK_STDBY_MA = 500
V_SAFE5V_MIN_MV = 4750


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class SinkLimitsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_PD_TRACE": "pd.trace"}).start()
        cls.dev = Device(cls.emu)
        cls.dev.boot()
        cls.tester = pd.Tester(cls.emu)
        # The ILIM_HIZ pin would cap every number at its own 440 mA.
        cls.emu.dev_set(*BQ, "ilim", 0)

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def setUp(self):
        self.tester.reset()

    def limit_at(self, mark, t):
        """The charger's input limit in force at t, or None."""
        sk = [e for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "sink" and e["t"] <= t]
        return sk[-1]["ma"] if sk else None

    def test_standby_current_while_the_voltage_rises(self):
        """Rp 3 A, then a contract at 20 V / 1.25 A: 500 mA from the Request
        to PS_RDY."""
        self.tester.set("rp", "3.0")
        self.tester.set("pdos", "5000:3000,20000:1250")
        self.tester.set("t_src_transition_us", 60000)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "src")
        self.emu.run(2.0)
        fr = [f for f in self.tester.trace.frames(mark) if f.crc_ok]
        req = next((f for f in fr if f.sender == "uut" and f.name == "Request"), None)
        self.assertIsNotNone(req, "no Request")
        self.assertEqual((req.objects[0] >> 28) & 7, 2, "not the 20 V PDO")
        acc = next((f for f in fr if f.sender == "partner" and f.name == "Accept" and f.t > req.t), None)
        self.assertIsNotNone(acc, "no Accept")
        ps = next((f for f in fr if f.sender == "partner" and f.name == "PS_RDY" and f.t > acc.t), None)
        self.assertIsNotNone(ps, "no PS_RDY")
        self.assertEqual(self.limit_at(mark, req.t), 3000)
        self.assertLessEqual(self.limit_at(mark, req.end + T_SNK_STDBY_US), I_SNK_STDBY_MA)
        self.assertLessEqual(self.limit_at(mark, ps.t), I_SNK_STDBY_MA)
        self.assertEqual(self.limit_at(mark, ps.end + 100000), 1250)

    def test_standby_current_until_vbus_falls_after_a_lost_ps_rdy(self):
        """The 20 V PS_RDY never comes: through our Hard Reset the limit stays
        at 500 mA until VBUS has fallen below vSafe5V, where Rp's current is
        safe again."""
        self.tester.set("rp", "3.0")
        self.tester.set("pdos", "5000:3000,20000:1250")
        self.tester.set("fault", "tx:PS_RDY:skip:1")
        mark = self.tester.trace.mark()
        self.tester.set("partner", "src")
        self.emu.run(3.0)
        ev = self.tester.trace.events(mark)
        fr = [e for e in ev if not isinstance(e, dict) and e.crc_ok]
        req = next((f for f in fr if f.sender == "uut" and f.name == "Request"), None)
        self.assertIsNotNone(req, "no Request")
        self.assertEqual((req.objects[0] >> 28) & 7, 2, "not the 20 V PDO")
        hr = next((f for f in fr if f.sender == "uut" and f.name == "Hard_Reset" and f.t > req.t), None)
        self.assertIsNotNone(hr, "no Hard Reset")
        low = next((e["t"] for e in ev if isinstance(e, dict) and e["ev"] == "vbus" and e["t"] > hr.t and e["mv"] < V_SAFE5V_MIN_MV), None)
        self.assertIsNotNone(low, "VBUS never fell")
        limits = [e["ma"] for e in ev
                  if isinstance(e, dict) and e["ev"] == "sink" and req.end + T_SNK_STDBY_US <= e["t"] <= low]
        limits.insert(0, self.limit_at(mark, req.end + T_SNK_STDBY_US))
        self.assertLessEqual(max(limits), I_SNK_STDBY_MA)

    def test_whole_limit_for_a_usb_default_source_without_pd(self):
        """Rp at USB default and no PD: 500 mA while the sink still waits for
        Source_Capabilities, then 3 A for the charger's ICO to find what the
        source gives, as D+/D- do not reach the charger to tell by."""
        self.tester.set("rp", "default")
        self.tester.set("pd", 0)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "src")
        self.emu.run(1.0)
        self.assertEqual(self.limit_at(mark, float("inf")), 500)
        self.emu.run(5.0)
        self.assertEqual(self.limit_at(mark, float("inf")), 3000)
        self.tester.set("pd", 1)

    def test_usb_default_limit_stays_while_ico_cannot_be_enabled(self):
        """The charger refuses the write that enables ICO (REG0F): nothing
        looks for what the source gives, so the limit stays at the Rp's 500 mA
        until a retry gets ICO on."""
        self.addCleanup(self.emu.dev_set, *BQ, "nack_write", "0:0")
        self.tester.set("rp", "default")
        self.tester.set("pd", 0)
        self.addCleanup(self.tester.set, "pd", 1)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "src")
        self.emu.run(1.0)
        self.emu.dev_set(*BQ, "nack_write", "0x0f:100000")
        self.emu.run(6.0)
        sinks = [e for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "sink"]
        self.assertLessEqual(max(e["ma"] for e in sinks), 500)
        self.assertEqual(sinks[-1]["ma"], 500)
        self.emu.dev_set(*BQ, "nack_write", "0:0")
        self.emu.run(6.0)
        self.assertEqual(self.limit_at(mark, float("inf")), 3000)

    def vindpm_mv(self):
        """The charger's VINDPM (REG05, 100 mV a bit)."""
        return int(re.search(r"register 0x05: (\w\w)", self.dev.cli("i2c read main 6B 05 1")).group(1), 16) * 100

    def test_vindpm_is_written_again_at_an_attach(self):
        """The charger sets VINDPM itself at a plug-in, 3.6 V here: the PD
        stack's 4.4 V floor is back after an attach, though it did not
        change for the stack."""
        self.assertEqual(self.vindpm_mv(), 4400)
        self.dev.cli("i2c write main 6B 05 24")
        self.assertEqual(self.vindpm_mv(), 3600)
        self.tester.set("pdos", "5000:3000")
        self.tester.set("partner", "src")
        self.emu.run(2.0)
        self.assertEqual(self.vindpm_mv(), 4400)


if __name__ == "__main__":
    unittest.main()
