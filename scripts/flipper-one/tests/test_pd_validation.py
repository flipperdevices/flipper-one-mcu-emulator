"""What the firmware takes from the partner: Source_Capabilities and Request
Data Objects it must refuse rather than act on.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_pd_validation.py -v

As a sink, a list without vSafe5V Fixed first is not negotiated against: no
Request goes out, the source is Hard Reset. As a source, a Request is read
whole: an object position past 7 and a Maximum Current above the PDO without
Capability Mismatch are refused with Reject.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402
from f1emu import pd  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class ValidationTest(unittest.TestCase):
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
        self.tester.reset()

    def frames(self, mark):
        return [f for f in self.tester.trace.frames(mark) if f.crc_ok or f.signal]

    def test_sink_refuses_source_caps_without_vsafe5v(self):
        """One Fixed 24 V PDO: never requested, the source is Hard Reset."""
        self.tester.set("pdos", hex(pd.fixed_src_pdo(24000, 3000)))
        mark = self.tester.trace.mark()
        self.tester.set("partner", "src")
        self.emu.run(2.0)
        fr = self.frames(mark)
        self.assertTrue(any(f.sender == "partner" and f.name == "Source_Capabilities" for f in fr),
                        "the partner never advertised")
        self.assertFalse([f for f in fr if f.sender == "uut" and f.name == "Request"], "the UUT sent a Request")
        self.assertTrue(any(f.sender == "uut" and f.sop == "HARD_RESET" for f in fr), "no Hard Reset from the UUT")

    def answer_to(self, rdo):
        """The UUT's first answer to the partner's Request carrying `rdo`, and
        whether an Accept followed anywhere in the next second."""
        self.tester.set("rdo", hex(rdo))
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.emu.run(1.0)
        fr = [f for f in self.frames(mark) if f.sop == "SOP"]
        req = next((f for f in fr if f.sender == "partner" and f.name == "Request"), None)
        self.assertIsNotNone(req, "the partner sent no Request")
        ans = next((f for f in fr if f.sender == "uut" and f.t > req.end and f.name != "GoodCRC"), None)
        accepted = any(f.sender == "uut" and f.name == "Accept" for f in fr)
        return ans.name if ans else None, accepted

    def test_source_rejects_a_position_past_seven(self):
        """Bit 31 set over position 1: not read as position 1."""
        ans, accepted = self.answer_to((1 << 31) | pd.rdo_fixed(1, 100))
        self.assertEqual(ans, "Reject")
        self.assertFalse(accepted)

    def test_source_rejects_max_current_over_the_pdo_without_mismatch(self):
        """1 A operating, 4 A maximum on a 3 A PDO, no Capability Mismatch."""
        ans, accepted = self.answer_to(pd.rdo_fixed(1, 1000, max_ma=4000))
        self.assertEqual(ans, "Reject")
        self.assertFalse(accepted)

    def test_source_accepts_max_current_over_the_pdo_with_mismatch(self):
        """The same wish flagged as a mismatch is a valid Request."""
        ans, _ = self.answer_to(pd.rdo_fixed(1, 1000, max_ma=4000, mismatch=True))
        self.assertEqual(ans, "Accept")


if __name__ == "__main__":
    unittest.main()
