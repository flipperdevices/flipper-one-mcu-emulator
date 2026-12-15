"""The PD partner model as a tester: what it does across a disconnect.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_pd_partner.py -v

A fault rule's late send (`rx:<msg>:send=<what>@us`) belongs to the
connection it was armed in: unplugging, or unplugging and plugging again
before it is due, drops it.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402
from f1emu import pd  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
LATE = "rx:Source_Capabilities:send=Get_Sink_Cap@250000:1"


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class PartnerTest(unittest.TestCase):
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

    def sent(self, mark):
        return [f.name for f in self.tester.trace.frames(mark) if f.sender == "partner" and f.name != "GoodCRC"]

    def plug_until_caps_taken(self):
        """A sink partner with the late send armed, until it has taken the
        first Source_Capabilities (its GoodCRC is out: the timer runs)."""
        self.tester.fault(LATE)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.tester.wait(mark, lambda ev: any(isinstance(e, pd.Frame) and e.sender == "partner"
                                              and e.name == "GoodCRC" for e in ev), 2.0)

    def test_a_late_send_armed_before_unplugging_is_dropped(self):
        self.plug_until_caps_taken()
        self.tester.set("partner", "none")
        mark = self.tester.trace.mark()
        self.emu.run(0.4)
        self.assertEqual(self.sent(mark), [])

    def test_plugging_again_before_it_is_due_starts_clean(self):
        # the reference: a plain plug, no fault
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.emu.run(0.6)
        clean = self.sent(mark)
        self.tester.reset()
        self.plug_until_caps_taken()
        self.tester.set("partner", "none")
        self.tester.set("fault", "clear")
        self.emu.run(0.05)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.emu.run(0.6)
        self.assertNotIn("Get_Sink_Cap", self.sent(mark))
        self.assertEqual(self.sent(mark), clean)


if __name__ == "__main__":
    unittest.main()
