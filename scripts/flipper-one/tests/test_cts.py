"""USB PD compliance (USB PD CTS Q4 2026) against the target port's VIF,
tests/flipper-one.vif.xml. See docs/pd-compliance.md.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_cts.py -v
    F1EMU_CTS=full ...    # the full set, not only the core one

The tests describe the target device, not the firmware as it is. Where the
firmware falls short, GAPS names the check and why: the CTS test lets that
check pass, and a test_gap_* test of its own fails as expected until the
firmware is fixed (then it succeeds unexpectedly: drop the line from GAPS).

Each scenario (a bring-up and what follows) runs once per class; its
failures, procedure and common checks (f1emu.pd.Checker), are kept by name.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402
from f1emu import pd  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
FULL = os.environ.get("F1EMU_CTS") == "full"

# (scenario, check) -> what the firmware does instead; each entry is a line of
# docs/pd-compliance-gaps.md, kept in step
GAPS = {
    ("BU.1", "COMMON.CHECK.PD.7#5"):
        "pd.c sets Dual-Role Power, USB Communications and Dual-Role Data in every source PDO, "
        "not only the first",
    ("BU.1", "COMMON.CHECK.PD.7#7"):
        "pd.c advertises 5, 9 and 12 V at 3 A (PDP 36 W, no 15 V), not the VIF's 20 W "
        "(5 V 3 A, 9 V 2.22 A, PPS 5-11 V 2.2 A)",
    ("BU.1", "VIF.SrcPDOs"):
        "the source PDOs are not the VIF's (see COMMON.CHECK.PD.7#7)",
}


def full_only(test):
    return unittest.skipUnless(FULL, "full CTS set only (F1EMU_CTS=full)")(test)


def _matches(check, allowed):
    return any(check == a or check.startswith(a + "#") for a in allowed)


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class CtsCase(unittest.TestCase):
    """One emulator per class, the firmware booted, the trace on. A
    subclass sets ROLE (the UUT's power role) and SCENARIOS (name -> method
    name returning a list of pd.Failure)."""

    ROLE = None
    SCENARIOS = {}

    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_PD_TRACE": "pd.trace", "M33MU_FUSB302_LOG": "fusb302.log"}).start()
        Device(cls.emu).boot()
        cls.tester = pd.Tester(cls.emu)
        cls.vif = cls.tester.vif
        cls.results = {}

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def scenario(self, name):
        """The failures of scenario `name`, run once per class."""
        if name not in self.results:
            self.tester.reset()
            self.results[name] = getattr(self, self.SCENARIOS[name])()
        return self.results[name]

    def checks(self, mark, rev=3, allow=()):
        return pd.Checker(self.vif, self.ROLE, rev, allow).run(self.tester.trace.events(mark))

    def verify(self, name):
        """Scenario `name` passes but for its known gaps."""
        gaps = [check for (scn, check) in GAPS if scn == name]
        bad = [f for f in self.scenario(name) if not _matches(f.check, gaps)]
        self.assertFalse(bad, "\n".join(map(repr, bad)))


def _gap_test(name, check, reason):
    @unittest.expectedFailure
    def test(self):
        hit = [f for f in self.scenario(name) if _matches(f.check, (check,))]
        self.assertFalse(hit, f"{reason}:\n" + "\n".join(map(repr, hit)))
    return test


def with_gaps(cls):
    """Adds a test_gap_* per GAPS entry of the class's scenarios."""
    for (name, check), reason in GAPS.items():
        if name in cls.SCENARIOS:
            slug = (name + "_" + check.replace("COMMON.CHECK.", "")).replace(".", "_").replace("#", "_")
            setattr(cls, "test_gap_" + slug.lower(), _gap_test(name, check, reason))
    return cls


@with_gaps
class UutSourceTest(CtsCase):
    """The UUT as the source: COMMON.PROC.BU.1 first."""

    ROLE = "source"
    SCENARIOS = {"BU.1": "bu1"}

    def bu1(self):
        out, mark = self.tester.bring_up_source_uut()
        out += self.checks(mark)
        caps = self.tester.trace.frames(mark, "uut", "Source_Capabilities")
        if caps and caps[0].objects != self.vif.src_caps:
            out.append(pd.Failure("VIF.SrcPDOs", caps[0].t, " ".join(f"{w:08x}" for w in caps[0].objects)
                                  + " instead of " + " ".join(f"{w:08x}" for w in self.vif.src_caps)))
        return out

    def test_bu1_bring_up(self):
        self.verify("BU.1")


@with_gaps
class UutSinkTest(CtsCase):
    """The UUT as the sink: COMMON.PROC.BU.2 first."""

    ROLE = "sink"
    SCENARIOS = {"BU.2": "bu2"}

    def bu2(self):
        out, mark = self.tester.bring_up_sink_uut()
        return out + self.checks(mark)

    def test_bu2_bring_up(self):
        self.verify("BU.2")


if __name__ == "__main__":
    unittest.main()
