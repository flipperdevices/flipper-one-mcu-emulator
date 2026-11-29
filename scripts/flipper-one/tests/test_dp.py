"""DisplayPort partner and e-marked cable models, driven past the firmware.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

The firmware does not do VDMs yet, so these inject our side's VDMs straight
to the far end (`inject`) and read the answers in the model's log. The chip
acknowledges every message type here (M33MU_FUSB302_GCRC_FILTER=0), or the
partner's VDM answers would get no GoodCRC (docs/fusb302-model.md, item 1).
They need the firmware's UCSI PD stack for the attach; skipped otherwise.
"""

import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")

DISCOVER_IDENTITY = 0xFF00A001
DISCOVER_SVIDS = 0xFF00A002
DISCOVER_MODES_DP = 0xFF01A003
ENTER_MODE_DP = 0xFF01A104
DP_STATUS_UPDATE = 0xFF01A110
DP_CONFIGURE = 0xFF01A111


def vdm_frame(sop, msg_id, objects, source=True, dfp=True):
    """`inject` value: a Vendor_Defined message from our side."""
    header = 0x0F | (2 << 6) | ((msg_id & 7) << 9) | (len(objects) << 12)
    if sop == "SOP":
        header |= (1 << 5 if dfp else 0) | (1 << 8 if source else 0)
    data = struct.pack("<H", header) + b"".join(struct.pack("<I", o) for o in objects)
    return f"{sop}:{data.hex()}"


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class DisplayPortTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_FUSB302_LOG": "fusb302.log", "M33MU_FUSB302_GCRC_FILTER": "0"}).start()
        Device(cls.emu).boot()
        if "[UcsiTc]" not in codec.clean(cls.emu.log().encode()):
            cls.emu.close()
            raise unittest.SkipTest("the firmware has no UCSI PD stack")

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def set(self, name, value):
        self.emu.dev_set("pio", 0x22, name, value)

    def setUp(self):
        self.set("partner", "none")
        for name, value in (("emarker", 0), ("dp", 1), ("dp_source", 0), ("dp_pins", "CDE"), ("hpd", 0),
                            ("vconn", 1), ("cable", "passive"), ("cable_ma", 3000)):
            self.set(name, value)
        self.emu.run(0.5)
        self.msg_id = 3  # clear of the firmware's own MessageIDs after a contract

    def attach(self, partner="snk", **settings):
        for name, value in settings.items():
            self.set(name, value)
        self.set("partner", partner)
        self.emu.run(1.5)
        self.mark = len(self.log())

    def log(self):
        return self.emu.log("fusb302.log")

    def since(self):
        return self.log()[self.mark:]

    def vdm(self, *objects, sop="SOP"):
        self.set("inject", vdm_frame(sop, self.msg_id, list(objects)))
        self.msg_id = (self.msg_id + 1) % 8
        self.emu.run(0.02)

    def enter_dp(self):
        self.vdm(DISCOVER_IDENTITY)
        self.vdm(DISCOVER_SVIDS)
        self.vdm(DISCOVER_MODES_DP)
        self.vdm(ENTER_MODE_DP)

    def test_discovery_entry_and_configuration(self):
        self.attach()
        self.enter_dp()
        self.vdm(DP_STATUS_UPDATE, 0x1)
        self.vdm(DP_CONFIGURE, 0x0402)  # UFP_U as UFP_D, pin assignment C
        log = self.since()
        for line in ("Discover_Identity ACK", "Discover_SVIDs ACK", "Discover_Modes ACK", "Enter_Mode ACK",
                     "DisplayPort mode entered", "DP_Status_Update ACK", "DP_Configure ACK",
                     "DisplayPort configured: pin assignment C"):
            self.assertIn(line, log)

    def test_unsupported_pin_assignment_is_naked(self):
        self.attach(dp_pins="C")
        self.enter_dp()
        self.vdm(DP_CONFIGURE, 0x0802)  # pin assignment D
        self.assertIn("DP_Configure NAK", self.since())

    def test_hpd_sends_attention(self):
        self.attach()
        self.enter_dp()
        self.set("hpd", 1)
        self.emu.run(0.02)
        self.assertIn("VDM -> Attention REQ", self.since())

    def test_without_dp_only_the_identity_is_given(self):
        self.attach(dp=0)
        self.vdm(DISCOVER_IDENTITY)
        self.vdm(DISCOVER_SVIDS)
        log = self.since()
        self.assertIn("Discover_Identity ACK", log)
        self.assertIn("Discover_SVIDs NAK", log)

    def test_hard_reset_exits_the_mode(self):
        self.attach()
        self.enter_dp()
        self.set("send", "Hard_Reset")
        self.emu.run(1.5)
        self.msg_id = 3
        self.vdm(DP_STATUS_UPDATE, 0x1)
        self.assertIn("DP_Status_Update NAK", self.log()[self.log().rindex("Hard Reset (sent)"):])

    def test_cable_answers_with_the_partners_vconn(self):
        self.attach("src", emarker=1, cable_ma=5000)
        self.vdm(DISCOVER_IDENTITY, sop="SOP1")
        self.assertIn("cable plug VDM -> Discover_Identity ACK (passive, 5000 mA)", self.since())

    def test_cable_without_vconn_is_silent(self):
        # the partner is a sink and the firmware never turns VCONN on
        self.attach("snk", emarker=1)
        self.vdm(DISCOVER_IDENTITY, sop="SOP1")
        self.assertIn("no cable plug answers (the e-marker has no VCONN)", self.since())

    def test_active_cable_answers_on_both_plugs(self):
        self.attach("src", emarker=1, cable="active")
        self.vdm(DISCOVER_IDENTITY, sop="SOP1")
        self.vdm(DISCOVER_IDENTITY, sop="SOP2")
        log = self.since()
        self.assertIn("cable plug VDM -> Discover_Identity ACK (active, 3000 mA)", log)
        self.assertIn("cable far plug VDM -> Discover_Identity NAK", log)

    def test_passive_cable_has_no_far_plug(self):
        self.attach("src", emarker=1)
        self.vdm(DISCOVER_IDENTITY, sop="SOP2")
        self.assertNotIn("cable far plug", self.since())

    def test_a_dp_source_partner_starts_discovery(self):
        # the partner, a DFP with a contract, asks; the firmware has no VDMs
        # yet and answers Discover Identity with a NAK
        self.attach("src", dp_source=1)
        self.emu.run(0.2)
        log = self.log()
        self.assertIn("DisplayPort source: discovery starts", log)
        self.assertIn("DisplayPort source: discovery stopped (Discover_Identity NAK)", log)


if __name__ == "__main__":
    unittest.main()
