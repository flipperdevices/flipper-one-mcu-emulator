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

from f1emu import Device, Emulator, codec, pd  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class TypeCTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_FUSB302_LOG": "fusb302.log", "M33MU_PD_TRACE": "pd.trace"}).start()
        cls.dev = Device(cls.emu)
        cls.trace = pd.Trace(cls.emu)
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
        self.set("rdo", "0x0")
        self.set("fault", "clear")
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
        self.assertIn("sink limit: 1500 mA at 0 mV (type-c Rp)", log)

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
        self.assertIn("contract: 9000 mV 2220 mA, we are sink/UFP", log)
        self.assertIn("sink limit: 2220 mA at 9000 mV (pd contract)", log)

    def test_a_charger_plugged_across_a_power_cycle(self):
        # the board loses power with a charger in: the charger sees it go and
        # come back, and offers its capabilities to the new boot
        self.assertIn("contract: 9000 mV", self.plug("src", seconds=1.5))
        self.emu.power_cycle()
        self.mark = len(self.rtt())
        self.dev.boot()
        self.emu.run(1.5)
        self.assertIn("contract: 9000 mV 2220 mA, we are sink/UFP", self.since())

    def test_contract_as_source(self):
        mark = len(self.fusb_log())
        log = self.plug("snk")
        self.assertIn("contract: 5000 mV 3000 mA, we are source/DFP", log)
        self.assertIn("PARTNER PD contract: 5000 mV", self.fusb_log()[mark:])

    def test_a_request_for_a_pdo_we_lack_gets_reject_and_no_hard_reset(self):
        # before any contract a Reject leaves us waiting for a new Request
        # (PE_SRC_Wait_New_Capabilities, no timer): the SenderResponse timer
        # the advertisement's GoodCRC started must not end in a Hard Reset
        mark = self.trace.mark()
        self.plug("snk", rdo=hex((7 << 28) | (1 << 25) | (10 << 10) | 10))
        rej = self.trace.frames(mark, "uut", "Reject")
        self.assertTrue(rej)
        after = [f.name for f in self.trace.frames(mark, "uut") if f.t > rej[0].end and f.name != "GoodCRC"]
        self.assertEqual(after, [])  # no Hard Reset, no new capabilities for the rest of the second
        self.set("rdo", "0x0")
        self.set("send", "Request")
        self.emu.run(0.5)
        self.assertIn("contract: 5000 mV 3000 mA, we are source/DFP", self.since())

    def test_a_request_in_src_ready_renegotiates(self):
        # PE_SRC_Ready takes a Request too: the sink changes its mind
        self.plug("snk")
        mark, fmark = len(self.rtt()), len(self.fusb_log())
        self.set("req", 2)
        self.set("send", "Request")
        self.emu.run(0.5)
        log = self.rtt()[mark:]
        self.assertIn("SrcReady -> SrcTransitionSupply", log)
        self.assertIn("supply 9000 mV", log)
        self.assertIn("contract: 9000 mV 2200 mA, we are source/DFP", log)
        self.assertIn("PARTNER PD contract: 9000 mV", self.fusb_log()[fmark:])

    def test_lost_source_capabilities_with_a_contract_mean_soft_reset(self):
        # a source re-advertising from Ready that gets no GoodCRC (every try
        # with a bad CRC) does not keep at it as before a contract: a
        # transmission error is a Soft_Reset (PD R3.2 6.8.1, 8.3.3.2.3)
        self.plug("src")
        fmark = len(self.fusb_log())
        self.set("fault", "tx:Source_Capabilities:bad_crc:3")
        self.set("send", "Source_Capabilities")
        self.emu.run(0.5)
        fusb = self.fusb_log()[fmark:]
        self.assertIn("transmission error: Soft_Reset", fusb)
        self.assertNotIn("Hard Reset", fusb)
        self.assertIn("PARTNER PD contract: 9000 mV", fusb[fusb.index("transmission error"):])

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
        self.assertIn("contract: 9000 mV 2220 mA", self.rtt()[mark:])

    def test_a_soft_reset_from_us_is_acknowledged(self):
        # our Request never gets a GoodCRC (first try and both retries): a
        # transmission error, so we send Soft_Reset (PD R3.2 6.8.1); the
        # partner's PHY sends the GoodCRC before its protocol layer resets,
        # then Accept, new capabilities and a contract
        mark = len(self.fusb_log())
        log = self.plug("src", seconds=1.5, fault="rx:Request:no_goodcrc:3")
        fusb = self.fusb_log()[mark:]
        sr = fusb.index("PD ->   SOP Soft_Reset id=0")
        self.assertIn("PD <-   SOP GoodCRC id=0", fusb[sr:])
        self.assertLess(fusb.index("PD <-   SOP GoodCRC id=0", sr), fusb.index("PD <-   SOP Accept id=0", sr))
        self.assertNotIn("Hard Reset", fusb)
        self.assertIn("contract: 9000 mV 2220 mA", log)

    def test_a_sink_plugged_again_starts_pd_afresh(self):
        self.plug("snk")
        self.plug("none", seconds=0.5)
        mark = len(self.fusb_log())
        log = self.plug("snk")
        self.assertIn("contract: 5000 mV 3000 mA, we are source/DFP", log)
        # message IDs and policy state from the first plug are gone
        self.assertIn("PARTNER PD state: sink wait caps", self.fusb_log()[mark:])

    def test_a_sink_unplugged_mid_frame_leaves_the_line_idle(self):
        # the chip sees the partner's frame start, then the partner goes: the
        # frame ends there, cut off, and ACTIVITY with it, so the next plug
        # is not held off by a line that looks busy
        self.plug("snk")
        mark = self.trace.mark()
        t0 = self.emu.now()
        self.set("send", "Get_Source_Cap")
        self.emu.run(0.01)
        f = next(f for f in self.trace.frames(mark, sender="partner") if f.name == "Get_Source_Cap")
        self.plug("none", seconds=0.5)
        self.plug("snk")
        mark = self.trace.mark()
        t1 = self.emu.now()
        self.set("send", "Get_Source_Cap")
        # the same frame again, the partner unplugged halfway through it
        self.emu.run((f.t + (f.end - f.t) / 2) / 1e6 - t0 - (self.emu.now() - t1))
        self.set("partner", "none")
        self.emu.run(0.5)
        self.mark = len(self.rtt())
        log = self.plug("snk")
        self.assertIn("contract: 5000 mV 3000 mA, we are source/DFP", log)

    def test_sink_detach_at_rp_3a(self):
        # at Rp 3.0 A a live Rd already reads as BC_LVL 3, so the detach is
        # the comparator's (docs/fusb302-model.md, item 24); the 5 V PDO is
        # 3 A, so our Rp is 3.0 A once the toggle (Rp default, Rd) settles and
        # at the detach; 1.5 A (SinkTxNG) only while an AMS of ours is under way
        mark = self.trace.mark()
        self.plug("snk")
        cc = [e["ours"] for e in self.trace.events(mark) if isinstance(e, dict) and e["ev"] == "cc"]
        settled = [[t for t in ours if t.startswith("Rp")] for ours in
                   cc[max(i for i, ours in enumerate(cc) if "Rd" in ours) + 1:]]
        self.assertEqual(settled[0][0], "Rp-3.0A")
        self.assertEqual(settled[-1], ["Rp-3.0A"])
        self.set("partner", "none")
        self.emu.run(0.5)
        self.assertIn("Attached.SRC -> Unattached (src detach: comp above mdac)", self.since())

    # ---- swaps ----

    def test_pr_swap_asked_by_a_source(self):
        self.plug("src", seconds=1.5)
        self.set("send", "PR_Swap")
        self.emu.run(1.0)
        log = self.since()
        self.assertIn("PrSwapSnkWaitSourceOff -> PrSwapSnkSourceOn", log)
        self.assertIn("contract: 5000 mV 3000 mA, we are source/UFP", log)

    def test_pr_swap_asked_by_a_sink(self):
        self.plug("snk")
        self.set("send", "PR_Swap")
        self.emu.run(1.0)
        self.assertRegex(self.since(), r"contract: 9000 mV 2220 mA, we are sink/DFP")

    def test_dr_swap_asked_by_the_partner(self):
        self.plug("src", seconds=1.5)
        mark = len(self.fusb_log())
        self.set("send", "DR_Swap")
        self.emu.run(0.2)
        self.assertIn("DR_Swap done: now UFP", self.fusb_log()[mark:])

    def test_a_dr_swap_accept_never_acknowledged_keeps_the_role(self):
        # the data role flips once our Accept is through (PD R3.2 6.3.9); an
        # Accept that gets no GoodCRC ends in a Soft_Reset that keeps the roles
        self.plug("src", seconds=1.5)
        mark = self.trace.mark()
        self.set("fault", "rx:Accept:no_goodcrc:3")
        self.set("send", "DR_Swap")
        self.emu.run(0.5)
        ours = [f for f in self.trace.frames(mark) if f.crc_ok and f.sender == "uut"]
        acc = [f for f in ours if f.name == "Accept"]
        self.assertTrue(acc, "no Accept")
        sr = next((f for f in ours if f.name == "Soft_Reset" and f.t > acc[-1].t), None)
        self.assertIsNotNone(sr, "no Soft_Reset")
        self.assertEqual(sr.data_role, 0, "the Soft_Reset went out as DFP")

    def test_roles_written_again_after_a_refused_switches1_write(self):
        # the roles in SWITCHES1 sign the chip's GoodCRCs; the writes the bus
        # refuses at the DR_Swap are retried until one lands
        self.plug("src", seconds=1.5)
        self.set("nack_write", "3:2")
        self.set("send", "DR_Swap")
        self.emu.run(0.3)
        mark = self.trace.mark()
        self.set("send", "Get_Sink_Cap")
        self.emu.run(0.2)
        fr = [f for f in self.trace.frames(mark) if f.crc_ok]
        gsc = next((f for f in fr if f.sender == "partner" and f.name == "Get_Sink_Cap"), None)
        self.assertIsNotNone(gsc, "no Get_Sink_Cap")
        ack = next((f for f in fr if f.sender == "uut" and f.name == "GoodCRC" and f.t > gsc.t), None)
        self.assertIsNotNone(ack, "no GoodCRC to Get_Sink_Cap")
        self.assertEqual(ack.data_role, 1, "the chip still signs as UFP")

    def test_a_hard_reset_from_a_type_c_only_sink_brings_back_pd(self):
        # after nCapsCount unanswered advertisements we stay a Type-C only
        # source; a partner that then Hard Resets speaks PD after all
        log = self.plug("snk", seconds=9.0, pd=0)
        self.assertIn("staying a type-c only source", log)
        self.set("pd", 1)
        mark = self.trace.mark()
        self.set("send", "Hard_Reset")
        self.emu.run(2.0)
        fr = [f for f in self.trace.frames(mark) if f.crc_ok]
        hr = next((f for f in fr if f.sender == "partner" and f.sop == "HARD_RESET"), None)
        self.assertIsNotNone(hr, "no Hard Reset")
        caps = next((f for f in fr if f.sender == "uut" and f.name == "Source_Capabilities" and f.t > hr.t), None)
        self.assertIsNotNone(caps, "no Source_Capabilities after the Hard Reset")
        self.assertIn("contract: 5000 mV 3000 mA, we are source/DFP", self.since())

    # ---- a partner that gets things wrong ----

    def test_a_lost_goodcrc_is_retried(self):
        log = self.plug("src", seconds=1.5, fault="rx:Request:no_goodcrc:1")
        self.assertIn("SOP Request id=0 ndo=1 (retry)", self.fusb_log())
        self.assertIn("contract: 9000 mV 2220 mA", log)

    def test_a_bad_crc_gets_no_goodcrc(self):
        mark = len(self.fusb_log())
        log = self.plug("src", seconds=1.5, fault="tx:Source_Capabilities:bad_crc:1")
        self.assertIn("Source_Capabilities id=0 ndo=2 (bad CRC)", self.fusb_log()[mark:])
        self.assertIn("contract: 9000 mV 2220 mA", log)

    def test_a_reject_without_contract_waits_for_capabilities(self):
        # PD R3.2 8.3.3.3.4: no contract to fall back on, so Wait_for_Capabilities;
        # the Hard Reset comes from the SinkWaitCapTimer, not at once
        log = self.plug("src", seconds=2.5, fault="rx:Request:reject:1")
        self.assertIn("reject without a contract", log)
        self.assertLess(log.index("SnkWaitForAccept -> SnkWaitForCaps"), log.index("-> PendingHardResetSent"))
        self.assertRegex(log, re.compile(r"PendingHardResetSent.*contract: 9000 mV", re.S))

    def test_no_ps_rdy_means_hard_reset(self):
        log = self.plug("src", seconds=3.0, fault="tx:PS_RDY:skip:1")
        self.assertRegex(log, re.compile(r"SnkWaitForPsRdy -> PendingHardResetSent.*contract: 9000 mV", re.S))

    def test_no_accept_means_hard_reset(self):
        log = self.plug("src", seconds=2.5, fault="rx:Request:ignore:1")
        self.assertRegex(log, re.compile(r"SnkWaitForAccept -> PendingHardResetSent.*contract: 9000 mV", re.S))

    def test_a_late_accept_means_hard_reset(self):
        # Accept 40 ms after the Request: past tSenderResponse (27..33 ms, PD
        # R3.2)
        log = self.plug("src", seconds=2.5, fault="rx:Request:delay=40:1")
        self.assertRegex(log, re.compile(r"SnkWaitForAccept -> PendingHardResetSent.*contract: 9000 mV", re.S))

    def test_a_hard_reset_in_the_middle(self):
        log = self.plug("src", seconds=2.5, fault="rx:Request:hard_reset:1")
        self.assertRegex(log, re.compile(r"hard reset: re-arming phy.*contract: 9000 mV", re.S))

    def test_get_source_cap_extended_is_acknowledged(self):
        # AUTO_CRC does not answer type 0x11 (item 1); the firmware sends
        # GoodCRC itself. No interrupt is meant for that frame (I_CRC_CHK is
        # masked, there is no I_GCRCSENT), but BMC on the wire moves BC_LVL
        # (item 25), so I_BC_LVL wakes the firmware right after the frame
        self.plug("src", seconds=1.5)
        mark = len(self.fusb_log())
        self.set("send", "Get_Source_Cap_Extended")
        self.emu.run(0.1)
        self.assertNotIn("no GoodCRC to Get_Source_Cap_Extended", self.fusb_log()[mark:])


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class QuietBcLvlTest(unittest.TestCase):
    """The same with BC_LVL still during PD traffic (M33MU_FUSB302_BCLVL_NOISE=0):
    the firmware must still acknowledge a frame AUTO_CRC does not answer in
    time for the partner's tReceive."""

    def test_get_source_cap_extended_is_acknowledged(self):
        with Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                      os.path.join(BUILD, "partition_table.uf2"),
                      env={"M33MU_FUSB302_LOG": "fusb302.log", "M33MU_FUSB302_BCLVL_NOISE": "0"}) as emu:
            Device(emu).boot()
            if "[UcsiTc]" not in codec.clean(emu.log().encode()):
                self.skipTest("the firmware has no UCSI PD stack")
            emu.dev_set("pio", 0x22, "partner", "src")
            emu.run(1.5)
            mark = len(emu.log("fusb302.log"))
            emu.dev_set("pio", 0x22, "send", "Get_Source_Cap_Extended")
            emu.run(0.1)
            self.assertNotIn("no GoodCRC to Get_Source_Cap_Extended", emu.log("fusb302.log")[mark:])


if __name__ == "__main__":
    unittest.main()
