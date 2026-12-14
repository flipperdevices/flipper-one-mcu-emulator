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
# scenarios of the full set only (the core is the rest)
FULL_SET = {"SRC.1", "SRC.7", "SRC.8", "SRC.12", "SNK.1", "SNK.2", "SNK.10", "SNK.11"}

# (scenario, check) -> what the firmware does instead; each entry is a line of
# docs/pd-compliance-gaps.md, kept in step. A scenario with @rev2 is a gap of
# the revision 2.0 condition only.
GAPS = {
    ("BU.1", "COMMON.CHECK.PD.7#5"):
        "pd.c sets Dual-Role Power, USB Communications and Dual-Role Data in every source PDO, "
        "not only the first",
    ("BU.1", "COMMON.CHECK.PD.7#7"):
        "pd.c advertises 5, 9 and 12 V at 3 A (PDP 36 W, no 15 V), not the VIF's 20 W "
        "(5 V 3 A, 9 V 2.22 A, PPS 5-11 V 2.2 A)",
    ("BU.1", "VIF.SrcPDOs"):
        "the source PDOs are not the VIF's (see COMMON.CHECK.PD.7#7)",
    ("SRC.4", "COMMON.PROC.PD.18"):
        "the source PDOs are not the VIF's, so the full capability procedure is due (the tester lacks it too)",
    ("SRC.4", "TEST.PD.PROT.SRC.4#2"):
        "pe_src_handle_request (ucsi_ppm_pe.c) does not check the requested current against the PDO: "
        "a Request for 200 % gets Accept",
    ("SRC.2", "TEST.PD.PROT.SRC.2#2"):
        "Source_Capabilities sent in answer to Get_Source_Cap start no SenderResponseTimer: no Request, "
        "no Hard Reset",
    ("SRC3.2", "TEST.PD.PROT.SRC3.2#2"):
        "SrcSendCapabilities starts no SenderResponseTimer once the capabilities are acknowledged: it "
        "advertises again every 150 ms instead of a Hard Reset",
    ("ALL.2/src", "COMMON.CHECK.PD.12#1"):
        "pd.c sink PDOs: 5, 9, 12 and 15 V at 3 A, flags in every PDO, above Snk_SPR_Maximum_PDP, "
        "not the VIF's six",
    ("ALL3.1/src", "COMMON.CHECK.PD.10#1"):
        "Status carries the 6-byte data block of PD R3.0 (SDB_LEN_R30), R3.1 has 7 (Power State Change)",
    ("SRC.6", "TEST.PD.PROT.SRC.6#2"):
        "Get_Sink_Cap in place of the Request is answered (Sink_Capabilities), no Soft_Reset",
    ("SRC.10", "TEST.PD.PROT.SRC.10#3"):
        "PSSourceOnTimer out in a PR_Swap: Hard Reset, not Error Recovery",
    ("SRC.10", "COMMON.CHECK.PD.2#1"):
        "a Hard Reset keeps the data role (pe_restart_after_hard_reset): a sink after PR_Swap stays DFP",
    ("SRC.11", "TEST.PD.PROT.SRC.11#1"):
        "an unexpected Accept in Ready is ignored, no Soft_Reset",
    ("SRC.13", "TEST.PD.PROT.SRC.13#3"):
        "PS_RDY of a PR_Swap not acknowledged: no Error Recovery, a Hard Reset after PSSourceOnTimer",
    ("ALL.1/src", "TEST.PD.PROT.ALL.1#10"):
        "a GoodCRC with the wrong MessageID counts as delivered: the FUSB302 model raises I_TXSENT for any "
        "GoodCRC (the chip is not measured) and the firmware does not check it",
    ("ALL.1/src", "TEST.PD.PROT.ALL.1#12"):
        "a message that comes in while ours waits for its GoodCRC is answered; the AMS cut short brings no "
        "Soft_Reset",
    ("ALL.4/src", "TEST.PD.PROT.ALL.4#5"):
        "a Hard Reset as the source sends capabilities at once (pe_restart_after_hard_reset): VBUS does not go "
        "through vSafe0V",
    ("SNK.8", "TEST.PD.PROT.SNK.8#2"):
        "Get_Sink_Cap in place of the Accept is answered (Sink_Capabilities), no Soft_Reset",
    ("SNK.9", "TEST.PD.PROT.SNK.9#2"):
        "Get_Sink_Cap during the power transition is answered; the Hard Reset comes only with PSTransitionTimer",
    ("SNK.12", "TEST.PD.PROT.SNK.12#2"):
        "PSSourceOffTimer out in a PR_Swap: Hard Reset, not Error Recovery",
    ("SNK.13", "TEST.PD.PROT.SNK.13#6"):
        "as SRC.2: Source_Capabilities to Get_Source_Cap start no SenderResponseTimer",
    ("ALL.2/src@rev2", "TEST.PD.PROT.ALL.2#5"):
        "nRetryCount is 2 at any revision (UCSI_PPM_TC_PD_RETRIES, N_RETRIES in CONTROL3): revision 2.0 wants 3",
    ("ALL.2/src@rev2", "TEST.PD.PROT.ALL.2#15"):
        "nRetryCount is 2 at any revision, as ALL.2#5",
    ("ALL.2/src@rev2", "TEST.PD.PROT.ALL.2#18"):
        "nRetryCount is 2 at any revision, as ALL.2#5 (the Soft_Reset)",
    ("ALL.4/src@rev2", "COMMON.CHECK.PD.2#1"):
        "after a Hard Reset the first Source_Capabilities keep revision 2.0, not the port's own highest",
    ("SRC.8", "TEST.PD.PROT.SRC.8#1"):
        "VCONN_Swap always gets Reject: VCONN_Swap is not implemented, the port never sources VCONN",
    ("SNK.11", "TEST.PD.PROT.SNK.11#2"):
        "VCONN_Swap always gets Reject, as SRC.8#1",
    ("SNK.14", "TEST.PD.PROT.SNK.14#1"):
        "the first Source_Capabilities 1 ms after VBUS get a GoodCRC (AUTO_CRC on) long before the policy "
        "engine answers: the Request comes about 760 ms later",
}


T, F = pd.T, pd.Failure


def ms(us):
    return f"{us / 1000:.2f} ms"


def first(frames, sender, name, after=0):
    """The first frame `name` from `sender` that starts at or after `after`."""
    return next((f for f in frames if f.sender == sender and f.name == name and f.t >= after), None)


def goodcrc_to(frames, f):
    """The GoodCRC the other side sent to frame f (the next one after it)."""
    other = "partner" if f.sender == "uut" else "uut"
    return next((g for g in frames if g.sender == other and g.name == "GoodCRC" and g.t >= f.end), None)


def sends_of(frames, f):
    """f and its retransmissions: the UUT's frames of the same name and
    MessageID that follow, up to its first other message."""
    out = [f]
    for g in frames:
        if g.t <= f.t or g.sender != f.sender or g.name == "GoodCRC":
            continue
        if g.name != f.name or g.msg_id != f.msg_id:
            break
        out.append(g)
    return out


def retry_problems(sends, check, want):
    """`want` transmissions in all, each retry within tReceive max + tRetry of
    the previous one's end."""
    out = []
    if len(sends) != want:
        out.append(F(check, sends[0].t, f"{sends[0].name} sent {len(sends)} times, not {want}"))
    for a, b in zip(sends, sends[1:]):
        if b.t - a.end > T["tReceive"][1] + T["tRetry"]:
            out.append(F(check, b.t, f"{b.name} again {ms(b.t - a.end)} after the last"))
    return out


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
    REV = 3     # the test condition: Rev3Chkd or Rev2
    TAG = ""    # GAPS keys of this condition: scenario + TAG

    @property
    def n_retry(self):
        """Transmissions of a message in all: 1 + nRetryCount."""
        return 1 + pd.N["nRetryCount" if self.REV == 3 else "nRetryCountRev2"]

    @property
    def t_cts_snk_request(self):
        return T["tCtsSnkRequest"] if self.REV == 3 else 22260

    @property
    def t_cts_src_accept(self):
        return T["tCtsSrcAccept"] if self.REV == 3 else 22760

    @property
    def not_supported(self):
        """The answer to a message the UUT does not support at this revision."""
        return "Not_Supported" if self.REV == 3 else "Reject"

    def sink_tx_ng(self):
        """The tester as a source presents SinkTxNG (Rp 1.5 A) at revision 3."""
        if self.REV == 3:
            self.tester.set("rp", "1.5")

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
        if name not in self.SCENARIOS:
            raise unittest.SkipTest(f"{name} is not run at revision {self.REV}")
        if name in FULL_SET and not FULL:
            raise unittest.SkipTest("full CTS set only (F1EMU_CTS=full)")
        if name not in self.results:
            self.tester.reset(self.REV)
            self.results[name] = getattr(self, self.SCENARIOS[name])()
        return self.results[name]

    def until(self, mark, sender, name, timeout, after=0):
        """Runs until `sender` sends `name` (after mark); the frames since mark."""
        self.tester.wait(mark, lambda ev: first(self.frames_of(ev), sender, name, after) is not None, timeout)
        return self.tester.trace.frames(mark)

    @staticmethod
    def frames_of(events):
        return [e for e in events if isinstance(e, pd.Frame) and (e.sop == "SOP" or e.signal)]

    def vbus_up(self, mark, after=0):
        """When VBUS reached vSafe5V (after `after`), or None."""
        return next((e["t"] for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "vbus"
                     and e["t"] >= after and e["mv"] >= pd.V_SAFE5V_MIN), None)

    def first_caps(self, mark, check):
        """CTS "the first bit of Source_Capabilities within tFirstSourceCap
        max after VBUS present": the failures and the caps frame."""
        fr = self.tester.trace.frames(mark)
        caps = first(fr, "uut", "Source_Capabilities")
        up = self.vbus_up(mark)
        if caps is None or up is None or caps.t - up > T["tFirstSourceCap"]:
            return [F(check, caps.t if caps else 0, "no Source_Capabilities within tFirstSourceCap of vSafe5V")], caps
        return [], caps

    def attach_sink(self, until=("uut", "Source_Capabilities"), timeout=1.0, **settings):
        """The tester attaches as a sink (Rd) with `settings`; runs until the
        UUT sends `until`. Returns the mark."""
        for name, value in settings.items():
            self.tester.set(name, value)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.until(mark, *until, timeout)
        return mark

    def answer(self, fr, msg):
        """The UUT's first message (not GoodCRC) after msg."""
        return next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC" and f.t > msg.end), None)

    def error_recovery(self, mark, after):
        """When the UUT opened both CC pins (Error Recovery) at or after
        `after`, or None."""
        return next((e["t"] for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "cc"
                     and e["t"] >= after and e["ours"] == ["open", "open"]), None)

    def ours_at(self, mark, t):
        """The UUT's CC terminations at t."""
        cc = [e for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "cc" and e["t"] <= t]
        return cc[-1]["ours"] if cc else None

    def vbus_events(self, mark, after=0):
        return [e for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "vbus"
                and e["t"] >= after]

    def _hard_reset_after(self, fr, msg, check, extra):
        """The UUT's Hard Reset ends within [tSenderResponse min, max + extra]
        of the end of the tester's GoodCRC to msg."""
        g = goodcrc_to(fr, msg)
        hr = first(fr, "uut", "Hard_Reset", msg.end)
        if g is None or hr is None:
            return [F(check, msg.end, "no Hard Reset")]
        dt = hr.end - g.end
        if not T["tSenderResponse"][0] <= dt <= T["tSenderResponse"][1] + extra:
            return [F(check, hr.t, f"Hard Reset {ms(dt)} after the GoodCRC to {msg.name}")]
        return []

    def checks(self, mark, allow=()):
        return pd.Checker(self.vif, self.ROLE, self.REV, allow).run(self.tester.trace.events(mark))

    def verify(self, name):
        """Scenario `name` passes but for the known gaps (any of them: a
        gap shows wherever the firmware does that; its own test_gap_* looks
        at the scenario GAPS names). A gap keyed with a condition tag
        (@rev2) is one of that condition only."""
        gaps = [check for (key, check) in GAPS
                if "@" not in key or (self.TAG and key.endswith(self.TAG))]
        bad = [f for f in self.scenario(name) if not _matches(f.check, gaps)]
        self.assertFalse(bad, "\n".join(map(repr, bad)))


def _gap_test(name, check, reason):
    @unittest.expectedFailure
    def test(self):
        hit = [f for f in self.scenario(name) if _matches(f.check, (check,))]
        self.assertFalse(hit, f"{reason}:\n" + "\n".join(map(repr, hit)))
    return test


def with_gaps(cls):
    """Adds a test_gap_* per GAPS entry of the class's scenarios (keyed
    scenario + the class's TAG); gap tests of a parent class do not apply."""
    for attr in dir(cls):
        if attr.startswith("test_gap_") and attr not in cls.__dict__:
            setattr(cls, attr, unittest.skip("a gap of another test condition")(lambda self: None))
    for (key, check), reason in GAPS.items():
        name = key[:len(key) - len(cls.TAG)] if cls.TAG and key.endswith(cls.TAG) else (None if cls.TAG else key)
        if name in cls.SCENARIOS:
            slug = (key + "_" + check.replace("COMMON.CHECK.", "").replace("TEST.PD.PROT.", "")
                    .replace("COMMON.PROC.", "proc_")).replace(".", "_").replace("#", "_").replace("/", "_").replace("@", "_")
            setattr(cls, "test_gap_" + slug.lower(), _gap_test(name, check, reason))
    return cls


@with_gaps
class UutSourceTest(CtsCase):
    """The UUT as the source."""

    ROLE = "source"
    SCENARIOS = {"BU.1": "bu1", "SRC.2": "src2", "SRC.3": "src3", "SRC.4": "src4", "SRC.5": "src5",
                 "SRC.6": "src6", "SRC.9": "src9", "SRC.10": "src10", "SRC.11": "src11", "SRC.13": "src13",
                 "SRC.1": "src1", "SRC.7": "src7", "SRC.8": "src8", "SRC.12": "src12",
                 "SRC3.1": "src3_1", "SRC3.2": "src3_2", "SRC3.6": "src3_6",
                 "ALL.1/src": "all1", "ALL.2/src": "all2", "ALL.3/src": "all3", "ALL.4/src": "all4",
                 "ALL.5/src": "all5", "ALL3.1/src": "all3_1"}

    def bu1(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        out += self.checks(mark)
        caps = self.tester.trace.frames(mark, "uut", "Source_Capabilities")
        if caps and caps[0].objects != self.vif.src_caps:
            out.append(F("VIF.SrcPDOs", caps[0].t, " ".join(f"{w:08x}" for w in caps[0].objects)
                         + " instead of " + " ".join(f"{w:08x}" for w in self.vif.src_caps)))
        return out

    def src2(self):
        """Get_Source_Cap, then no Request: the UUT's Hard Reset."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        m = self.tester.trace.mark()
        self.tester.fault("rx:Source_Capabilities:ignore:1")
        self.tester.send("Get_Source_Cap")
        fr = self.until(m, "uut", "Hard_Reset", 0.3)
        caps = first(fr, "uut", "Source_Capabilities")
        if caps is None:
            return out + [F("TEST.PD.PROT.SRC.2#1", 0, "no Source_Capabilities to Get_Source_Cap")]
        out += self._hard_reset_after(fr, caps, "TEST.PD.PROT.SRC.2#2", T["tHardResetComplete"][1])
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def src3_2(self):
        """No Request after attach: the UUT's Hard Reset."""
        self.tester.fault("rx:Source_Capabilities:ignore:1")
        mark = self.attach_sink(("uut", "Hard_Reset"))
        out, caps = self.first_caps(mark, "TEST.PD.PROT.SRC3.2#1")
        if caps is not None:
            out += self._hard_reset_after(self.tester.trace.frames(mark), caps, "TEST.PD.PROT.SRC3.2#2",
                                          T["tSendHardReset"])
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def src3_1(self):
        """No GoodCRC to any Source_Capabilities: retries and the
        SourceCapabilityTimer between the bursts."""
        self.tester.fault("rx:Source_Capabilities:no_goodcrc")
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.tester.wait(mark, lambda ev: len([f for f in self.frames_of(ev) if f.name == "Source_Capabilities"]) >= 5,
                         1.5)
        out, _ = self.first_caps(mark, "TEST.PD.PROT.SRC3.1#1")
        caps = self.tester.trace.frames(mark, "uut", "Source_Capabilities")
        if len(caps) < 5:
            return out + [F("TEST.PD.PROT.SRC3.1#2", 0, f"{len(caps)} Source_Capabilities, not 5")]
        for k, (a, b) in enumerate(zip(caps, caps[1:4 + 1])):
            dt = b.t - a.end
            if k == 2:
                lo = T["tTypeCSendSourceCap"][0] + T["tReceive"][0]
                hi = T["tTypeCSendSourceCap"][1] + T["tReceive"][1]
                ok = lo <= dt <= hi
            else:
                ok = dt <= T["tReceive"][1] + T["tRetry"]
            if not ok:
                out.append(F("TEST.PD.PROT.SRC3.1#2", b.t, f"Source_Capabilities {k + 2} {ms(dt)} after {k + 1}"))
        return out + self.checks(mark)

    def src3_6(self):
        """Get_Source_Cap, no GoodCRC to the caps: Soft_Reset."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        m = self.tester.trace.mark()
        self.tester.fault(f"rx:Source_Capabilities:no_goodcrc:{self.n_retry}")
        self.tester.send("Get_Source_Cap")
        fr = self.until(m, "uut", "Soft_Reset", 0.3)
        caps = first(fr, "uut", "Source_Capabilities")
        soft = first(fr, "uut", "Soft_Reset")
        if caps is None or soft is None:
            return out + [F("TEST.PD.PROT.SRC3.6#1", 0, "no Source_Capabilities, or no Soft_Reset after them")]
        last = sends_of(fr, caps)[-1]
        if soft.end - last.end > T["tReceive"][1] + T["tSoftReset"]:
            out.append(F("TEST.PD.PROT.SRC3.6#1", soft.t, f"Soft_Reset {ms(soft.end - last.end)} after the last "
                         "Source_Capabilities"))
        self.emu.run(0.3)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#1",))

    def _caps_not_the_vifs(self, caps):
        """COMMON.PROC.PD.18 is due when the PDOs are not the VIF's; the
        tester does not run it yet."""
        if not self.vif.get("Has_Invariant_PDOs") and caps.objects != self.vif.src_caps:
            return [F("COMMON.PROC.PD.18", caps.t, "the Source_Capabilities are not the VIF's, so the full "
                      "capability procedure is due; the tester does not run it")]
        return []

    def src4(self):
        """A Request for 200 % of each PDO: Reject, a new attach for each."""
        out, caps = [], None
        pos, n = 1, 1
        while pos <= n:
            self.tester.reset(self.REV)
            probe = self.attach_sink(rdo=0)
            fr = self.tester.trace.frames(probe)
            caps = first(fr, "uut", "Source_Capabilities")
            if caps is None:
                return out + [F("TEST.PD.PROT.SRC.4#1", 0, "no Source_Capabilities")]
            n = len(caps.objects)
            if pos == 1:
                out += self._caps_not_the_vifs(caps)
            p = pd.pdo(caps.objects[pos - 1])
            if p["kind"] == "pps":
                rdo = pd.rdo_pps(pos, max(p["min_mv"], 5000), min(2 * p["ma"], 127 * 50))
            elif p["kind"] in ("fixed", "variable"):
                rdo = pd.rdo_fixed(pos, min(2 * p["ma"], 10230))
            else:
                out.append(F("TEST.PD.PROT.SRC.4#2", caps.t, f"PDO {pos} is {p['kind']}, not covered yet"))
                pos += 1
                continue
            self.tester.reset(self.REV)
            mark = self.attach_sink(("uut", "Reject"), 1.0, rdo=hex(rdo))
            fails, _ = self.first_caps(mark, "TEST.PD.PROT.SRC.4#1")
            out += fails
            fr = self.tester.trace.frames(mark)
            req = first(fr, "partner", "Request")
            ans = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC" and req and f.t > req.end), None)
            if ans is None or ans.name != "Reject":
                out.append(F("TEST.PD.PROT.SRC.4#2", ans.t if ans else 0,
                             f"PDO {pos} at 200 %: {ans.name if ans else 'no answer'}, not Reject"))
            out += self.checks(mark)
            pos += 1
        return out

    def src5(self):
        """A Request for object position Num_Src_PDOs + 1 (0 with 7): Reject."""
        n = self.vif.get("Num_Src_PDOs", len(self.vif.src_pdos))
        mark = self.attach_sink(("uut", "Reject"), 1.0, rdo=hex(pd.rdo_fixed(0 if n == 7 else n + 1, 100)))
        out, _ = self.first_caps(mark, "TEST.PD.PROT.SRC.5#1")
        fr = self.tester.trace.frames(mark)
        req = first(fr, "partner", "Request")
        ans = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC" and req and f.t > req.end), None)
        if ans is None or ans.name != "Reject":
            out.append(F("TEST.PD.PROT.SRC.5#2", ans.t if ans else 0,
                         f"{ans.name if ans else 'no answer'} to an invalid object position, not Reject"))
        return out + self.checks(mark)

    def src3(self):
        """The Request tCtsSnkRequest after its GoodCRC to the capabilities:
        Accept, Reject or Wait, no Hard Reset."""
        self.tester.fault(f"rx:Source_Capabilities:send=answer@{self.t_cts_snk_request}:1")
        mark = self.attach_sink(("partner", "Request"), 1.0)
        out, caps = self.first_caps(mark, "TEST.PD.PROT.SRC.3#1")
        self.emu.run(0.1)
        fr = self.tester.trace.frames(mark)
        req = first(fr, "partner", "Request")
        ans = self.answer(fr, req) if req else None
        if ans is None or ans.name not in ("Accept", "Reject", "Wait"):
            out.append(F("TEST.PD.PROT.SRC.3#2", ans.t if ans else 0,
                         f"{ans.name if ans else 'no answer'} to a Request at tCtsSnkRequest"))
        return out + self.checks(mark)

    def src6(self):
        """Get_Sink_Cap instead of the Request: Soft_Reset, then the
        capabilities with MessageID 1."""
        self.tester.fault("rx:Source_Capabilities:send=Get_Sink_Cap@1000:1")
        mark = self.attach_sink(("uut", "Soft_Reset"), 1.0)
        out, _ = self.first_caps(mark, "TEST.PD.PROT.SRC.6#1")
        self.until(mark, "uut", "Source_Capabilities", 0.7, after=self.tester.trace.frames(mark)[-1].t)
        fr = self.tester.trace.frames(mark)
        gsc = first(fr, "partner", "Get_Sink_Cap")
        g = goodcrc_to(fr, gsc) if gsc else None
        soft = first(fr, "uut", "Soft_Reset")
        if g is None or soft is None or soft.end - g.end > T["tProtErrSoftReset"]:
            return out + [F("TEST.PD.PROT.SRC.6#2", soft.t if soft else 0, "no Soft_Reset within "
                            "tProtErrSoftReset of Get_Sink_Cap" + (f" ({ms(soft.end - g.end)})" if soft and g else ""))]
        acc = first(fr, "partner", "Accept", soft.end)
        ga = goodcrc_to(fr, acc) if acc else None
        caps = first(fr, "uut", "Source_Capabilities", soft.end)
        if ga is None or caps is None or caps.msg_id != 1 or caps.t - ga.end > T["tTypeCSinkWaitCap"][1]:
            out.append(F("TEST.PD.PROT.SRC.6#3", caps.t if caps else soft.end,
                         "no Source_Capabilities with MessageID 1 within tTypeCSinkWaitCap of the Accept"
                         + (f" (MessageID {caps.msg_id})" if caps else "")))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#1",))

    def _swap_to_sink(self, *rules):
        """BU.1, then the tester (a DRP sink, Sink_Capabilities with
        Unconstrained Power) sends PR_Swap. Returns (failures, mark, m)."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        self.tester.set("snk_pdos", hex(pd.fixed_snk_pdo(5000, 3000, drp=True, unconstrained=True)))
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500, drp=True)))
        for r in rules:
            self.tester.fault(r)
        m = self.tester.trace.mark()
        self.tester.send("PR_Swap")
        return out, mark, m

    def _uut_ps_rdy_off(self, m, fr, prefix):
        """The UUT's answer to PR_Swap (#1) and its PS_RDY once VBUS is at
        vSafe0V (#2, and for SRC.9 #3 within tPSSourceOff)."""
        out = []
        prs = first(fr, "partner", "PR_Swap")
        ans = self.answer(fr, prs) if prs else None
        if ans is None or ans.name != "Accept":
            return [F(prefix + "#1", ans.t if ans else 0, f"{ans.name if ans else 'no answer'} to PR_Swap, "
                      "Accepts_PR_Swap_As_Src is YES")], None, None
        ga = goodcrc_to(fr, ans)
        ps = first(fr, "uut", "PS_RDY", ans.end)
        off = next((e["t"] for e in self.vbus_events(m, ans.end) if e["mv"] <= pd.V_SAFE0V_MAX), None)
        if ps is None or off is None or ps.t < off or ga is None \
                or ps.t - ga.end > T["tSrcTransition"][1] + T["tSrcSwapStdby"]:
            out.append(F(prefix + "#2", ps.t if ps else ans.end, "no PS_RDY after vSafe0V within tSrcTransition "
                         "+ tSrcSwapStdby of the Accept" + (f" (VBUS 0 at {off}, PS_RDY at {ps.t})" if ps else "")))
        elif self.ours_at(m, ps.t) not in (["Rd", "open"], ["open", "Rd"], ["Rd", "Rd"]):
            out.append(F(prefix + "#2", ps.t, f"PS_RDY while the UUT presents {self.ours_at(m, ps.t)}, not Rd"))
        return out, ga, ps

    def src9(self):
        """PR_Swap both ways: the UUT a source, then a sink, timing of each
        step."""
        out, mark, m = self._swap_to_sink()
        fr = self.until(m, "uut", "Request", 1.5)
        fails, ga, ps = self._uut_ps_rdy_off(m, fr, "TEST.PD.PROT.SRC.9")
        out += fails
        if ps is None:
            return out + self.checks(mark)
        if ps.t - ga.end > T["tPSSourceOff"][0]:
            out.append(F("TEST.PD.PROT.SRC.9#3", ps.t, f"PS_RDY {ms(ps.t - ga.end)} after the Accept"))
        if first(fr, "uut", "Request", ps.end) is None:
            return out + [F("TEST.PD.PROT.SRC.9#4", ps.end, "no Request to the new source")] + self.checks(mark)
        self.tester.wait(m, lambda ev: contract_after(ev, ps.end), 1.0)
        # the tester, now the source, swaps back
        self.tester.set("t_prs_vbus_off_us", T["tSrcTransition"][1])
        self.tester.set("t_prs_ps_rdy_us", T["tPSSourceOff"][0])
        m2 = self.tester.trace.mark()
        self.tester.send("PR_Swap")
        fr = self.until(m2, "uut", "Source_Capabilities", 2.0)
        prs = first(fr, "partner", "PR_Swap")
        ans = self.answer(fr, prs) if prs else None
        if ans is None or ans.name != "Accept":
            return out + [F("TEST.PD.PROT.SRC.9#5", ans.t if ans else 0,
                            f"{ans.name if ans else 'no answer'} to PR_Swap as a sink")] + self.checks(mark)
        tps = first(fr, "partner", "PS_RDY", ans.end)
        g = goodcrc_to(fr, tps) if tps else None
        ups = first(fr, "uut", "PS_RDY", tps.end) if tps else None
        on = next((e["t"] for e in self.vbus_events(m2, tps.end if tps else 0) if e["mv"] >= pd.V_SAFE5V_MIN), None)
        rp = next((e["t"] for e in self.tester.trace.events(m2) if isinstance(e, dict) and e["ev"] == "cc"
                   and tps and e["t"] >= tps.t and any(x.startswith("Rp") for x in e["ours"])), None)
        if rp is None or on is None or rp > on:
            out.append(F("TEST.PD.PROT.SRC.9#6", on or 0, f"Rp at {rp}, vSafe5V at {on}"))
        if ups is None or on is None or ups.t < on:
            out.append(F("TEST.PD.PROT.SRC.9#7", ups.t if ups else 0, "no PS_RDY after vSafe5V"))
        elif g is None or ups.t - g.end > T["tPSSourceOn"][0]:
            out.append(F("TEST.PD.PROT.SRC.9#8", ups.t, f"PS_RDY {ms(ups.t - g.end) if g else '?'} after the "
                         "tester's PS_RDY"))
        caps = first(fr, "uut", "Source_Capabilities", ups.end) if ups else None
        gu = goodcrc_to(fr, ups) if ups else None
        if caps is None or gu is None or not T["tSwapSourceStart"] <= caps.t - gu.end <= T["tFirstSourceCap"]:
            out.append(F("TEST.PD.PROT.SRC.9#9", caps.t if caps else 0, "no Source_Capabilities between "
                         "tSwapSourceStart and tFirstSourceCap" + (f" ({ms(caps.t - gu.end)})" if caps and gu else "")))
        self.tester.wait(m2, lambda ev: contract_after(ev, ups.end if ups else 0), 1.0)
        return out + self.checks(mark)

    def src10(self):
        """PR_Swap, the tester puts VBUS up but sends no PS_RDY: Error
        Recovery within tPSSourceOn."""
        out, mark, m = self._swap_to_sink("tx:PS_RDY:skip:1")
        self.tester.wait(m, lambda ev: False, 1.5)
        fr = self.tester.trace.frames(m)
        fails, ga, ps = self._uut_ps_rdy_off(m, fr, "TEST.PD.PROT.SRC.10")
        out += fails
        if ps is not None:
            g = goodcrc_to(fr, ps)
            er = self.error_recovery(m, ps.end)
            if g is None or er is None or not T["tPSSourceOn"][0] <= er - g.end <= T["tPSSourceOn"][1]:
                out.append(F("TEST.PD.PROT.SRC.10#3", er or ps.end, "no Error Recovery within tPSSourceOn of "
                             "the UUT's PS_RDY" + (f" ({ms(er - g.end)})" if er and g else "")))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))

    def src11(self):
        """An Accept out of the blue in Ready: Soft_Reset."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        m = self.tester.trace.mark()
        self.tester.send("Accept")
        fr = self.until(m, "uut", "Soft_Reset", 0.1)
        acc = first(fr, "partner", "Accept")
        g = goodcrc_to(fr, acc) if acc else None
        soft = first(fr, "uut", "Soft_Reset")
        if g is None or soft is None or soft.end - g.end > T["tProtErrSoftReset"]:
            out.append(F("TEST.PD.PROT.SRC.11#1", soft.t if soft else 0, "no Soft_Reset within tProtErrSoftReset "
                         "of an unexpected Accept" + (f" ({ms(soft.end - g.end)})" if soft and g else "")))
        self.emu.run(0.2)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#1",))

    def src13(self):
        """PR_Swap, no GoodCRC to the UUT's PS_RDY, Rp on: Error Recovery
        within tCtsErrorRecovery of the last PS_RDY."""
        out, mark, m = self._swap_to_sink(f"rx:PS_RDY:silent:{self.n_retry}", "tx:PS_RDY:skip:1")
        self.tester.wait(m, lambda ev: False, 1.2)
        fr = self.tester.trace.frames(m)
        fails, ga, ps = self._uut_ps_rdy_off(m, fr, "TEST.PD.PROT.SRC.13")
        out += fails
        if ps is not None:
            last = sends_of(fr, ps)[-1]
            er = self.error_recovery(m, ps.t)
            if er is None or er - last.end > T["tCtsErrorRecovery"]:
                out.append(F("TEST.PD.PROT.SRC.13#3", er or last.end, "no Error Recovery within "
                             "tCtsErrorRecovery of the last PS_RDY" + (f" ({ms(er - last.end)})" if er else "")))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))

    def src1(self):
        """Get_Source_Cap: Source_Capabilities, then a contract."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        caps = first(self.tester.trace.frames(mark), "uut", "Source_Capabilities")
        if caps is not None:
            out += self._caps_not_the_vifs(caps)
        m = self.tester.trace.mark()
        ans, fr = ask_sink_caps(self, m, 0.06, "Get_Source_Cap")
        if ans is None or ans.name != "Source_Capabilities":
            return out + [F("TEST.PD.PROT.SRC.1#1", ans.t if ans else 0, f"{ans.name if ans else 'nothing'} to "
                            "Get_Source_Cap")] + self.checks(mark)
        self.tester.wait(m, lambda ev: contract_after(ev, ans.end), 1.0)
        return out + self.checks(mark)

    def src7(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        out += dr_swaps(self, source=True)
        self.emu.run(0.2)
        return out + self.checks(mark)

    def src8(self):
        """VCONN_Swap three times with Ra on the non-CC line: to the tester,
        back to the UUT, to the tester with no PS_RDY (the UUT's Hard
        Reset)."""
        P = "TEST.PD.PROT.SRC.8"
        self.tester.set("cable_ma", 5000)
        out, mark = self.tester.bring_up_source_uut(self.REV)  # Ra on the non-CC line
        self.tester.fault("rx:VCONN_Swap:reject")
        wait_ok = self.REV == 2

        def ever_on():
            return any(isinstance(e, dict) and e["ev"] == "cc" and e["vconn"] for e in self.tester.trace.events(mark))

        def to_tester(check):
            ans, fr, fails = swap_request(self, "VCONN_Swap", check, T["tVCONNSwapWait"], wait_ok)
            if fails:
                return fails, None, fr
            fails, go = vconn_answer(self, ans, check, False, ever_on())
            return fails, (ans if go else None), fr

        def done(fails):
            self.emu.run(0.3)
            return out + fails + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

        m = self.tester.trace.mark()
        fails, acc, _ = to_tester(P + "#1")
        if acc is None:
            return done(fails)
        fr = self.until(m, "partner", "PS_RDY", 0.1, after=acc.end)
        ps = first(fr, "partner", "PS_RDY", acc.end)
        g = goodcrc_to(fr, ps) if ps else None
        if g is None:
            return done(fails + [F(P + "#2", 0, "no PS_RDY of the tester's through")])
        self.emu.run(T["tVCONNSourceOff"] / 1e6 + 0.01)
        ours, _, non_cc = vconn_at(self, mark, g.end + T["tVCONNSourceOff"])
        if ours:
            fails.append(F(P + "#2", g.end, f"the UUT's VCONN still on (pins {ours}) tVCONNSourceOff after PS_RDY"))
        # back to the UUT
        ans, fr, f3 = swap_request(self, "VCONN_Swap", P + "#3", T["tVCONNSwapWait"])
        fails += f3
        if f3:
            return done(fails)
        f3, go = vconn_answer(self, ans, P + "#3", True, False)
        fails += f3
        if not go:
            return done(fails)
        ga = goodcrc_to(fr, ans)
        self.tester.wait(m, lambda ev: first(self.frames_of(ev), "uut", "PS_RDY", ans.end) is not None, 0.1)
        fr = self.tester.trace.frames(m)
        ups = first(fr, "uut", "PS_RDY", ans.end)
        if ga is None or ups is None or ups.t - ga.end > T["tVCONNSourceOn"]:
            return done(fails + [F(P + "#4", ups.t if ups else ans.end, "no PS_RDY within tVCONNSourceOn of the "
                                   "Accept" + (f" ({ms(ups.t - ga.end)})" if ups and ga else ""))])
        self.emu.run(0.05)
        # to the tester again, its PS_RDY held off
        self.tester.fault("tx:PS_RDY:skip:1")
        f6, acc, fr = to_tester(P + "#6")
        fails += f6
        if acc is None:
            return done(fails)
        ga = goodcrc_to(fr, acc)
        self.tester.wait(m, lambda ev: first(self.frames_of(ev), "uut", "Hard_Reset", acc.end) is not None, 0.3)
        hr = first(self.tester.trace.frames(m), "uut", "Hard_Reset", acc.end)
        lo, hi = T["tVCONNSourceTimeout"] if self.REV == 3 else (T["tVCONNSourceOn"], 10 ** 9)
        if ga is None or hr is None or not lo <= hr.t - ga.end <= hi:
            fails.append(F(P + "#7", hr.t if hr else acc.end, "no Hard Reset " + (
                "within tVCONNSourceTimeout" if self.REV == 3 else "after tVCONNSourceOn") + " of the Accept with "
                "no PS_RDY" + (f" ({ms(hr.t - ga.end)})" if hr and ga else "")))
        return done(fails)

    def src12(self):
        """Get_Sink_Cap: a DRP answers Sink_Capabilities."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        ans, _ = ask_sink_caps(self)
        if ans is None or ans.name != "Sink_Capabilities":
            out.append(F("TEST.PD.PROT.SRC.12#1", ans.t if ans else 0, f"{ans.name if ans else 'nothing'} to "
                         "Get_Sink_Cap, PD_Port_Type is DRP"))
        self.emu.run(0.1)
        return out + self.checks(mark)

    def all1(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all1_after_bring_up(self, mark, source=True)

    def all3(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all34_after_bring_up(self, mark, source=True, reset="Soft_Reset")

    def all4(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all34_after_bring_up(self, mark, source=True, reset="Hard_Reset")

    def all5(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all5_after_bring_up(self, mark, source=True)

    def all2(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all2_after_bring_up(self, mark, source=True)

    def all3_1(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all3_1_after_bring_up(self, mark, source=True)


def all2_after_bring_up(case, mark, source):
    """TEST.PD.PROT.ALL.2 from a contract: no GoodCRC to the answer to
    Get_Sink_Cap, Soft_Reset; again, and no GoodCRC to the Soft_Reset
    either: Hard Reset."""
    tst, out = case.tester, []
    retries = case.n_retry
    answers = ("Sink_Capabilities",) if not source else ("Sink_Capabilities", "Not_Supported", "Reject")
    for half in (1, 2):
        tst.fault("clear")
        for name in answers:
            tst.fault(f"rx:{name}:no_goodcrc:{retries}")
        if half == 2:
            tst.fault(f"rx:Soft_Reset:no_goodcrc:{retries}")
        m = tst.trace.mark()
        tst.send("Get_Sink_Cap")
        fr = case.until(m, "uut", "Soft_Reset" if half == 1 else "Hard_Reset", 0.5)
        req = first(fr, "partner", "Get_Sink_Cap")
        ans = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC" and req and f.t > req.end), None)
        if half == 1:
            c_ans, c_retry, c_soft = ("#3", "#5", "#9") if source else ("#2", "#5", "#7")
        else:
            c_ans, c_retry, c_soft = ("#13" if source else "#12"), "#15", "#17"
        if ans is None or ans.name not in answers:
            out.append(F("TEST.PD.PROT.ALL.2" + c_ans, ans.t if ans else 0,
                         f"{ans.name if ans else 'no answer'} to Get_Sink_Cap"))
            return out
        sends = sends_of(fr, ans)
        out += retry_problems(sends, "TEST.PD.PROT.ALL.2" + c_retry, retries)
        soft = first(fr, "uut", "Soft_Reset", sends[-1].end)
        if soft is None or not (T["tReceive"][0] <= soft.t - sends[-1].end
                                and soft.end - sends[-1].end <= T["tReceive"][1] + T["tSoftReset"]):
            out.append(F("TEST.PD.PROT.ALL.2" + c_soft, soft.t if soft else sends[-1].end,
                         "no Soft_Reset in [tReceive min, tReceive max + tSoftReset max] after the last "
                         + ans.name + (f" ({ms(soft.end - sends[-1].end)})" if soft else "")))
            return out
        if half == 1:
            tst.wait(m, lambda ev: contract_after(ev, soft.end), 1.0)
            want, check = ("Source_Capabilities", "#10") if source else ("Request", "#8")
            if first(tst.trace.frames(m), "uut", want, soft.end) is None:
                out.append(F("TEST.PD.PROT.ALL.2" + check, soft.end, f"no {want} after the Soft_Reset"))
            case.emu.run(0.1)
        else:
            softs = sends_of(fr, soft)
            out += retry_problems(softs, "TEST.PD.PROT.ALL.2#18", retries)
            hr = first(fr, "uut", "Hard_Reset", softs[-1].end)
            if hr is None or hr.t - softs[-1].end > T["tHardReset"] + T["tReceive"][1]:
                out.append(F("TEST.PD.PROT.ALL.2#19", hr.t if hr else softs[-1].end,
                             "no Hard Reset within tHardReset + tReceive max of the last Soft_Reset"
                             + (f" ({ms(hr.t - softs[-1].end)})" if hr else "")))
    tst.fault("clear")
    return out + case.checks(mark, allow=("COMMON.CHECK.PD.5",))


def answers_to_get_sink_cap(source):
    return ("Sink_Capabilities", "Not_Supported", "Reject") if source else ("Sink_Capabilities",)


def ask_sink_caps(case, m=None, timeout=0.05, msg="Get_Sink_Cap"):
    """`msg` (Get_Sink_Cap) from the tester; the UUT's answer (or None) and
    the frames."""
    m = case.tester.trace.mark() if m is None else m
    case.tester.send(msg)
    case.tester.wait(m, lambda ev: any(f.sender == "uut" and f.name not in ("GoodCRC",)
                                       for f in case.frames_of(ev)), timeout)
    fr = case.tester.trace.frames(m)
    req = first(fr, "partner", msg)
    return (case.answer(fr, req) if req else None), fr


def swap_request(case, msg, check, wait_us, wait_ok=True):
    """The tester sends `msg`; to a Wait it sends it again every wait_us +
    tCtsWait, nCtsWaitCount times. Returns (the UUT's last answer or None,
    the frames since the first send, failures)."""
    m = case.tester.trace.mark()
    for _ in range(1 + pd.N["nCtsWaitCount"]):
        ans, _ = ask_sink_caps(case, None, 0.06, msg)
        if ans is None or ans.name != "Wait":
            return ans, case.tester.trace.frames(m), []
        if not wait_ok:
            return ans, case.tester.trace.frames(m), [F(check, ans.t, f"Wait to {msg}")]
        case.emu.run((wait_us + T["tCtsWait"]) / 1e6)
    return ans, case.tester.trace.frames(m), [F(check, ans.t, f"Wait to {msg} {pd.N['nCtsWaitCount']} times")]


def dr_swaps(case, source):
    """TEST.PD.PROT.SRC.7 / SNK.10 from a contract: DR_Swap from the tester
    (which rejects the UUT's), the UUT's answer against the VIF; then back."""
    test = "TEST.PD.PROT.SRC.7" if source else "TEST.PD.PROT.SNK.10"
    tst, vif, out = case.tester, case.vif, []
    tst.fault("rx:DR_Swap:reject")
    either = vif.get("DR_Swap_To_UFP_Supported") or vif.get("DR_Swap_To_DFP_Supported")
    for i, to in enumerate(("UFP", "DFP") if source else ("DFP", "UFP")):
        check = f"{test}#{i + 1}"
        ok = vif.get(f"DR_Swap_To_{to}_Supported")
        ans, fr, fails = swap_request(case, "DR_Swap", check, T["tDRSwapWait"])
        if fails:
            return out + fails
        name = ans.name if ans else "no answer"
        if (name == "Accept") != bool(ok) or (name == "Not_Supported" and (case.REV == 2 or either)) \
                or name not in ("Accept", "Reject", "Not_Supported"):
            return out + [F(check, ans.t if ans else 0, f"{name} to DR_Swap to {to}, DR_Swap_To_{to}_Supported "
                            f"is {'YES' if ok else 'NO'}")]
        if name != "Accept":
            return out
        case.emu.run(0.05)
    return out


def vconn_at(case, mark, t):
    """(the UUT's VCONN pins as a mask, the tester's VCONN, the UUT's
    non-CC pin as a mask) at t."""
    cc = [e for e in case.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "cc" and e["t"] <= t]
    if not cc:
        return 0, False, 0
    e = cc[-1]
    on_cc = [i for i in (0, 1) if e["theirs"][i] not in ("open", "Ra")]
    return e["vconn"], e["partner_vconn"], (2 >> on_cc[0]) if len(on_cc) == 1 else 0


def vconn_answer(case, ans, check, to_on, ever_on):
    """The UUT's answer to VCONN_Swap against the VIF: to turn VCONN on
    (to_on) or off. Failures, and whether the swap goes on."""
    ok = case.vif.get("VCONN_Swap_To_On_Supported" if to_on else "VCONN_Swap_To_Off_Supported")
    field = "VCONN_Swap_To_On_Supported" if to_on else "VCONN_Swap_To_Off_Supported"
    name = ans.name if ans else "no answer"
    t = ans.t if ans else 0
    if name == "Accept":
        return ([] if ok else [F(check, t, f"Accept to VCONN_Swap, {field} is NO")]), True
    if name not in ("Reject", "Not_Supported", "Wait"):
        return [F(check, t, f"{name} to VCONN_Swap")], False
    why = f"{name} to VCONN_Swap, {field} is {'YES' if ok else 'NO'}"
    if to_on:
        bad = ok or name == "Not_Supported"
    elif name == "Reject":
        bad = case.REV == 3 or ok
    else:  # Not_Supported
        bad = case.REV == 2 or ok or ever_on
    return ([F(check, t, why)] if bad else []), False


def all1_after_bring_up(case, mark, source):
    """TEST.PD.PROT.ALL.1 from a contract: GoodCRC with a bad CRC, then
    with a wrong MessageID, then a new AMS 35 us after a bad GoodCRC."""
    tst, out = case.tester, []
    answers = answers_to_get_sink_cap(source)
    retries = case.n_retry
    c1, c2 = ("#3", "#8") if source else ("#2", "#7")
    # a GoodCRC with a bad CRC: one retry, then a good GoodCRC
    for a in answers:
        tst.fault(f"rx:{a}:goodcrc_bad_crc:1")
    m = tst.trace.mark()
    ans, fr = ask_sink_caps(case, m)
    case.emu.run(0.02)
    fr = tst.trace.frames(m)
    if ans is None or ans.name not in answers:
        return out + [F("TEST.PD.PROT.ALL.1" + c1, ans.t if ans else 0,
                        f"{ans.name if ans else 'no answer'} to Get_Sink_Cap")]
    out += retry_problems(sends_of(fr, ans), "TEST.PD.PROT.ALL.1#5", 2)
    # GoodCRCs with the next MessageID: nRetryCount retries
    tst.fault("clear")
    for a in answers:
        tst.fault(f"rx:{a}:goodcrc_bad_id:{retries}")
    m = tst.trace.mark()
    ans, fr = ask_sink_caps(case, m)
    case.until(m, "uut", "Soft_Reset", 0.05)
    fr = tst.trace.frames(m)
    if ans is None or ans.name not in answers:
        return out + [F("TEST.PD.PROT.ALL.1" + c2, ans.t if ans else 0,
                        f"{ans.name if ans else 'no answer'} to Get_Sink_Cap")]
    out += retry_problems(sends_of(fr, ans), "TEST.PD.PROT.ALL.1#10", retries)
    tst.fault("clear")
    tst.wait(m, lambda ev: contract_after(ev, ans.end), 1.0)
    case.emu.run(0.05)
    # Get_Source_Cap 35 us after a bad GoodCRC: no retry, Soft_Reset
    for a in answers:
        tst.fault(f"rx:{a}:goodcrc_bad_crc:1")
        tst.fault(f"rx:{a}:send=Get_Source_Cap@35:1")
    m = tst.trace.mark()
    ans, fr = ask_sink_caps(case, m)
    case.until(m, "uut", "Soft_Reset", 0.05)
    case.emu.run(0.025)
    fr = tst.trace.frames(m)
    gsc = first(fr, "partner", "Get_Source_Cap")
    if ans is not None and gsc is not None and any(f.t > gsc.end for f in sends_of(fr, ans)):
        out.append(F("TEST.PD.PROT.ALL.1#11", gsc.end, f"{ans.name} retried after Get_Source_Cap"))
    if first(fr, "uut", "Soft_Reset") is None:
        out.append(F("TEST.PD.PROT.ALL.1#12", gsc.end if gsc else 0, "no Soft_Reset after the AMS was interrupted"))
    tst.fault("clear")
    tst.wait(m, lambda ev: contract_after(ev, gsc.end if gsc else 0), 1.0)
    return out + case.checks(mark, allow=("COMMON.CHECK.PD.5#1",))


def all34_after_bring_up(case, mark, source, reset):
    """TEST.PD.PROT.ALL.3 (reset Soft_Reset) and ALL.4 (Hard_Reset) from a
    contract: Get_Sink_Cap until the UUT's answer has MessageID 0, the reset
    tInterFrameGap after its GoodCRC, then the contract again and the
    MessageIDs (ALL.4: a repeated one is ignored)."""
    tst, out = case.tester, []
    answers = answers_to_get_sink_cap(source)
    test = "TEST.PD.PROT.ALL.3" if reset == "Soft_Reset" else "TEST.PD.PROT.ALL.4"
    c_ans = ("#3" if source else "#2")
    for _ in range(9):
        ans, fr = ask_sink_caps(case)
        if ans is None or ans.name not in answers:
            return out + [F(test + c_ans, ans.t if ans else 0, f"{ans.name if ans else 'no answer'} to Get_Sink_Cap")]
        if ans.msg_id == 7:
            break
        case.emu.run(0.005)
    for a in answers:
        tst.fault(f"rx:{a}:send={reset}@{T['tInterFrameGap']}:1")
    m = tst.trace.mark()
    ans, _ = ask_sink_caps(case, m)
    if reset == "Soft_Reset":
        fr = case.until(m, "uut", "Accept", 0.05)
        acc = first(fr, "uut", "Accept")
        if ans is None or ans.msg_id != 0 or acc is None or acc.msg_id != 0:
            out.append(F(test + "#4", acc.t if acc else 0, f"answer MessageID {ans.msg_id if ans else None}, "
                         f"Accept to Soft_Reset {acc.msg_id if acc else 'none'}"))
        after = acc.end if acc else 0
    else:
        hr = case.until(m, "partner", "Hard_Reset", 0.05)
        after = first(hr, "partner", "Hard_Reset").end if first(hr, "partner", "Hard_Reset") else 0
    tst.fault("clear")
    if source:
        fr = case.until(m, "uut", "Source_Capabilities", 1.5, after=after)
        caps = first(fr, "uut", "Source_Capabilities", after)
        if reset == "Soft_Reset":
            g = goodcrc_to(fr, acc) if acc else None
            if caps is None or g is None or caps.t - g.end > T["tFirstSourceCap"]:
                out.append(F(test + "#6", caps.t if caps else after, "no Source_Capabilities within tFirstSourceCap "
                             "of the Accept"))
        else:
            vb = case.vbus_events(m, after)
            low = next((e["t"] for e in vb if e["mv"] <= pd.V_SAFE0V_MAX), None)
            up = next((e["t"] for e in vb if low is not None and e["t"] > low and e["mv"] >= pd.V_SAFE5V_MIN), None)
            if low is None or up is None:
                out.append(F(test + "#5", after, f"VBUS to vSafe0V at {low}, back to vSafe5V at {up}"))
            elif caps is None or caps.t - up > T["tFirstSourceCap"]:
                out.append(F(test + "#6", caps.t if caps else up, "no Source_Capabilities within tFirstSourceCap"))
    else:
        fr = case.until(m, "uut", "Request", 1.5, after=after)
        if first(fr, "uut", "Request", after) is None:
            out.append(F(test + ("#5" if reset == "Soft_Reset" else "#4"), after, "no Request after the reset"))
    tst.wait(m, lambda ev: contract_after(ev, after), 1.0)
    case.emu.run(0.05)
    if reset == "Soft_Reset":
        ans, _ = ask_sink_caps(case)
        if ans is None or ans.name not in answers:
            out.append(F(test + ("#9" if source else "#8"), ans.t if ans else 0,
                         f"{ans.name if ans else 'no answer'} to Get_Sink_Cap after the reset"))
        return out + case.checks(mark, allow=("COMMON.CHECK.PD.5#1",))
    ans, _ = ask_sink_caps(case)
    if ans is None or ans.name not in answers:
        out.append(F(test + ("#10" if source else "#9"), ans.t if ans else 0,
                     f"{ans.name if ans else 'no answer'} to Get_Sink_Cap after the Hard Reset"))
    case.emu.run(0.005)
    tst.fault("tx:Get_Sink_Cap:bad_id:1")
    m = tst.trace.mark()
    tst.send("Get_Sink_Cap")
    case.emu.run(0.03)
    rep = [f for f in tst.trace.frames(m) if f.sender == "uut" and f.name != "GoodCRC"]
    if rep:
        out.append(F(test + "#11", rep[0].t, f"{rep[0].name} to a repeated MessageID"))
    ans, _ = ask_sink_caps(case)
    if ans is None or ans.name not in answers:
        out.append(F(test + ("#14" if source else "#13"), ans.t if ans else 0,
                     f"{ans.name if ans else 'no answer'} to Get_Sink_Cap with the next MessageID"))
    return out + case.checks(mark)


def all5_after_bring_up(case, mark, source):
    """TEST.PD.PROT.ALL.5: a control message of reserved type 0x1F gets
    Not_Supported (Reject at revision 2.0)."""
    tst = case.tester
    m = tst.trace.mark()
    rev = pd.REV3 if case.REV == 3 else pd.REV2
    hdr = (0x1F if case.REV == 3 else 0x0E) | (rev << 6) | ((0 if source else 1) << 5) | ((0 if source else 1) << 8)
    tst.send(hex(hdr))
    case.emu.run(0.03)
    fr = tst.trace.frames(m)
    ans = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC"), None)
    out = []
    if ans is None or ans.name != case.not_supported:
        out.append(F("TEST.PD.PROT.ALL.5#2", ans.t if ans else 0,
                     f"{ans.name if ans else 'no answer'} to a reserved control message"))
    return out + case.checks(mark)


def contract_after(events, t):
    return pd.Tester._contract([e for e in events if isinstance(e, pd.Frame) and e.t >= t])


def all3_1_after_bring_up(case, mark, source):
    """TEST.PD.PROT.ALL3.1 from a contract: Get_Status."""
    tst, out = case.tester, []
    m = tst.trace.mark()
    tst.send("Get_Status")
    tst.wait(m, lambda ev: any(f.sender == "uut" and f.name in ("Status", "Not_Supported")
                               for f in case.frames_of(ev)), 0.1)
    fr = tst.trace.frames(m)
    ans = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC"), None)
    if ans is None or ans.name not in ("Status", "Not_Supported"):
        return out + [F("TEST.PD.PROT.ALL3.1#3", ans.t if ans else 0,
                        f"{ans.name if ans else 'no answer'} to Get_Status")]
    if ans.name == "Status":
        bad = pd.sdb_problems(ans.data_block, source, case.vif.src_pdos, cable_5a=False)
        if bad:
            out.append(F("TEST.PD.PROT.ALL3.1#4", ans.t, "; ".join(bad)))
    return out + case.checks(mark)


@with_gaps
class UutSinkTest(CtsCase):
    """The UUT as the sink."""

    ROLE = "sink"
    SCENARIOS = {"BU.2": "bu2", "SNK.3": "snk3", "SNK.4": "snk4", "SNK.5": "snk5", "SNK.6": "snk6",
                 "SNK.7": "snk7", "SNK.8": "snk8", "SNK.9": "snk9", "SNK.12": "snk12", "SNK.13": "snk13",
                 "SNK.14": "snk14", "SNK3.4": "snk3_4",
                 "SNK.1": "snk1", "SNK.2": "snk2", "SNK.10": "snk10", "SNK.11": "snk11",
                 "ALL.1/snk": "all1", "ALL.2/snk": "all2", "ALL.3/snk": "all3", "ALL.4/snk": "all4",
                 "ALL.5/snk": "all5", "ALL3.1/snk": "all3_1"}

    def bu2(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        return out + self.checks(mark)

    def _ask(self, msg, want, check):
        """BU.2, SinkTxNG, `msg` from the tester: `want` back."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        ans, _ = ask_sink_caps(self, None, 0.06, msg)
        if ans is None or ans.name != want:
            out.append(F(check, ans.t if ans else 0, f"{ans.name if ans else 'nothing'} to {msg}, PD_Port_Type "
                         "is DRP"))
        self.emu.run(0.1)
        return out + self.checks(mark)

    def snk1(self):
        return self._ask("Get_Sink_Cap", "Sink_Capabilities", "TEST.PD.PROT.SNK.1#1")

    def snk2(self):
        return self._ask("Get_Source_Cap", "Source_Capabilities", "TEST.PD.PROT.SNK.2#1")

    def snk10(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        out += dr_swaps(self, source=False)
        self.emu.run(0.2)
        return out + self.checks(mark)

    def snk11(self):
        """The tester (the VCONN source) sends VCONN_Swap with Ra on the
        UUT's non-CC line: the UUT takes VCONN; then gives it back."""
        P = "TEST.PD.PROT.SNK.11"
        self.tester.set("emarker", 1)
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()

        def done(fails):
            self.emu.run(0.2)
            return out + fails + self.checks(mark)

        ours, _, non_cc = vconn_at(self, mark, 10 ** 12)
        fails = [F(P + "#1", 0, f"the UUT's VCONN on (pins {ours}) before any swap")] if ours else []
        m = self.tester.trace.mark()
        ans, fr, f2 = swap_request(self, "VCONN_Swap", P + "#2", T["tVCONNSwapWait"])
        if f2:
            return done(fails + f2)
        f2, go = vconn_answer(self, ans, P + "#2", True, False)
        fails += f2
        if not go:
            return done(fails)
        self.tester.wait(m, lambda ev: first(self.frames_of(ev), "uut", "PS_RDY", ans.end) is not None, 0.25)
        ups = first(self.tester.trace.frames(m), "uut", "PS_RDY", ans.end)
        if ups is None:
            return done(fails + [F(P + "#3", ans.end, "no PS_RDY after the Accept")])
        ours, _, non_cc = vconn_at(self, mark, ups.t)
        if not ours & non_cc:
            fails.append(F(P + "#4", ups.t, f"PS_RDY, the UUT's VCONN on pins {ours}, not the non-CC one"))
        self.emu.run(0.05)
        ans, fr, f5 = swap_request(self, "VCONN_Swap", P + "#5", T["tVCONNSwapWait"])
        if f5:
            return done(fails + f5)
        if ans is None or ans.name != "Accept":
            off = self.vif.get("VCONN_Swap_To_Off_Supported")
            if self.REV == 3 or off:
                fails.append(F(P + "#5", ans.t if ans else 0, f"{ans.name if ans else 'nothing'} to VCONN_Swap, "
                               f"VCONN_Swap_To_Off_Supported is {'YES' if off else 'NO'}"))
            return done(fails)
        fr = self.until(m, "partner", "PS_RDY", 0.1, after=ans.end)
        ps = first(fr, "partner", "PS_RDY", ans.end)
        g = goodcrc_to(fr, ps) if ps else None
        if g is None:
            return done(fails + [F(P + "#6", ans.end, "no PS_RDY of the tester's through")])
        self.emu.run(T["tVCONNSourceOff"] / 1e6 + 0.01)
        ours, _, _ = vconn_at(self, mark, g.end + T["tVCONNSourceOff"])
        if ours:
            fails.append(F(P + "#6", g.end, f"the UUT's VCONN still on (pins {ours}) tVCONNSourceOff after PS_RDY"))
        return done(fails)

    def snk4(self):
        """Hard Reset, VBUS cycled, no capabilities: the UUT's Hard Reset
        within tTypeCSinkWaitCap of vSafe5V (a warning in the CTS)."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        m = self.tester.trace.mark()
        self.tester.fault("tx:Source_Capabilities:skip")
        self.tester.send("Hard_Reset")
        fr = self.until(m, "uut", "Hard_Reset", 2.0)
        ours = first(fr, "partner", "Hard_Reset")
        hr = first(fr, "uut", "Hard_Reset")
        low = next((e["t"] for e in self.tester.trace.events(m) if isinstance(e, dict) and e["ev"] == "vbus"
                    and e["mv"] <= pd.V_SAFE0V_MAX), None)
        up = self.vbus_up(m, low) if low is not None else None
        if ours is None or up is None or hr is None:
            out.append(F("TEST.PD.PROT.SNK.4#1", 0, f"Hard Reset sent {ours is not None}, VBUS back {up}, "
                         f"the UUT's Hard Reset {hr.t if hr else None}"))
        elif not T["tTypeCSinkWaitCap"][0] <= hr.t - up <= T["tTypeCSinkWaitCap"][1]:
            out.append(F("TEST.PD.PROT.SNK.4#1", hr.t, f"Hard Reset {ms(hr.t - up)} after vSafe5V"))
        self.tester.fault("clear")
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def _new_caps(self, *rules):
        """From a contract: SinkTxNG, one PDO 5 V 500 mA source only, the
        rules; the partner sends its capabilities again."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500)))
        for r in rules:
            self.tester.fault(r)
        m = self.tester.trace.mark()
        self.tester.send("Source_Capabilities")
        return out, mark, m

    def snk6(self):
        """No answer to the Request: the UUT's Hard Reset."""
        out, mark, m = self._new_caps("rx:Request:ignore:1")
        fr = self.until(m, "uut", "Hard_Reset", 0.3)
        req = first(fr, "uut", "Request")
        if req is None:
            return out + [F("TEST.PD.PROT.SNK.6#1", 0, "no Request")]
        g = goodcrc_to(fr, req)
        hr = first(fr, "uut", "Hard_Reset", req.end)
        if g is None or hr is None:
            out.append(F("TEST.PD.PROT.SNK.6#1", req.end, "no Hard Reset"))
        elif not T["tSenderResponse"][0] <= hr.end - g.end <= T["tSenderResponse"][1] + T["tSendHardReset"]:
            out.append(F("TEST.PD.PROT.SNK.6#1", hr.t, f"Hard Reset {ms(hr.end - g.end)} after the GoodCRC "
                         "to the Request"))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def snk7(self):
        """Accept, no PS_RDY: the UUT's Hard Reset after tPSTransition."""
        out, mark, m = self._new_caps("tx:PS_RDY:skip:1")
        fr = self.until(m, "uut", "Hard_Reset", 0.8)
        req = first(fr, "uut", "Request")
        if req is None:
            return out + [F("TEST.PD.PROT.SNK.7#1", 0, "no Request")]
        acc = first(fr, "partner", "Accept", req.end)
        g = goodcrc_to(fr, acc) if acc else None
        hr = first(fr, "uut", "Hard_Reset", req.end)
        if g is None or hr is None:
            out.append(F("TEST.PD.PROT.SNK.7#2", req.end, "no Hard Reset"))
        elif not T["tPSTransition"][0] <= hr.t - g.end <= T["tPSTransition"][1]:
            out.append(F("TEST.PD.PROT.SNK.7#2", hr.t, f"Hard Reset {ms(hr.t - g.end)} after the GoodCRC to the "
                         "Accept"))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def snk3_4(self):
        """SinkTxNG, Get_Sink_Cap, no GoodCRC to the Sink_Capabilities:
        Soft_Reset all the same."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        self.tester.fault(f"rx:Sink_Capabilities:no_goodcrc:{self.n_retry}")
        m = self.tester.trace.mark()
        self.tester.send("Get_Sink_Cap")
        fr = self.until(m, "uut", "Soft_Reset", 0.3)
        caps = first(fr, "uut", "Sink_Capabilities")
        soft = first(fr, "uut", "Soft_Reset")
        if caps is None or soft is None:
            return out + [F("TEST.PD.PROT.SNK3.4#1", 0, "no Sink_Capabilities, or no Soft_Reset after them")]
        last = sends_of(fr, caps)[-1]
        if soft.end - last.end > T["tReceive"][1] + T["tSoftReset"]:
            out.append(F("TEST.PD.PROT.SNK3.4#1", soft.t, f"Soft_Reset {ms(soft.end - last.end)} after the last "
                         "Sink_Capabilities"))
        self.emu.run(0.3)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#1",))

    def _hard_reset_late_caps(self, *rules, **settings):
        """BU.2, then a Hard Reset; Rp default, one PDO 5 V 500 mA source
        only, the capabilities just before tTypeCSinkWaitCap min after
        vSafe5V. Returns (failures, mark, m)."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.tester.set("rp", "default")
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500)))
        self.tester.set("t_first_caps_us", T["tTypeCSinkWaitCap"][0] - 10 * pd.MS)
        for name, value in settings.items():
            self.tester.set(name, value)
        for r in rules:
            self.tester.fault(r)
        m = self.tester.trace.mark()
        self.tester.send("Hard_Reset")
        return out, mark, m

    def snk3(self):
        """Capabilities just before tTypeCSinkWaitCap min after a Hard
        Reset: no Hard Reset from the UUT, a Request."""
        out, mark, m = self._hard_reset_late_caps(t_caps_retry_us=T["tTypeCSendSourceCap"][0])
        fr = self.until(m, "uut", "Request", 2.0)
        hr = first(fr, "uut", "Hard_Reset")
        if hr is not None:
            out.append(F("TEST.PD.PROT.SNK.3#1", hr.t, "the UUT sent Hard Reset"))
        if first(fr, "uut", "Request") is None:
            out.append(F("TEST.PD.PROT.SNK.3#2", 0, "no Request"))
        self.tester.wait(m, lambda ev: pd.Tester._contract(self.frames_of(ev)), 1.0)
        return out + self.checks(mark)

    def snk5(self):
        """Accept at tCtsSrcAccept after the GoodCRC to the Request: no Hard
        Reset within tCtsSenderResponse."""
        out, mark, m = self._new_caps(f"rx:Request:send=answer@{self.t_cts_src_accept - 1100}:1")
        fr = self.until(m, "uut", "Hard_Reset", 0.2)
        req = first(fr, "uut", "Request")
        if req is None:
            return out + [F("TEST.PD.PROT.SNK.5#1", 0, "no Request")]
        g = goodcrc_to(fr, req)
        hr = first(fr, "uut", "Hard_Reset", req.end)
        if hr is not None and g is not None and hr.t - g.end <= T["tCtsSenderResponse"]:
            out.append(F("TEST.PD.PROT.SNK.5#1", hr.t, f"Hard Reset {ms(hr.t - g.end)} after the GoodCRC to "
                         "the Request"))
        self.tester.wait(m, lambda ev: contract_after(ev, req.end), 1.0)
        return out + self.checks(mark)

    def snk8(self):
        """Get_Sink_Cap at tReceiverResponse instead of Accept: Soft_Reset,
        then a Request again."""
        out, mark, m = self._hard_reset_late_caps(f"rx:Request:send=Get_Sink_Cap@{T['tReceiverResponse']}:1")
        fr = self.until(m, "uut", "Soft_Reset", 2.0)
        req = first(fr, "uut", "Request")
        if req is None:
            return out + [F("TEST.PD.PROT.SNK.8#1", 0, "no Request")] + self.checks(mark, allow=("COMMON.CHECK.PD.5",))
        gsc = first(fr, "partner", "Get_Sink_Cap", req.end)
        g = goodcrc_to(fr, gsc) if gsc else None
        soft = first(fr, "uut", "Soft_Reset", req.end)
        if g is None or soft is None or soft.end - g.end > T["tProtErrSoftReset"]:
            out.append(F("TEST.PD.PROT.SNK.8#2", soft.t if soft else req.end, "no Soft_Reset within "
                         "tProtErrSoftReset of Get_Sink_Cap" + (f" ({ms(soft.end - g.end)})" if soft and g else "")))
            return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))
        fr = self.until(m, "uut", "Request", 1.0, after=soft.end)
        if first(fr, "uut", "Request", soft.end) is None:
            out.append(F("TEST.PD.PROT.SNK.8#3", soft.end, "no Request after the Soft_Reset"))
        self.tester.wait(m, lambda ev: contract_after(ev, soft.end), 1.0)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#1",))

    def snk9(self):
        """Get_Sink_Cap at tSrcTransReq after the Accept instead of PS_RDY:
        Hard Reset within tCtsHardReset."""
        out, mark, m = self._hard_reset_late_caps("tx:PS_RDY:replace=Get_Sink_Cap:1", t_ps_rdy_us=T["tSrcTransReq"])
        fr = self.until(m, "uut", "Hard_Reset", 2.5, after=self.tester.trace.frames(m)[0].end
                        if self.tester.trace.frames(m) else 0)
        req = first(fr, "uut", "Request")
        if req is None:
            return out + [F("TEST.PD.PROT.SNK.9#1", 0, "no Request")] + self.checks(mark, allow=("COMMON.CHECK.PD.5",))
        gsc = first(fr, "partner", "Get_Sink_Cap", req.end)
        g = goodcrc_to(fr, gsc) if gsc else None
        hr = first(fr, "uut", "Hard_Reset", req.end)
        if g is None or hr is None or hr.end - g.end > T["tCtsHardReset"]:
            out.append(F("TEST.PD.PROT.SNK.9#2", hr.t if hr else req.end, "no Hard Reset within tCtsHardReset of "
                         "Get_Sink_Cap in the transition" + (f" ({ms(hr.end - g.end)})" if hr and g else "")))
        self.emu.run(1.0)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))

    def _uut_accepts_pr_swap(self, fr, prefix):
        prs = first(fr, "partner", "PR_Swap")
        ans = self.answer(fr, prs) if prs else None
        if ans is None or ans.name != "Accept":
            return [F(prefix + "#1", ans.t if ans else 0, f"{ans.name if ans else 'no answer'} to PR_Swap, "
                      "Accepts_PR_Swap_As_Snk is YES")], None
        return [], ans

    def snk12(self):
        """PR_Swap, VBUS off, the tester keeps Rp and sends no PS_RDY:
        Error Recovery between tPSSourceOff min and max."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        self.tester.set("t_prs_vbus_off_us", T["tSrcTransition"][1])
        self.tester.fault("tx:PS_RDY:skip:1")
        m = self.tester.trace.mark()
        self.tester.send("PR_Swap")
        self.tester.wait(m, lambda ev: False, 1.2)
        fr = self.tester.trace.frames(m)
        fails, acc = self._uut_accepts_pr_swap(fr, "TEST.PD.PROT.SNK.12")
        out += fails
        if acc is not None:
            g = goodcrc_to(fr, acc)
            er = self.error_recovery(m, acc.end)
            if g is None or er is None or not T["tPSSourceOff"][0] <= er - g.end <= T["tPSSourceOff"][1]:
                out.append(F("TEST.PD.PROT.SNK.12#2", er or acc.end, "no Error Recovery within tPSSourceOff of "
                             "the Accept" + (f" ({ms(er - g.end)})" if er and g else "")))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))

    def snk13(self):
        """PR_Swap with the tester's PS_RDY at tPSSourceOff min: the UUT a
        source in time; then no Request to its capabilities: Hard Reset."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        self.tester.set("t_prs_vbus_off_us", T["tSrcTransition"][1])
        self.tester.set("t_prs_ps_rdy_us", T["tPSSourceOff"][0])
        m = self.tester.trace.mark()
        self.tester.send("PR_Swap")
        fr = self.until(m, "partner", "Request", 2.0)
        fails, acc = self._uut_accepts_pr_swap(fr, "TEST.PD.PROT.SNK.13")
        out += fails
        if acc is None:
            return out + self.checks(mark)
        tps = first(fr, "partner", "PS_RDY", acc.end)
        g = goodcrc_to(fr, tps) if tps else None
        ups = first(fr, "uut", "PS_RDY", tps.end) if tps else None
        on = next((e["t"] for e in self.vbus_events(m, tps.end if tps else 0) if e["mv"] >= pd.V_SAFE5V_MIN), None)
        if ups is None or on is None or ups.t < on:
            out.append(F("TEST.PD.PROT.SNK.13#2", ups.t if ups else 0, "no PS_RDY after vSafe5V"))
        elif g is None or ups.t - g.end > T["tPSSourceOn"][0]:
            out.append(F("TEST.PD.PROT.SNK.13#3", ups.t, f"PS_RDY {ms(ups.t - g.end) if g else '?'} after the "
                         "tester's PS_RDY"))
        caps = first(fr, "uut", "Source_Capabilities", ups.end) if ups else None
        gu = goodcrc_to(fr, ups) if ups else None
        if caps is None or gu is None or caps.t - gu.end < T["tSwapSourceStart"]:
            out.append(F("TEST.PD.PROT.SNK.13#4", caps.t if caps else 0, "no Source_Capabilities after "
                         "tSwapSourceStart"))
            return out + self.checks(mark)
        self.tester.wait(m, lambda ev: contract_after(ev, caps.end), 1.0)
        self.emu.run(0.2)
        self.tester.fault("rx:Source_Capabilities:ignore:1")
        m2 = self.tester.trace.mark()
        self.tester.send("Get_Source_Cap")
        fr = self.until(m2, "uut", "Hard_Reset", 0.3)
        caps = first(fr, "uut", "Source_Capabilities")
        if caps is None:
            out.append(F("TEST.PD.PROT.SNK.13#5", 0, "no Source_Capabilities to Get_Source_Cap"))
        else:
            out += self._hard_reset_after(fr, caps, "TEST.PD.PROT.SNK.13#6", T["tSendHardReset"])
        self.tester.fault("clear")
        self.emu.run(1.0)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def snk14(self):
        """Attach, VBUS, capabilities 1 ms later and every 150 ms: the UUT
        answers its first GoodCRC with a Request within tReceiverResponse."""
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500, unconstrained=True)))
        self.tester.set("t_first_caps_us", 1000)
        self.tester.set("t_ps_rdy_us", T["tSrcTransReq"])
        mark = self.tester.trace.mark()
        self.tester.set("partner", "src")
        self.tester.wait(mark, lambda ev: pd.Tester._contract(self.frames_of(ev)), 2.0)
        fr = self.tester.trace.frames(mark)
        out = []
        caps = next((f for f in fr if f.sender == "partner" and f.name == "Source_Capabilities"
                     and goodcrc_to(fr, f) is not None and goodcrc_to(fr, f).t - f.end < T["tCtsGoodCRC"]), None)
        g = goodcrc_to(fr, caps) if caps else None
        req = first(fr, "uut", "Request")
        if g is None or req is None or req.t - g.end > T["tReceiverResponse"]:
            out.append(F("TEST.PD.PROT.SNK.14#1", req.t if req else 0, "no Request within tReceiverResponse of "
                         "the UUT's first GoodCRC" + (f" ({ms(req.t - g.end)})" if req and g else "")))
        return out + self.checks(mark)

    def all1(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        return out + all1_after_bring_up(self, mark, source=False)

    def all3(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500)))
        return out + all34_after_bring_up(self, mark, source=False, reset="Soft_Reset")

    def all4(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500)))
        return out + all34_after_bring_up(self, mark, source=False, reset="Hard_Reset")

    def all5(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        return out + all5_after_bring_up(self, mark, source=False)

    def all2(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500)))  # source only, for the caps after Soft_Reset
        return out + all2_after_bring_up(self, mark, source=False)

    def all3_1(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        return out + all3_1_after_bring_up(self, mark, source=False)


def _scenario_test(name):
    def test(self):
        self.verify(name)
    return test


def _add_scenario_tests(cls):
    for name in cls.SCENARIOS:
        setattr(cls, "test_" + name.lower().replace(".", "_").replace("/", "_"), _scenario_test(name))


_add_scenario_tests(UutSourceTest)
_add_scenario_tests(UutSinkTest)

REV3_ONLY = ("SRC3.", "SNK3.", "ALL3.")


@full_only
@with_gaps
class UutSourceRev2Test(UutSourceTest):
    """The UUT as the source, the tester at PD revision 2.0 (Rev2Src)."""

    REV = 2
    TAG = "@rev2"
    SCENARIOS = {k: v for k, v in UutSourceTest.SCENARIOS.items() if not k.startswith(REV3_ONLY)}


@full_only
@with_gaps
class UutSinkRev2Test(UutSinkTest):
    """The UUT as the sink, the tester at PD revision 2.0 (Rev2Snk)."""

    REV = 2
    TAG = "@rev2"
    SCENARIOS = {k: v for k, v in UutSinkTest.SCENARIOS.items() if not k.startswith(REV3_ONLY)}


if __name__ == "__main__":
    unittest.main()
