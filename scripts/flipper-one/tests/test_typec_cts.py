"""USB Type-C Functional Test Specification (Rev 0.91, 2024-03-03) against
the target port's VIF, tests/flipper-one.vif.xml. See docs/typec-compliance.md.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_typec_cts.py -v
    F1EMU_CTS=full ...    # the full set, not only the core one

The tester (CVS) is the partner model in its manual mode: these tests set
its terminations, VBUS and PD role step by step as the TD procedures say,
and read the trace. Only what the firmware decides is checked: the
terminations it sets after the chip's toggle, its debounce and Try.SNK,
when it turns VBUS and VCONN on and off, the Rp level, the most it lets the
charger draw from VBUS. USB data signalling is Linux's (not modelled);
tDRP, dcSRC.DRP and tDRPTransition are the chip's toggle.

As in test_cts.py, GAPS names what the firmware does instead of a check:
the TD test lets it pass, its own test_gap_* fails as expected.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402
from f1emu import pd  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
FULL = os.environ.get("F1EMU_CTS") == "full"
FULL_SET = {"TD.4.7.2", "TD.4.7.3", "TD.4.7.4", "TD.4.7.6", "TD.4.8.1", "TD.4.8.2", "TD.4.8.3", "TD.4.9.3",
            "TD.4.9.4", "TD.4.9.5", "TD.4.10.2", "TD.4.10.4", "TD.4.10.5", "TD.4.10.6", "TD.4.11.1", "TD.4.11.2"}
# TD 4.11.2: a 2S pack below its cut-off, the gauge at 0 %
DEAD_BATTERY = {"M33MU_BQ25798_VBAT": "5000", "M33MU_BQ28Z620_SOC": "0"}

MS = 1000
# USB Type-C R2.5 tables 4-32 to 4-34, us
TC = {
    "tCCDebounce": (100 * MS, 200 * MS), "tPDDebounce": (10 * MS, 20 * MS), "tTryCCDebounce": (10 * MS, 20 * MS),
    "tDRP": (50 * MS, 100 * MS), "dcSRC.DRP": (0.3, 0.7), "tDRPTry": (75 * MS, 150 * MS),
    "tVBUSON": 275 * MS, "tVBUSOFF": 650 * MS, "tVCONNON": 2 * MS, "tVCONNOFF": 35 * MS,
    "tSRCDisconnect": 20 * MS, "tSinkAdj": 60 * MS, "tOnePortToggleConnect": 80 * MS, "tAMETimeout": 1000 * MS,
}
# TD 4.7.2: the tester's own toggle, (tDRP, dcSRC.DRP)
DRP_CONDITIONS = [(t * MS, dc) for dc in (0.3, 0.5, 0.7) for t in (50, 75, 100)]
# what a sink may draw before a contract (TD 4.10.1 step 4): the VIF's port
# is UFP-powered too and a SuperSpeed device, so 150 mA at Rp default
RP_MA = {"Rp-default": 150, "Rp-1.5A": 1500, "Rp-3.0A": 3000}
RP = {"Rp-default": "default", "Rp-1.5A": "1.5", "Rp-3.0A": "3.0"}

# (scenario, check) -> what the firmware does instead; each entry is a line
# of docs/typec-compliance-gaps.md, kept in step
GAPS = {
    ("TD.4.10.1", "TD.4.10.1.V.2"):
        "Rp default lets the charger draw 500 mA (ucsi_ppm_tc.c), not the 150 mA of an unconfigured USB 3 device",
    ("TD.4.10.1", "TD.4.10.1.V.3"):
        "Rp default lets the charger draw 500 mA (ucsi_ppm_tc.c), not the 150 mA of an unconfigured USB 3 device",
    ("TD.4.10.1", "TD.4.10.1.V.5"):
        "Rp default lets the charger draw 500 mA (ucsi_ppm_tc.c), not the 150 mA of an unconfigured USB 3 device",
    ("TD.4.10.1", "TD.4.10.1.V.6"):
        "Rp default lets the charger draw 500 mA (ucsi_ppm_tc.c), not the 150 mA of an unconfigured USB 3 device",
    ("TD.4.10.1", "TD.4.10.1.V.11"):
        "Rp default lets the charger draw 500 mA (ucsi_ppm_tc.c), not the 150 mA of an unconfigured USB 3 device",
    ("TD.4.10.1", "TD.4.10.1.V.12"):
        "the Rp level applies at once on attach, not after tPDDebounce in PowerDefault.UFP",
    ("TD.4.10.1", "TD.4.10.1.V.16"):
        "the Rp level applies at once on attach, not after tPDDebounce in PowerDefault.UFP",
    ("TD.4.7.1", "TD.4.7.1.V.4"):
        "Rp default: 500 mA, as TD.4.10.1.V.2",
    ("TD.4.7.1", "TD.4.7.1.V.11"):
        "Discover Identity gets a NAK (every structured VDM does)",
    ("TD.4.7.5", "TD.4.7.5.V.4"):
        "no Try.SNK: Attached.SRC straight after AttachWait.SRC",
    ("TD.4.7.5", "TD.4.7.5.V.12"):
        "no VCONN to the cable as the source (a USB 3.2 DFP)",
    ("TD.4.7.2", "TD.4.7.2.V.1"):
        "no Try.SNK, as TD.4.7.5.V.4",
    ("TD.4.7.2", "TD.4.7.2.V.4"):
        "Rp default: 500 mA, as TD.4.10.1.V.2",
    ("TD.4.7.2", "TD.4.7.2.V.9"):
        "Discover Identity gets a NAK, as TD.4.7.1.V.11",
    ("TD.4.7.2", "TD.4.7.2.V.16"):
        "AttachWait.SRC: Rp on the detected CC only, not on both",
    ("TD.4.7.2", "TD.4.7.2.V.17"):
        "Attached.SRC after tCCDebounce with the partner's VBUS still there: our VBUS on, no vSafe0V check",
    ("TD.4.7.2", "TD.4.7.2.V.20"):
        "no Try.SNK, as TD.4.7.5.V.4",
    ("TD.4.7.3", "TD.4.7.3.V.4"):
        "no Try.SNK, as TD.4.7.5.V.4",
    ("TD.4.7.4", "TD.4.7.4.V.3"):
        "no Try.SNK, as TD.4.7.5.V.4",
    ("TD.4.7.6", "TD.4.7.6.V.2"):
        "no Try.SNK, as TD.4.7.5.V.4",
    ("TD.4.8.3", "TD.4.8.3.V.2"):
        "no Try.SNK, as TD.4.7.5.V.4",
    ("TD.4.8.3", "TD.4.8.3.V.6"):
        "Rp 1.5 A, as TD.4.9.2.V.4",
    ("TD.4.8.3", "TD.4.8.3.V.8"):
        "no VCONN, as TD.4.7.5.V.12",
    ("TD.4.8.3", "TD.4.8.3.V.9"):
        "no Discover Identity as the DFP: the firmware never starts one",
    ("TD.4.8.2", "TD.4.8.2.V.3"):
        "Rd on both CCs is taken for a sink: VBUS to a Debug Accessory",
    ("TD.4.9.3", "TD.4.9.3.V.6"):
        "no VCONN, as TD.4.7.5.V.12",
    ("TD.4.9.4", "TD.4.9.4.V.2"):
        "no VCONN, as TD.4.7.5.V.12",
    ("TD.4.9.4", "TD.4.9.4.V.7"):
        "VCONN_Swap gets a Reject",
    ("TD.4.10.5", "TD.4.10.5.V.3"):
        "VCONN_Swap gets a Reject, as TD.4.9.4.V.7",
    ("TD.4.10.2", "TD.4.10.2.V.31"):
        "Rp default: 500 mA, as TD.4.10.1.V.2",
    ("TD.4.11.2", "TD.4.11.2.V.5"):
        "the charger setup clears EN_EXTILIM before it sets IINDPM: 0.1 ms at the POR 3 A, twice at boot",
    ("TD.4.9.2", "TD.4.9.2.V.4"):
        "Rp 1.5 A until a contract; the 5 V PDO says 3 A, so Rp 3.0 A from the attach",
}

F = pd.Failure


def ms(us):
    return f"{us / 1000:.1f} ms"


def is_rp(term):
    return term.startswith("Rp")


def _matches(check, allowed):
    return any(check == a or check.startswith(a + "#") for a in allowed)


# --- the trace ---------------------------------------------------------------

def events(case, mark, kind):
    return [e for e in case.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == kind]


def at(evs, t, key, default=None):
    """The value of `key` in the last of evs at or before t."""
    return next((e[key] for e in reversed(evs) if e["t"] <= t), default)


def first_when(evs, pred, after=0):
    """When pred(event) first holds at or after `after` (its event's time,
    or `after` itself if it already holds then), or None."""
    before = [e for e in evs if e["t"] <= after]
    if before and pred(before[-1]):
        return after
    return next((e["t"] for e in evs if e["t"] > after and pred(e)), None)


def holds(evs, pred, t0, t1):
    """pred holds for every event state in [t0, t1]."""
    before = [e for e in evs if e["t"] <= t0]
    states = ([before[-1]] if before else []) + [e for e in evs if t0 < e["t"] <= t1]
    return all(pred(e) for e in states) and bool(states)


def uut_frames(case, mark, after=0, name=None):
    return [f for f in case.tester.trace.frames(mark) if f.sender == "uut" and f.sop == "SOP" and f.t >= after
            and (name is None or f.name == name)]


def vdm_cmd(f):
    """A structured VDM's (command, command type), or None."""
    if f.name != "Vendor_Defined" or not f.objects or not (f.objects[0] >> 15) & 1:
        return None
    return f.objects[0] & 0x1F, (f.objects[0] >> 6) & 3


def our_cc(e):
    """Our termination on the pin the tester's CC is on (CC1)."""
    return e["ours"][0]


# --- the tester (CVS) --------------------------------------------------------

class Cvs:
    """The tester on our CC1, a cable plug's Ra on CC2 where a TD asks for a
    cable (PUT_R)."""

    def __init__(self, case):
        self.case, self.t = case, case.tester

    def now(self):
        return int(self.case.emu.now() * 1e6)

    def set(self, **kw):
        for name, value in kw.items():
            self.t.set(name, value)

    def disabled(self):
        self.set(role="none", vbus=0, cc1="open", cc2="open")

    def unattached_src(self, rp="default", ra=False):
        self.set(cc1=rp, cc2="Ra" if ra else "open")

    def unattached_snk(self, ra=False):
        self.set(cc1="Rd", cc2="Ra" if ra else "open")

    def attached_src(self, pd_on=True):
        self.set(vbus=5000)
        if pd_on:
            self.set(role="src")

    def attached_snk(self, pd_on=True):
        if pd_on:
            self.set(role="snk")


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class TypeCCase(unittest.TestCase):
    """One emulator for the class, the firmware booted, the trace on, the
    tester in manual mode."""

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
        if name in FULL_SET and not FULL:
            raise unittest.SkipTest("full set only (F1EMU_CTS=full)")
        if name not in self.results:
            self.tester.reset()
            self.tester.set("cable", "passive")
            self.tester.set("partner", "manual")
            self.tester.set("dp", 0)
            self.cvs = Cvs(self)
            self.emu.run(0.75)
            self.results[name] = getattr(self, self.SCENARIOS[name])()
            self.cvs.disabled()
            self.emu.run(0.75)
        return self.results[name]

    def verify(self, name):
        gaps = [check for (key, check) in GAPS]
        bad = [f for f in self.scenario(name) if not _matches(f.check, gaps)]
        self.assertFalse(bad, "\n".join(map(repr, bad)))

    def run_until(self, t_us):
        now = self.cvs.now()
        if t_us > now:
            self.emu.run((t_us - now) / 1e6)

    def cc(self, mark):
        """Our CC states since mark; one that lasts under tDRPTransition (1 ms)
        is a transition (the chip's toggle, the firmware's register writes),
        not a state."""
        evs = events(self, mark, "cc")
        return [e for e, nxt in zip(evs, evs[1:] + [None]) if nxt is None or nxt["t"] - e["t"] >= 1 * MS]

    def wait_cc(self, mark, pred, timeout_us, after=0, step=0.005):
        """Runs until pred(cc event) holds (after `after`) or timeout_us passes;
        when, or None."""
        end = self.cvs.now() + timeout_us
        while True:
            t = first_when(self.cc(mark), pred, after)
            if t is not None or self.cvs.now() >= end:
                return t
            self.emu.run(min(step, max(end - self.cvs.now(), 100) / 1e6))

    def otg_on(self, mark, t0, t1):
        """When the UUT drove VBUS itself between t0 and t1, or None."""
        evs = events(self, 0, "otg")
        before = [e for e in evs if e["t"] <= t0]
        states = ([before[-1]] if before else []) + [e for e in evs if t0 < e["t"] <= t1]
        return next((max(e["t"], t0) for e in states if e["mv"] > pd.V_SAFE0V_MAX), None)

    # --- shared steps -------------------------------------------------------

    def put_rd_after_rp(self, mark, P, v_rd, v_hold):
        """The tester presents Rp: the UUT presents Rd within max dcSRC.DRP x
        max tDRP (v_rd) and keeps it for tCCDebounce (v_hold). When Rd came,
        or None."""
        t0 = self.cvs.now()
        lim = int(TC["dcSRC.DRP"][1] * TC["tDRP"][1])
        rd = self.wait_cc(mark, lambda e: our_cc(e) == "Rd", lim + 50 * MS, t0)
        if rd is None or rd - t0 > lim:
            return [F(P + v_rd, t0, "no Rd within dcSRC.DRP x tDRP" + (f" ({ms(rd - t0)})" if rd else ""))], rd
        self.run_until(rd + TC["tCCDebounce"][1])
        if not holds(self.cc(mark), lambda e: our_cc(e) == "Rd", rd, rd + TC["tCCDebounce"][1]):
            return [F(P + v_hold, rd, "Rd not kept for tCCDebounce")], rd
        return [], rd

    def contract(self, mark, after, timeout=1.5):
        """An explicit contract after `after`: Accept, then PS_RDY."""
        self.tester.wait(mark, lambda ev: pd.Tester._contract([e for e in ev if isinstance(e, pd.Frame)
                                                               and e.t >= after]), timeout)
        return pd.Tester._contract([f for f in self.tester.trace.frames(mark) if f.t >= after])

    def discover_id(self, P, v_crc, v_ack, field, mark):
        """The tester sends Discover Identity for 200 ms: GoodCRC to each
        (v_crc), a Responder ACK if the VIF says it answers (v_ack)."""
        out = []
        m = self.tester.trace.mark()
        for _ in range(4):
            self.tester.send("Discover_Identity")
            self.emu.run(0.05)
        fr = self.tester.trace.frames(m)
        reqs = [f for f in fr if f.sender == "partner" and f.name == "Vendor_Defined"]
        acked = sum(1 for r in reqs if next((g for g in fr if g.sender == "uut" and g.name == "GoodCRC"
                                             and g.t >= r.end), None) is not None)
        if not reqs or acked < len(reqs):
            out.append(F(P + v_crc, 0, f"GoodCRC to {acked} of {len(reqs)} Discover Identity"))
        answers = [f for f in fr if f.sender == "uut" and f.name == "Vendor_Defined"]
        if self.vif.get(field) and not any(((f.objects[0] >> 6) & 3) == 1 for f in answers if f.objects):
            out.append(F(P + v_ack, answers[0].t if answers else 0, "no Responder ACK to Discover Identity"
                         + (f" ({field} is YES)" if answers else "")))
        return out

    def sink_limit_problems(self, mark, check, limit, t0, t1, what):
        """The most the UUT lets its charger draw stays at or under `limit`
        mA from t0 to t1. While the charger's ILIM pin limits it too (a
        resistor on the board, EN_EXTILIM) the limit is not the firmware's
        alone: not looked at."""
        sk = [e for e in events(self, mark, "sink") if not e.get("ilim")]
        before = [e for e in sk if e["t"] <= t0]
        states = ([before[-1]] if before else []) + [e for e in sk if t0 < e["t"] <= t1]
        over = next((e for e in states if e["ma"] > limit), None)
        if over:
            return [F(check, max(over["t"], t0), f"{what}: the charger may draw {over['ma']} mA, "
                      f"more than {limit} mA")]
        return []

    def as_source(self, m, P, t_from, earliest, deadline, v):
        """The UUT goes Attached.SRC (from t_from on): VBUS no sooner than
        `earliest` and by `deadline` (v["vbus"]); no PD before it (v["early"]);
        the Rp the 5 V PDO calls for (v["rp_level"]); an explicit contract
        (v["contract"]); VCONN to the cable within tVCONNON (v["vconn"]);
        Discover Identity if the VIF says it attempts it (v["discov"]). The
        tester is the PD sink. The problems, and when VBUS came (or None)."""
        out = []
        self.run_until(deadline + 50 * MS)
        on = next((e["t"] for e in events(self, m, "vbus") if e["t"] >= t_from and e["mv"] >= pd.V_SAFE5V_MIN), None)
        if on is None or on > deadline:
            return [F(P + v["vbus"], t_from, "no VBUS by " + ms(deadline - t_from)
                      + (f" ({ms(on - t_from)})" if on else ""))], None
        if on < earliest:
            out.append(F(P + v["vbus"], on, f"VBUS {ms(earliest - on)} too soon"))
        fr = [f for f in self.tester.trace.frames(m) if f.t >= t_from]
        first = next((f for f in fr if f.name != "GoodCRC"), None)
        if "early" in v and first is not None and first.t < on:
            out.append(F(P + v["early"], first.t, f"{first.name} before VBUS is up"))
        if "rp_level" in v:
            ma5 = pd.pdo(self.vif.src_pdos[0]).get("ma", 0)
            want = "Rp-3.0A" if ma5 >= 3000 else "Rp-1.5A" if ma5 >= 1500 else "Rp-default"
            have = at(self.cc(m), on, "ours", ["open", "open"])[0]
            if have != want:
                out.append(F(P + v["rp_level"], on, f"{have} with VBUS on, the 5 V PDO calls for {want}"))
        if not self.contract(m, on):
            out.append(F(P + v["contract"], on, "no explicit contract"))
        vc = next((e["t"] for e in self.cc(m) if e["vconn"] and e["t"] >= t_from), None)
        if "vconn" in v and (vc is None or vc - on > TC["tVCONNON"]):
            out.append(F(P + v["vconn"], on, "no VCONN within tVCONNON of VBUS" + (f" ({ms(vc - on)})" if vc else "")))
        if "discov" in v and self.vif.get("Attempts_Discov_SOP"):
            self.tester.wait(m, lambda ev: any(isinstance(e, pd.Frame) and e.sender == "uut"
                                               and e.name == "Vendor_Defined" and e.t >= on for e in ev), 1.0)
            if not any(f.sender == "uut" and f.name == "Vendor_Defined" and f.t >= on
                       for f in self.tester.trace.frames(m)):
                out.append(F(P + v["discov"], on, "no Discover Identity (Attempts_Discov_SOP is YES)"))
        return out, on

    def src_gone(self, m, P, v):
        """The tester goes Disabled: the UUT drops VCONN within tVCONNOFF
        (v["vconn_off"]), VBUS within tVBUSOFF (v["vbus_off"]) and presents Rd
        within tSRCDisconnect (v["rd"]: Unattached.SNK)."""
        out, cvs = [], self.cvs
        t9 = cvs.now()
        cvs.disabled()
        self.emu.run((TC["tVBUSOFF"] + 50 * MS) / 1e6)
        off = next((e["t"] for e in events(self, m, "vbus") if e["t"] >= t9 and e["mv"] <= pd.V_SAFE0V_MAX), None)
        if off is None or off - t9 > TC["tVBUSOFF"]:
            out.append(F(P + v["vbus_off"], t9, "VBUS not off within tVBUSOFF"))
        if "vconn_off" in v:
            vc = first_when(self.cc(m), lambda e: not e["vconn"], t9)
            if vc is None or vc - t9 > TC["tVCONNOFF"]:
                out.append(F(P + v["vconn_off"], t9, "VCONN not off within tVCONNOFF"))
        rd = first_when(self.cc(m), lambda e: our_cc(e) == "Rd", t9)
        if rd is None or rd - t9 > TC["tSRCDisconnect"]:
            out.append(F(P + v["rd"], t9, "no Rd within tSRCDisconnect of the tester leaving"
                         + (f" ({ms(rd - t9)})" if rd else "")))
        return out

    def try_snk_to_src(self, m, P, t0, v):
        """The tester's Rd (and a cable's or an accessory's Ra) since t0: the
        UUT, a Try.SNK DRP, presents Rp within dcSRC.DRP x tDRP (v["rp"]),
        keeps it for tCCDebounce (v["kept"]), goes Try.SNK (v["try"]: Rd for
        tDRPTry), comes back with Rp in TryWait.SRC (v["trywait"]) and is the
        source (as_source); then the tester goes (src_gone)."""
        out, cvs = [], self.cvs
        lim = int(TC["dcSRC.DRP"][1] * TC["tDRP"][1])
        rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), lim + 50 * MS, t0 + 5 * MS)
        if rp is None or rp - (t0 + 5 * MS) > lim:
            return [F(P + v["rp"], t0, "no Rp within dcSRC.DRP x tDRP")]
        cvs.attached_snk()  # AttachWait.SNK; the PD partner is the sink once VBUS comes
        try_snk = self.wait_cc(m, lambda e: our_cc(e) == "Rd", TC["tCCDebounce"][1] + 50 * MS, rp)
        if try_snk is None:
            out.append(F(P + v["try"], rp, "no Try.SNK: Rp kept after tCCDebounce"))
        elif "kept" in v and try_snk - rp < TC["tCCDebounce"][0]:
            out.append(F(P + v["kept"], rp, f"Rp kept {ms(try_snk - rp)}, not tCCDebounce"))
        # no Try.SNK: only the latest is the TD's (the debounce starts at the
        # chip's detect, a little before our Rp shows here)
        earliest, deadline = rp, rp + TC["tCCDebounce"][1] + TC["tVBUSON"]
        if try_snk is not None:
            back = self.wait_cc(m, lambda e: is_rp(our_cc(e)), TC["tDRPTry"][1] + TC["tPDDebounce"][1] + 50 * MS,
                                try_snk)
            if back is None or back - try_snk < TC["tDRPTry"][0]:
                out.append(F(P + v["trywait"], try_snk, "Rd of Try.SNK not kept for tDRPTry + tPDDebounce"))
            if back is not None:
                earliest, deadline = back + TC["tTryCCDebounce"][0], back + TC["tTryCCDebounce"][1] + TC["tVBUSON"]
        problems, on = self.as_source(m, P, rp, earliest, deadline, v)
        out += problems
        if on is None:
            return out
        return out + self.src_gone(m, P, v)

    # --- connections and swaps ----------------------------------------------

    def bring_up_src(self, m, P, v_att, cable="passive"):
        """The tester a PD sink (Rd, the cable's Ra): the UUT goes
        Attached.SRC, VBUS and an explicit contract (v_att). The problems,
        and when VBUS came (or None)."""
        cvs = self.cvs
        self.tester.set("cable", cable)
        self.tester.set("cable_ma", 5000 if cable == "active" else 3000)
        t0 = cvs.now()
        cvs.unattached_snk(ra=True)
        rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), TC["tDRP"][1] + 50 * MS, t0)
        if rp is None:
            return [F(P + v_att, t0, "no Rp to the tester's Rd")], None
        cvs.attached_snk()
        limit = TC["tCCDebounce"][1] + TC["tDRPTry"][1] + TC["tPDDebounce"][1] + TC["tTryCCDebounce"][1] + TC["tVBUSON"]
        self.tester.wait(m, lambda ev: any(isinstance(e, dict) and e["ev"] == "vbus" and e["t"] >= rp
                                           and e["mv"] >= pd.V_SAFE5V_MIN for e in ev), limit / 1e6 + 0.1)
        on = next((e["t"] for e in events(self, m, "vbus") if e["t"] >= rp and e["mv"] >= pd.V_SAFE5V_MIN), None)
        if on is None:
            return [F(P + v_att, rp, "no Attached.SRC: no VBUS")], None
        if not self.contract(m, on):
            return [F(P + v_att, on, "no explicit contract as the source")], None
        return [], on

    def bring_up_snk(self, m, P, v_rd, v_att, rp="default", cable="passive"):
        """The tester a PD source (Rp, the cable's Ra): the UUT keeps Rd for
        tCCDebounce (v_rd), then with VBUS goes Attached.SNK, an explicit
        contract (v_att). The problems, and the time after it (or None)."""
        cvs = self.cvs
        self.tester.set("cable", cable)
        self.tester.set("cable_ma", 5000 if cable == "active" else 3000)
        t0 = cvs.now()
        cvs.unattached_src(rp=rp, ra=True)
        rd = self.wait_cc(m, lambda e: our_cc(e) == "Rd", TC["tDRP"][1] + 50 * MS, t0)
        if rd is None:
            return [F(P + v_rd, t0, "no Rd to the tester's Rp")], None
        self.run_until(rd + TC["tCCDebounce"][1])
        if not holds(self.cc(m), lambda e: our_cc(e) == "Rd", rd, cvs.now()):
            return [F(P + v_rd, rd, "Rd not kept for tCCDebounce")], None
        t = cvs.now()
        cvs.attached_src()
        if not self.contract(m, t):
            return [F(P + v_att, t, "no explicit contract as the sink")], None
        return [], cvs.now()

    def swap(self, name, P, v):
        """The tester sends `name`, again on Wait for up to 10 s: the UUT's
        Accept (v). The problems, and the Accept (or None)."""
        t_first = self.cvs.now()
        while self.cvs.now() - t_first < 10 * 1000 * MS:
            m = self.tester.trace.mark()
            self.tester.send(name)
            self.tester.wait(m, lambda ev: any(isinstance(e, pd.Frame) and e.sender == "uut" and e.name in
                                               ("Accept", "Reject", "Wait", "Not_Supported") for e in ev), 0.5)
            ans = next((f for f in uut_frames(self, m) if f.name in ("Accept", "Reject", "Wait", "Not_Supported")),
                       None)
            if ans is not None and ans.name == "Accept":
                return [], ans
            if ans is None or ans.name != "Wait":
                return [F(P + v, t_first, f"{name}: " + (ans.name if ans else "no answer"))], None
            self.emu.run(0.1)
        return [F(P + v, t_first, f"{name}: Wait for 10 s")], None

    def ps_rdy(self, m, sender, after, timeout=1.0):
        """The first PS_RDY from `sender` after `after`, waiting for it."""
        def find():
            return next((f for f in self.tester.trace.frames(m) if f.sender == sender and f.name == "PS_RDY"
                         and f.t >= after), None)
        self.tester.wait(m, lambda ev: find() is not None, timeout)
        return find()

    def vconn_at(self, m, t):
        return bool(at(self.cc(m), t, "vconn", 0))

    def data_role(self, m, after=0):
        """The data role in the UUT's last SOP message after `after` (1: DFP)."""
        fr = [f for f in uut_frames(self, m, after) if f.name != "GoodCRC"] or uut_frames(self, m, after)
        return fr[-1].data_role if fr else None


def with_gaps(cls):
    for (key, check), reason in GAPS.items():
        if key in cls.SCENARIOS:
            slug = (key + "_" + check.replace("TD.", "")).replace(".", "_").replace("#", "_").lower()

            @unittest.expectedFailure
            def test(self, key=key, check=check, reason=reason):
                hit = [f for f in self.scenario(key) if _matches(f.check, (check,))]
                self.assertFalse(hit, f"{reason}:\n" + "\n".join(map(repr, hit)))
            setattr(cls, "test_gap_" + slug, test)
    return cls


def with_scenarios(cls):
    for name in cls.SCENARIOS:
        def test(self, name=name):
            self.verify(name)
        setattr(cls, "test_" + name.replace(".", "_").lower(), test)
    return cls


@with_gaps
@with_scenarios
class TypeCTest(TypeCCase):
    """The UUT, a DRP with Try.SNK (PUT_R, PUT_V), against the tester."""

    SCENARIOS = {"TD.4.1.1": "td4_1_1", "TD.4.7.1": "td4_7_1", "TD.4.7.2": "td4_7_2", "TD.4.7.3": "td4_7_3",
                 "TD.4.7.4": "td4_7_4", "TD.4.7.5": "td4_7_5", "TD.4.7.6": "td4_7_6", "TD.4.8.1": "td4_8_1",
                 "TD.4.8.2": "td4_8_2", "TD.4.8.3": "td4_8_3", "TD.4.9.2": "td4_9_2", "TD.4.9.3": "td4_9_3",
                 "TD.4.9.4": "td4_9_4", "TD.4.9.5": "td4_9_5", "TD.4.10.1": "td4_10_1", "TD.4.10.2": "td4_10_2",
                 "TD.4.10.4": "td4_10_4", "TD.4.10.5": "td4_10_5", "TD.4.10.6": "td4_10_6", "TD.4.11.1": "td4_11_1"}

    def td4_1_1(self):
        """Initial Voltage Test: no VBUS or VCONN with nothing attached, with
        the tester's Rp only, with Ra only. (The 53.2 kOhm VBUS-to-CC step
        is analog: not modelled.)"""
        P, out, cvs = "TD.4.1.1.V.", [], self.cvs
        m = self.tester.trace.mark()
        vb = events(self, 0, "vbus")
        if at(vb, cvs.now(), "mv", 0) > pd.V_SAFE0V_MAX:
            out.append(F(P + "7", cvs.now(), "VBUS with nothing attached"))
        cvs.unattached_src()
        self.emu.run(0.75)
        if any(e["mv"] > pd.V_SAFE0V_MAX for e in events(self, m, "vbus")):
            out.append(F(P + "8", 0, "the UUT sources VBUS to the tester's Rp"))
        cvs.disabled()
        self.emu.run(0.75)
        m = self.tester.trace.mark()
        cvs.set(cc2="Ra")
        self.emu.run(0.75)
        if any(e["mv"] > pd.V_SAFE0V_MAX for e in events(self, m, "vbus")):
            out.append(F(P + "9", 0, "the UUT sources VBUS to Ra alone"))
        if any(e["vconn"] for e in self.cc(m)):
            out.append(F(P + "10", 0, "the UUT sources VCONN to Ra alone"))
        return out

    def td4_7_1(self):
        """Try.SNK DRP Connect Source Test."""
        P, cvs = "TD.4.7.1.V.", self.cvs
        m = self.tester.trace.mark()
        cvs.unattached_src(ra=True)
        self.emu.run(0.005)
        out, rd = self.put_rd_after_rp(m, P, "1", "3")
        if rd is None:
            return out
        t_on = cvs.now()
        cvs.attached_src()
        req = None
        self.tester.wait(m, lambda ev: any(isinstance(e, pd.Frame) and e.sender == "uut" and e.name == "Request"
                                           for e in ev), 1.0)
        req = next((f for f in self.tester.trace.frames(m) if f.sender == "uut" and f.name == "Request"), None)
        out += self.sink_limit_problems(m, P + "4", RP_MA["Rp-default"], t_on, req.t if req else cvs.now(),
                                        "Rp default, no contract yet")
        if not self.contract(m, t_on):
            out.append(F(P + "5", t_on, "no explicit contract"))
        t6 = cvs.now()
        out += self.discover_id(P, "10", "11", "Responds_To_Discov_SOP_UFP", m)
        self.emu.run(0.5)
        cc = self.cc(m)
        if any(e["vconn"] for e in cc if e["t"] >= t_on):
            out.append(F(P + "9", t_on, "the UUT sources VCONN as the sink"))
        if not holds(cc, lambda e: our_cc(e) == "Rd", t6, cvs.now()):
            out.append(F(P + "12", t6, "the UUT left Attached.SNK"))
        t9 = cvs.now()
        cvs.disabled()
        # data not modelled: the detach shows as the toggle presenting Rp again
        rp = self.wait_cc(m, lambda e: any(is_rp(x) for x in e["ours"]),
                          TC["tVBUSOFF"] + TC["tDRP"][1], t9)
        if rp is None:
            out.append(F(P + "13", t9, "no Unattached state (no toggle to Rp) after the tester went"))
        return out

    def td4_7_2(self):
        """Try.SNK DRP Connect DRP Test: the tester toggles as a DRP with each
        tDRP and dcSRC.DRP of D; then the sink side, the tester's Rp gone with
        VBUS falling, its Rd, VBUS gone."""
        out = []
        for tdrp, dc in DRP_CONDITIONS:
            out += [F(f.check, f.t, f"tDRP {ms(tdrp)}, dcSRC.DRP {dc:.0%}: {f.text}")
                    for f in self.td4_7_2_once(tdrp, dc)]
            self.cvs.disabled()
            self.emu.run(0.75)
        return out

    def td4_7_2_once(self, tdrp, dc):
        P, cvs, out = "TD.4.7.2.V.", self.cvs, []
        m = self.tester.trace.mark()
        met = None
        # start as the UUT's toggle turns to Rd: a tester Rd window shorter
        # than that phase meets it through its Rd, a longer one through its
        # Rp (Try.SNK), so each condition takes the same path every run
        t = self.wait_cc(m, lambda e: our_cc(e) != "Rd", 200 * MS, cvs.now(), step=0.001)
        self.wait_cc(m, lambda e: our_cc(e) == "Rd", 200 * MS, t, step=0.001)
        for _ in range(5):
            cvs.unattached_snk(ra=True)
            t = cvs.now()
            rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), int(tdrp * (1 - dc)), t, step=0.002)
            if rp is not None:
                # AttachWait.SNK: the UUT, a Try.SNK DRP, answers with Rd
                rd = self.wait_cc(m, lambda e: our_cc(e) == "Rd", TC["tCCDebounce"][1] + 50 * MS, rp)
                if rd is None or rd - rp < TC["tCCDebounce"][0]:
                    return [F(P + "1", rp, "no Try.SNK: no Rd after tCCDebounce" if rd is None
                              else f"Rd {ms(rd - rp)} after Rp, not tCCDebounce")]
                cvs.unattached_src(ra=True)  # Unattached.SRC, AttachWait.SRC
                self.emu.run(TC["tCCDebounce"][1] / 1e6)
                met = cvs.now()
                break
            cvs.unattached_src(ra=True)
            t = cvs.now()
            rd = self.wait_cc(m, lambda e: our_cc(e) == "Rd", int(tdrp * dc), t, step=0.002)
            if rd is not None:
                self.run_until(rd + TC["tCCDebounce"][1])
                if holds(self.cc(m), lambda e: our_cc(e) == "Rd", rd, cvs.now()):
                    met = cvs.now()
                    break
        if met is None:
            return [F(P + "4", 0, "the tester and the UUT never met in 5 toggles")]
        cvs.attached_src()
        req = None
        self.tester.wait(m, lambda ev: any(isinstance(e, pd.Frame) and e.sender == "uut" and e.name == "Request"
                                           for e in ev), 1.0)
        fr = [f for f in self.tester.trace.frames(m) if f.t >= met]
        req = next((f for f in fr if f.sender == "uut" and f.name == "Request"), None)
        on = next((e["t"] for e in events(self, m, "vbus") if e["t"] >= met and e["mv"] >= pd.V_SAFE5V_MIN), met)
        first = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC"), None)
        if first is not None and first.t < on:
            out.append(F(P + "2", first.t, f"{first.name} before VBUS is up"))
        out += self.sink_limit_problems(m, P + "4", RP_MA["Rp-default"], met, req.t if req else cvs.now(),
                                        "Rp default, no contract yet")
        t6 = cvs.now()
        out += self.discover_id(P, "8", "9", "Responds_To_Discov_SOP_UFP", m)
        self.emu.run(0.5)
        cc = self.cc(m)
        if any(e["vconn"] for e in cc if e["t"] >= met):
            out.append(F(P + "7", met, "the UUT sources VCONN as the sink"))
        if not holds(cc, lambda e: our_cc(e) == "Rd", t6, cvs.now()):
            return out + [F(P + "10", t6, "the UUT left Attached.SNK")]
        # VBUS down to 3.7 V (from the contract's, the line discharging):
        # still Attached.SNK
        cvs.set(vbus=3700)
        t8 = cvs.now()
        self.tester.wait(m, lambda ev: any(isinstance(e, dict) and e["ev"] == "vbus" and e["t"] >= t8
                                           and e["mv"] <= 3750 for e in ev), 3.0)
        self.emu.run(0.2)
        if not holds(self.cc(m), lambda e: our_cc(e) == "Rd", t8, cvs.now()):
            return out + [F(P + "11", t8, "Rd gone with VBUS at 3.7 V and the tester's Rp on")]
        # the tester's Rp gone, VBUS 0.1 V lower each 100 ms
        cvs.set(cc1="open")
        mv = 3700
        while True:
            mv -= 100
            cvs.set(vbus=mv)
            t = cvs.now()
            self.emu.run(0.1)
            if self.otg_on(m, t, cvs.now()) is not None:
                out.append(F(P + "15", t, f"the UUT sources VBUS (the tester's at {mv} mV)"))
            if our_cc(self.cc(m)[-1]) != "Rd" or mv < 800:
                break
        # the tester's Rd: AttachWait.SRC, Rp on both CCs, no VBUS of its own
        cvs.set(cc1="Rd")
        t12 = cvs.now()
        rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), TC["tOnePortToggleConnect"] + 50 * MS, t12)
        if rp is None or rp - t12 > TC["tOnePortToggleConnect"]:
            return out + [F(P + "16", t12, "no Rp within tOnePortToggleConnect of the tester's Rd"
                            + (f" ({ms(rp - t12)})" if rp else ""))]
        both = at(self.cc(m), rp + 1 * MS, "ours", ["open", "open"])
        if not all(is_rp(x) for x in both):
            out.append(F(P + "16", rp, f"AttachWait.SRC with {both[0]} on CC1, {both[1]} on CC2, not Rp on both"))
        if mv >= 800:
            self.emu.run(0.5)
            if not holds(self.cc(m), lambda e: is_rp(our_cc(e)), rp, cvs.now()):
                out.append(F(P + "19", rp, "AttachWait.SRC not kept for 500 ms with VBUS present"))
        if self.otg_on(m, t12, cvs.now()) is not None:
            out.append(F(P + "17", t12, "the UUT sources VBUS while the tester's is there"))
        # VBUS gone: Try.SNK, Rd for tDRPTry (longer than the toggle's Rd)
        cvs.set(vbus=0)
        t16 = cvs.now()
        self.emu.run((TC["tCCDebounce"][1] + TC["tDRPTry"][0] + 50 * MS) / 1e6)
        cc = self.cc(m)
        if not any(our_cc(e) == "Rd" and nxt["t"] - e["t"] >= TC["tDRPTry"][0]
                   for e, nxt in zip(cc, cc[1:] + [{"t": cvs.now()}]) if e["t"] >= t16 or nxt["t"] > t16):
            out.append(F(P + "20", t16, "no Try.SNK (Rd for tDRPTry) once VBUS is gone"))
        return out

    def td4_7_3(self):
        """Try.SNK DRP Connect Try.SRC DRP Test."""
        P, cvs = "TD.4.7.3.V.", self.cvs
        m = self.tester.trace.mark()
        t0 = cvs.now()
        cvs.unattached_snk(ra=True)
        lim = int(TC["dcSRC.DRP"][1] * TC["tDRP"][1])
        rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), lim + 50 * MS, t0 + 5 * MS)
        if rp is None or rp - (t0 + 5 * MS) > lim:
            return [F(P + "1", t0, "no Rp within dcSRC.DRP x tDRP")]
        # AttachWait.SNK: Rp kept for tCCDebounce, then Try.SNK
        out, rd = [], self.wait_cc(m, lambda e: our_cc(e) == "Rd", TC["tCCDebounce"][1] + 50 * MS, rp)
        if rd is None:
            return [F(P + "4", rp, "no Try.SNK: Rp kept after tCCDebounce (the rest not reached)")]
        if rd - rp < TC["tCCDebounce"][0]:
            out.append(F(P + "3", rp, f"Rp kept {ms(rd - rp)}, not tCCDebounce"))
        # the tester, a Try.SRC: Unattached.SRC after tPDDebounce, AttachWait.SRC, Attached.SRC
        self.run_until(rd + TC["tPDDebounce"][1])
        cvs.unattached_src(ra=True)
        self.emu.run(TC["tCCDebounce"][1] / 1e6)
        t_on = cvs.now()
        cvs.attached_src()
        self.tester.wait(m, lambda ev: any(isinstance(e, pd.Frame) and e.sender == "uut" and e.name == "Request"
                                           for e in ev), 1.0)
        req = next((f for f in self.tester.trace.frames(m) if f.sender == "uut" and f.name == "Request"
                    and f.t >= t_on), None)
        out += self.sink_limit_problems(m, P + "5", RP_MA["Rp-default"], t_on, req.t if req else cvs.now(),
                                        "Rp default, no contract yet")
        if not self.contract(m, t_on):
            out.append(F(P + "6", t_on, "no explicit contract"))
        t9 = cvs.now()
        cvs.disabled()
        # data not modelled: Unattached.SNK shows as the toggle presenting Rp again
        if self.wait_cc(m, lambda e: any(is_rp(x) for x in e["ours"]), TC["tVBUSOFF"], t9) is None:
            out.append(F(P + "9", t9, "no Unattached.SNK (no toggle to Rp) within tVBUSOFF"))
        return out

    def td4_7_4(self):
        """Try.SNK DRP Connect Try.SNK DRP Test."""
        P, cvs = "TD.4.7.4.V.", self.cvs
        m = self.tester.trace.mark()
        t0 = cvs.now()
        cvs.unattached_snk(ra=True)
        lim = int(TC["dcSRC.DRP"][1] * TC["tDRP"][1])
        rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), lim + 50 * MS, t0 + 5 * MS)
        if rp is None or rp - (t0 + 5 * MS) > lim:
            return [F(P + "1", t0, "no Rp within dcSRC.DRP x tDRP")]
        out, rd = [], self.wait_cc(m, lambda e: our_cc(e) == "Rd", TC["tCCDebounce"][1] + 50 * MS, rp)
        if rd is None:
            return [F(P + "3", rp, "no Try.SNK: Rp kept after tCCDebounce (the rest not reached)")]
        if rd - rp < TC["tCCDebounce"][0]:
            out.append(F(P + "2", rp, f"Rp kept {ms(rd - rp)}, not tCCDebounce"))
        # the tester, a Try.SNK DRP too: Unattached.SRC, AttachWait.SRC, then Try.SNK
        self.run_until(rd + TC["tPDDebounce"][0])
        cvs.unattached_src(ra=True)
        self.emu.run(TC["tCCDebounce"][1] / 1e6)
        cvs.unattached_snk(ra=True)
        t7 = cvs.now()
        cvs.attached_snk()  # the PD sink once VBUS comes
        back = self.wait_cc(m, lambda e: is_rp(our_cc(e)), TC["tDRPTry"][1] + TC["tPDDebounce"][1] + 50 * MS, t7)
        if back is None or back - t7 < TC["tPDDebounce"][0]:
            return out + [F(P + "4", t7, "no Rp (TryWait.SRC) after tPDDebounce of the tester's Try.SNK"
                            + (f" ({ms(back - t7)})" if back else ""))]
        problems, on = self.as_source(m, P, back, back + TC["tTryCCDebounce"][0],
                                      back + TC["tTryCCDebounce"][1] + TC["tVBUSON"], {"vbus": "5", "contract": "6"})
        out += problems
        if on is None:
            return out
        # data not modelled: Unattached.SNK shows as Rd
        return out + self.src_gone(m, P, {"vbus_off": "10", "rd": "9"})

    def td4_7_6(self):
        """Try.SNK DRP Connect SNKAS Test: the tester is a Sink with Accessory
        Support; then with a cable's Ra, the tester taking us for a
        VCONN-powered accessory (PoweredAccessory; its VCONN is not modelled)."""
        out = []
        for ra in (False, True):
            out += self.td4_7_6_once(ra)
            self.cvs.disabled()
            self.emu.run(0.75)
        return out

    def td4_7_6_once(self, ra):
        P, cvs = "TD.4.7.6.V.", self.cvs
        tdrp, dc = TC["tDRP"][0], TC["dcSRC.DRP"][0]
        m = self.tester.trace.mark()
        t0 = cvs.now()
        cvs.unattached_snk(ra=ra)
        lim = int(TC["dcSRC.DRP"][1] * TC["tDRP"][1])
        rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), lim + 50 * MS, t0 + 5 * MS)
        if rp is None or rp - (t0 + 5 * MS) > lim:
            return [F(P + "1", t0, "no Rp within dcSRC.DRP x tDRP")]
        out, rd = [], self.wait_cc(m, lambda e: our_cc(e) == "Rd", TC["tCCDebounce"][1] + 50 * MS, rp)
        if rd is None or rd - rp < TC["tCCDebounce"][0]:
            return [F(P + "2", rp, "no Try.SNK: Rp kept after tCCDebounce (the rest not reached)" if rd is None
                      else f"Rd {ms(rd - rp)} after Rp, not tCCDebounce")]
        self.run_until(rd + TC["tPDDebounce"][1])
        if ra:
            # we look like a VCONN-powered accessory to it (Rd and the cable's
            # Ra): PoweredAccessory (Rp) after tCCDebounce, then Try.SNK (Rd)
            cvs.unattached_src(ra=True)
            self.emu.run(TC["tCCDebounce"][1] / 1e6)
            cvs.unattached_snk(ra=True)
            t = cvs.now()
            back = self.wait_cc(m, lambda e: is_rp(our_cc(e)), TC["tDRPTry"][1] + TC["tPDDebounce"][1] + 50 * MS, t)
            if back is None or back - t < TC["tPDDebounce"][0]:
                return out + [F(P + "10", t, "no TryWait.SRC (Rp) after tPDDebounce of the tester's Try.SNK")]
        else:
            # Unattached.SNK and Unattached.Accessory in turn for tDRPTry, until
            # it sees our Rp (TryWait.SRC) in Unattached.SNK
            end, back = cvs.now() + TC["tDRPTry"][1] + TC["tPDDebounce"][1] + tdrp, None
            while back is None and cvs.now() < end:
                t = cvs.now()
                back = self.wait_cc(m, lambda e: is_rp(our_cc(e)), int(tdrp * (1 - dc)), t, step=0.002)
                if back is None:
                    cvs.unattached_src()
                    self.emu.run(tdrp * dc / 1e6)
                    cvs.unattached_snk()
            if back is None:
                return out + [F(P + "3", rd, "no TryWait.SRC (Rp) after tDRPTry")]
        cvs.attached_snk()
        problems, on = self.as_source(m, P, back, back + TC["tTryCCDebounce"][0],
                                      back + TC["tTryCCDebounce"][1] + TC["tVBUSON"], {"vbus": "4", "contract": "5"})
        out += problems
        if on is None:
            return out
        # data not modelled: Unattached.SNK shows as Rd
        return out + self.src_gone(m, P, {"vbus_off": "8", "rd": "8"})

    def td4_7_5(self):
        """Try.SNK DRP Connect Sink Test, with an active 5 A cable (PD 3.0;
        the PD 2.0 cable in the full set)."""
        self.tester.set("cable", "active")
        self.tester.set("cable_ma", 5000)
        m = self.tester.trace.mark()
        t0 = self.cvs.now()
        self.cvs.unattached_snk(ra=True)
        return self.try_snk_to_src(m, "TD.4.7.5.V.", t0, {
            "rp": "2", "kept": "3", "try": "4", "trywait": "4", "vbus": "6", "early": "8", "contract": "9",
            "vconn": "12", "vbus_off": "20", "rd": "19"})

    def td4_8_1(self):
        """DRP Connect Audio Accessory Test (Audio NO in the VIF)."""
        P, cvs, out = "TD.4.8.1.V.", self.cvs, []
        m = self.tester.trace.mark()
        t0 = cvs.now()
        cvs.set(cc1="Ra", cc2="Ra")
        lim = int(TC["dcSRC.DRP"][1] * TC["tDRP"][1])
        rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), lim + 50 * MS, t0)
        if rp is None or rp - t0 > lim:
            out.append(F(P + "1", t0, "no Rp (Unattached.SRC) within dcSRC.DRP x tDRP"))
        self.emu.run(TC["tAMETimeout"] / 1e6)
        if self.otg_on(m, t0, cvs.now()) is not None:
            out.append(F(P + "5", t0, "VBUS to an Audio Accessory"))
        if any(e["vconn"] for e in self.cc(m) if e["t"] >= t0):
            out.append(F(P + "5", t0, "VCONN to an Audio Accessory"))
        return out

    def td4_8_2(self):
        """DRP Connect Debug Accessory Test (not a Debug Target in the VIF)."""
        P, cvs, out = "TD.4.8.2.V.", self.cvs, []
        m = self.tester.trace.mark()
        t0 = cvs.now()
        cvs.set(cc1="Rd", cc2="Rd")
        lim = int(TC["dcSRC.DRP"][1] * TC["tDRP"][1])
        rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), lim + 50 * MS, t0)
        if rp is None or rp - t0 > lim:
            out.append(F(P + "1", t0, "no Rp (Unattached.SRC) within dcSRC.DRP x tDRP"))
        self.emu.run((TC["tCCDebounce"][1] + TC["tVBUSON"] + 500 * MS) / 1e6)
        on = self.otg_on(m, t0, cvs.now())
        if on is not None:
            out.append(F(P + "3", on, "VBUS to a Debug Accessory (Rd on both CCs)"))
        return out

    def td4_8_3(self):
        """DRP Connect Vconn Accessory Test: Rd on one CC, Ra on the other."""
        m = self.tester.trace.mark()
        t0 = self.cvs.now()
        self.cvs.unattached_snk(ra=True)
        return self.try_snk_to_src(m, "TD.4.8.3.V.", t0, {
            "rp": "1", "try": "2", "trywait": "3", "vbus": "4", "rp_level": "6", "contract": "7", "vconn": "8",
            "discov": "9", "vconn_off": "10", "vbus_off": "11", "rd": "12"})

    def td4_9_2(self):
        """USB Type-C Current Advertisement Test (no BC 1.2 in the VIF)."""
        P, cvs, out = "TD.4.9.2.V.", self.cvs, []
        m = self.tester.trace.mark()
        cvs.unattached_snk()
        rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), 200 * MS, cvs.now())
        if rp is None:
            return [F(P + "1", 0, "no Rp to the tester's Rd")]
        # PD transmission off: the tester reads the capabilities, answers nothing
        self.tester.set("pd", 0)
        cvs.disabled()
        self.emu.run(0.5)
        m = self.tester.trace.mark()
        cvs.unattached_snk(ra=True)
        caps = None
        self.tester.wait(m, lambda ev: any(isinstance(e, pd.Frame) and e.name == "Source_Capabilities"
                                           for e in ev), 1.5)
        caps = next((f for f in self.tester.trace.frames(m) if f.name == "Source_Capabilities"), None)
        self.tester.set("pd", 1)
        if caps is None:
            return out + [F(P + "3", 0, "no Source_Capabilities")]
        pdos = [pd.pdo(w) for w in caps.objects]
        if any(d.get("ma", 0) > 3000 for d in pdos):
            out.append(F(P + "3", caps.t, "a PDO above 3 A with no 5 A cable"))
        ma5 = pdos[0].get("ma", 0)
        want = "Rp-3.0A" if ma5 >= 3000 else "Rp-1.5A" if ma5 >= 1500 else "Rp-default"
        have = at(self.cc(m), caps.t, "ours", ["open", "open"])[0]
        if have != want:
            out.append(F(P + ("4" if want == "Rp-3.0A" else "5" if want == "Rp-1.5A" else "6"), caps.t,
                         f"{have} with a 5 V PDO of {ma5} mA, want {want}"))
        cvs.disabled()
        self.emu.run(0.75)
        m = self.tester.trace.mark()
        self.tester.set("cable", "passive")
        self.tester.set("cable_ma", 3000)
        self.tester.set("rdo", hex(pd.rdo_fixed(1, ma5, no_suspend=True)))
        cvs.unattached_snk(ra=True)
        self.wait_cc(m, lambda e: is_rp(our_cc(e)), 200 * MS, cvs.now())
        self.emu.run(TC["tCCDebounce"][1] / 1e6)
        cvs.attached_snk()
        t0 = cvs.now()
        if not self.contract(m, t0):
            out.append(F(P + "8", t0, "no explicit contract at 5 V"))
        caps = [f for f in self.tester.trace.frames(m) if f.name == "Source_Capabilities"]
        if caps and any(pd.pdo(w).get("ma", 0) > 3000 for w in caps[-1].objects):
            out.append(F(P + "7", caps[-1].t, "a PDO above 3 A with a 3 A cable"))
        self.emu.run(0.2)
        have = at(self.cc(m), cvs.now(), "ours", ["open", "open"])[0]
        if have not in ("Rp-1.5A", "Rp-3.0A"):
            out.append(F(P + "9", cvs.now(), f"{have} with a contract, want 1.5 A or 3.0 A"))
        return out

    def td4_9_3(self):
        """Source PR_Swap Test, through an active cable (data: not
        modelled, so one pass)."""
        P, cvs = "TD.4.9.3.V.", self.cvs
        m = self.tester.trace.mark()
        out, on = self.bring_up_src(m, P, "1", cable="active")
        if on is None:
            return out
        dr0 = self.data_role(m)
        problems, acc = self.swap("PR_Swap", P, "3")
        if acc is None:
            return out + problems
        self.ps_rdy(m, "uut", acc.t, 1.5)
        self.contract(m, acc.t)
        t8 = cvs.now()
        if our_cc(self.cc(m)[-1]) != "Rd":
            out.append(F(P + "3", t8, f"{our_cc(self.cc(m)[-1])} after the PR_Swap, not Rd"))
        if self.data_role(m, acc.t) != dr0:
            out.append(F(P + "4", t8, "the data role changed with the PR_Swap"))
        if self.otg_on(m, t8, t8) is not None:
            out.append(F(P + "5", t8, "VBUS still ours after the PR_Swap"))
        if not self.vconn_at(m, t8):
            out.append(F(P + "6", t8, "no VCONN from us after the PR_Swap (a PUT_V keeps it)"))
        t9 = cvs.now()
        cvs.disabled()
        self.emu.run(TC["tVBUSOFF"] / 1e6)
        if our_cc(self.cc(m)[-1]) == "open" and first_when(self.cc(m), lambda e: our_cc(e) == "Rd", t9) is None:
            out.append(F(P + "8", t9, "no Rd (Unattached.SNK) within tVBUSOFF"))
        return out

    def td4_9_4(self):
        """Source VCONN Swap Test with a passive and an active cable (the
        USB4 re-driver cable is not modelled)."""
        out = []
        for cable in ("passive", "active"):
            out += [F(f.check, f.t, f"{cable} cable: {f.text}") for f in self.td4_9_4_once(cable)]
            self.cvs.disabled()
            self.emu.run(0.75)
        return out

    def td4_9_4_once(self, cable):
        P, cvs = "TD.4.9.4.V.", self.cvs
        m = self.tester.trace.mark()
        out, on = self.bring_up_src(m, P, "1", cable=cable)
        if on is None:
            return out
        vc = next((e["t"] for e in self.cc(m) if e["vconn"]), None)
        if vc is None or vc - on > TC["tVCONNON"]:
            out.append(F(P + "2", on, "no VCONN within tVCONNON of VBUS"))
        had = self.vconn_at(m, cvs.now())
        problems, acc = self.swap("VCONN_Swap", P, "7")
        if acc is None:
            return out + problems
        ps = self.ps_rdy(m, "partner", acc.t, 0.5)
        self.emu.run((TC["tVCONNOFF"] + 10 * MS) / 1e6)
        if had and ps is not None:
            off = first_when(self.cc(m), lambda e: not e["vconn"], acc.t)
            if off is None or off - ps.end > TC["tVCONNOFF"]:
                out.append(F(P + "3", ps.end, "VCONN not off within tVCONNOFF of the tester's PS_RDY"))
            elif cable == "active" and off < ps.end:
                out.append(F(P + "5", off, "VCONN off before the tester's PS_RDY"))
        if not self.vif.get("VCONN_Swap_To_On_Supported"):
            return out
        self.emu.run(0.2)
        problems, acc = self.swap("VCONN_Swap", P, "8")
        if acc is None:
            return out + problems
        ps = self.ps_rdy(m, "uut", acc.t, 0.5)
        von = next((e["t"] for e in self.cc(m) if e["vconn"] and e["t"] >= acc.t), None)
        if ps is None or von is None or von > ps.t:
            out.append(F(P + "4", acc.t, "no PS_RDY" if ps is None else "VCONN not on before its PS_RDY"))
        if cable == "active" and von is not None:
            self.emu.run(1.0)
            t = cvs.now()
            if not holds(self.cc(m), lambda e: e["vconn"], von, t):
                out.append(F(P + "6", von, "VCONN not kept until the tester went"))
        return out

    def td4_9_5(self):
        """Source Alternate Modes Test: the tester a DisplayPort UFP_D (USB
        data and SBU: not modelled)."""
        P, cvs, out = "TD.4.9.5.V.", self.cvs, []
        if not self.vif.get("Type_C_Can_Act_As_Host"):
            out.append(F(P + "1", 0, "Type_C_Can_Act_As_Host is NO"))
        self.tester.set("dp", 1)
        m = self.tester.trace.mark()
        t0 = cvs.now()
        cvs.unattached_snk(ra=True)
        rp = self.wait_cc(m, lambda e: is_rp(our_cc(e)), TC["tDRP"][1] + 50 * MS, t0)
        if rp is None:
            return out + [F(P + "2", t0, "no Rp to the tester's Rd")]
        cvs.attached_snk()
        problems, on = self.as_source(m, P, rp, rp, rp + TC["tCCDebounce"][1] + TC["tDRPTry"][1]
                                      + TC["tPDDebounce"][1] + TC["tTryCCDebounce"][1] + TC["tVBUSON"],
                                      {"vbus": "3", "contract": "3"})
        out += problems
        if on is None:
            return out
        left = first_when(self.cc(m), lambda e: not is_rp(our_cc(e)), rp)
        if min(left or on, on) - rp < TC["tCCDebounce"][0]:
            out.append(F(P + "2", rp, f"AttachWait.SRC {ms(min(left or on, on) - rp)}, not tCCDebounce"))
        fr = uut_frames(self, m, on)
        ready = next((f for f in self.tester.trace.frames(m) if f.name == "PS_RDY" and f.t >= on), None)
        early = [f for f in fr if vdm_cmd(f) and ready is not None and f.t < ready.t]
        if early:
            out.append(F(P + "5", early[0].t, "a structured VDM during the contract negotiation"))
        self.emu.run(1.0)
        if any(vdm_cmd(f) and vdm_cmd(f)[0] == 4 for f in uut_frames(self, m, on)):
            out += self.src_gone(m, P, {"rd": "8", "vbus_off": "10", "vconn_off": "11"})
        return out

    def td4_10_1(self):
        """Sink Power Sub-States Test: what the charger may draw follows the
        tester's Rp (no PD from the tester; enumeration steps: data)."""
        P, cvs, out = "TD.4.10.1.V.", self.cvs, []
        dflt = RP_MA["Rp-default"]

        def attach(rp):
            m = self.tester.trace.mark()
            cvs.unattached_src(rp=RP[rp])
            self.wait_cc(m, lambda e: our_cc(e) == "Rd", 200 * MS, cvs.now())
            self.emu.run(TC["tCCDebounce"][1] / 1e6)
            t = cvs.now()
            cvs.attached_src(pd_on=False)
            return m, t

        def change(m, rp):
            t = cvs.now()
            cvs.set(cc1=RP[rp])
            self.emu.run(0.3)
            return t

        m, t3 = attach("Rp-default")
        self.emu.run(0.3)
        out += self.sink_limit_problems(m, P + "2", dflt, t3, cvs.now(), "Rp default")
        seq = [("Rp-1.5A", "3", "4", dflt), ("Rp-default", None, "5", None), ("Rp-3.0A", "6", "7", dflt),
               ("Rp-1.5A", None, "8", None), ("Rp-3.0A", "9", "10", 1500), ("Rp-default", None, "11", None)]
        for rp, v_before, v_after, before_ma in seq:
            t = change(m, rp)
            if v_before:
                out += self.sink_limit_problems(m, P + v_before, before_ma, t, t + TC["tPDDebounce"][0],
                                                f"before tPDDebounce of {rp}")
                out += self.sink_limit_problems(m, P + v_after, RP_MA[rp], t + TC["tPDDebounce"][1], t + 300 * MS,
                                                f"after tPDDebounce of {rp}")
            else:
                out += self.sink_limit_problems(m, P + v_after, RP_MA[rp], t + TC["tSinkAdj"], t + 300 * MS,
                                                f"after tSinkAdj of {rp}")
        for rp, v_before, v_after in (("Rp-1.5A", "12", "13"), ("Rp-3.0A", "16", "17")):
            cvs.disabled()
            self.emu.run(0.2)
            m, t = attach(rp)
            self.emu.run(0.3)
            out += self.sink_limit_problems(m, P + v_before, dflt, t, t + TC["tPDDebounce"][0],
                                            f"attached at {rp}, before tPDDebounce")
            out += self.sink_limit_problems(m, P + v_after, RP_MA[rp], t + TC["tPDDebounce"][1], cvs.now(),
                                            f"attached at {rp}")
        return out

    def td4_10_2(self):
        """Sink Power Precedence Test: the tester's Rp, then a PD contract
        over it, then Rp default after a Hard Reset (USB configurations and
        BC 1.2: data, not modelled)."""
        P, cvs, out = "TD.4.10.2.V.", self.cvs, []
        self.tester.set("cable", "active")
        self.tester.set("cable_ma", 5000)

        def attach_rp_default():
            m = self.tester.trace.mark()
            cvs.unattached_src(ra=True)
            self.wait_cc(m, lambda e: our_cc(e) == "Rd", TC["tDRP"][1] + 50 * MS, cvs.now())
            self.emu.run(TC["tCCDebounce"][1] / 1e6)
            cvs.attached_src(pd_on=False)
            self.emu.run(0.3)
            return m

        def to_rp(m, rp, v, limit, what, extra=0):
            t = cvs.now()
            cvs.set(cc1=RP[rp])
            self.emu.run((TC["tSinkAdj"] + extra + 300 * MS) / 1e6)
            return self.sink_limit_problems(m, P + v, limit, t + TC["tSinkAdj"] + extra, cvs.now(), what)

        m = attach_rp_default()
        out += to_rp(m, "Rp-3.0A", "11", 3000, "Rp 3.0 A")
        cvs.disabled()
        self.emu.run(0.2)
        m = attach_rp_default()
        out += to_rp(m, "Rp-3.0A", "22", 3000, "Rp 3.0 A")
        # PD: Rp 1.5 A and one 5 V 1.5 A PDO
        self.tester.set("pdos", "5000:1500")
        cvs.set(cc1=RP["Rp-1.5A"])
        t = cvs.now()
        self.tester.set("role", "src")
        if not self.contract(m, t):
            return out + [F(P + "23", t, "no explicit contract at 5 V 1.5 A")]
        ready = cvs.now()
        self.emu.run(0.3)
        out += self.sink_limit_problems(m, P + "24", 1500, ready + TC["tSinkAdj"], cvs.now(), "a 1.5 A contract")
        out += to_rp(m, "Rp-3.0A", "29", 1500, "a 1.5 A contract, Rp 3.0 A", extra=500 * MS)
        # Hard Reset, Rp default, no PD from the tester
        t = cvs.now()
        self.tester.send("Hard_Reset")
        cvs.set(cc1=RP["Rp-default"])
        self.tester.set("pd", 0)
        self.emu.run(3.0)
        back = next((e["t"] for e in events(self, m, "vbus") if e["t"] > t and e["mv"] >= pd.V_SAFE5V_MIN
                     and any(x["t"] > t and x["mv"] <= pd.V_SAFE0V_MAX for x in events(self, m, "vbus")
                             if x["t"] < e["t"])), t)
        v, limit = (("31", 150) if self.vif.get("Device_Speed", 0) else ("30", 100)) \
            if self.vif.get("Type_C_Can_Act_As_Device") else ("32", 500)
        out += self.sink_limit_problems(m, P + v, limit, back + TC["tSinkAdj"], cvs.now(),
                                        "Rp default after a Hard Reset, no PD")
        self.tester.set("pd", 1)
        return out

    def td4_10_4(self):
        """Sink PR_Swap Test (data: one pass)."""
        P, cvs = "TD.4.10.4.V.", self.cvs
        m = self.tester.trace.mark()
        out, t = self.bring_up_snk(m, P, "1", "2")
        if t is None:
            return out
        dr0 = self.data_role(m)
        problems, acc = self.swap("PR_Swap", P, "4")
        if acc is None:
            return out + problems
        self.ps_rdy(m, "uut", acc.t, 1.5)
        self.contract(m, acc.t)
        t9 = cvs.now()
        if self.otg_on(m, t9, t9) is None or not is_rp(our_cc(self.cc(m)[-1])):
            out.append(F(P + "4", t9, "not the source after the PR_Swap (VBUS and Rp)"))
        if any(e["vconn"] for e in self.cc(m) if e["t"] >= acc.t):
            out.append(F(P + "5", acc.t, "VCONN from us after the PR_Swap"))
        if self.data_role(m, acc.t) != dr0:
            out.append(F(P + "6", t9, "the data role changed with the PR_Swap"))
        self.emu.run(0.5)
        return out + self.src_gone(m, P, {"rd": "8", "vbus_off": "9"})

    def td4_10_5(self):
        """Sink VCONN_Swap Test with a passive and an active cable (the USB4
        re-driver cable is not modelled)."""
        out = []
        for cable in ("passive", "active"):
            out += [F(f.check, f.t, f"{cable} cable: {f.text}") for f in self.td4_10_5_once(cable)]
            self.cvs.disabled()
            self.emu.run(0.75)
        return out

    def td4_10_5_once(self, cable):
        P, cvs = "TD.4.10.5.V.", self.cvs
        m = self.tester.trace.mark()
        out, t = self.bring_up_snk(m, P, "1", "2", cable=cable)
        if t is None:
            return out
        problems, acc = self.swap("VCONN_Swap", P, "3")
        if acc is None:
            return out + problems
        ps = self.ps_rdy(m, "uut", acc.t, 0.5)
        von = next((e["t"] for e in self.cc(m) if e["vconn"] and e["t"] >= acc.t), None)
        if ps is None or von is None or von > ps.t:
            return out + [F(P + "3", acc.t, "no PS_RDY" if ps is None else "no VCONN before its PS_RDY"
                            if von is None or von > ps.t else "")]
        if cable == "active":
            self.emu.run(2.0)
        if not self.vif.get("VCONN_Swap_To_Off_Supported"):
            return out
        self.emu.run(0.2)
        problems, acc = self.swap("VCONN_Swap", P, "4")
        if acc is None:
            return out + problems
        ps = self.ps_rdy(m, "partner", acc.t, 0.5)
        if ps is None:
            return out + [F(P + "4", acc.t, "the swap back did not complete")]
        self.emu.run((TC["tVCONNOFF"] + 10 * MS) / 1e6)
        off = first_when(self.cc(m), lambda e: not e["vconn"], acc.t)
        if off is None or off - ps.end > TC["tVCONNOFF"]:
            out.append(F(P + "5", ps.end, "VCONN not off within tVCONNOFF of the tester's PS_RDY"))
        elif cable == "active" and off < ps.end:
            out.append(F(P + "6", off, "VCONN off before the tester's PS_RDY"))
        return out

    def td4_10_6(self):
        """Sink Alternate Mode Test: what Discover Identity and Discover
        SVIDs say against the VIF (Billboard: data, not modelled)."""
        P, cvs = "TD.4.10.6.V.", self.cvs
        m = self.tester.trace.mark()
        out, t = self.bring_up_snk(m, P, "2", "3")
        if t is None:
            return out

        def ask(send):
            mk = self.tester.trace.mark()
            send()
            self.tester.wait(mk, lambda ev: any(isinstance(e, pd.Frame) and e.sender == "uut" and vdm_cmd(e)
                                                for e in ev), 0.2)
            return next((f for f in uut_frames(self, mk) if vdm_cmd(f)), None)

        idn = ask(lambda: self.tester.send("Discover_Identity"))
        acked = idn is not None and vdm_cmd(idn) == (1, 1)
        modal = acked and len(idn.objects) > 1 and bool((idn.objects[1] >> 26) & 1)
        if modal and not self.vif.get("Type_C_Is_Alt_Mode_Adapter"):
            out.append(F(P + "1", idn.t, "Modal Operation Supported, Type_C_Is_Alt_Mode_Adapter is NO"))
        if modal and not self.vif.get("Modal_Operation_Supported_SOP"):
            out.append(F(P + "14", idn.t, "Modal Operation Supported, Modal_Operation_Supported_SOP is NO"))
        svids = ask(lambda: self.tester.send_msg("Vendor_Defined", [0xFF00A002], source=True, dfp=True))
        listed = svids is not None and vdm_cmd(svids) == (2, 1) and any(svids.objects[1:])
        if modal and not listed:
            out.append(F(P + "15", t, "Modal Operation Supported, no SVIDs"))
        if not modal and listed:
            out.append(F(P + "16", svids.t, "SVIDs with no Modal Operation Supported"))
        # the rest (Enter Mode, Billboard) is for modal UFPs: not this VIF
        return out

    def td4_11_1(self):
        """DR_Swap Test: the PD data role in our headers stands for the USB
        link (not modelled)."""
        P, cvs = "TD.4.11.1.V.", self.cvs
        m = self.tester.trace.mark()
        out, t = self.bring_up_snk(m, P, "8", "9", cable="active")
        if t is not None:
            problems, acc = self.swap("DR_Swap", P, "13")
            out += problems
            if acc is not None:
                self.emu.run(0.2)
                t8 = cvs.now()
                if self.otg_on(m, acc.t, t8) is not None:
                    out.append(F(P + "10", acc.t, "VBUS from us after the DR_Swap"))
                if any(e["vconn"] for e in self.cc(m) if e["t"] >= acc.t):
                    out.append(F(P + "11", acc.t, "VCONN from us after the DR_Swap"))
                if not holds(self.cc(m), lambda e: our_cc(e) == "Rd", acc.t, t8):
                    out.append(F(P + "12", acc.t, "Rd not kept through the DR_Swap"))
                self.tester.send("Get_Status")
                self.emu.run(0.1)
                if self.data_role(m, acc.end) != 1:
                    out.append(F(P + "13", acc.t, "not the DFP after the DR_Swap"))
                if self.vif.get("DR_Swap_To_UFP_Supported"):
                    if self.vif.get("Type_C_Port_On_Hub"):
                        out.append(F(P + "15", 0, "DR_Swap_To_UFP_Supported on a hub port"))
                    problems, acc = self.swap("DR_Swap", P, "17")
                    out += problems
                    if acc is not None:
                        self.tester.send("Get_Status")
                        self.emu.run(0.2)
                        if not holds(self.cc(m), lambda e: our_cc(e) == "Rd", acc.t, cvs.now()):
                            out.append(F(P + "16", acc.t, "Rd not kept through the DR_Swap"))
                        if self.data_role(m, acc.end) != 0:
                            out.append(F(P + "17", acc.t, "not the UFP after the DR_Swap back"))
        cvs.disabled()
        self.emu.run(0.75)
        m = self.tester.trace.mark()
        problems, on = self.bring_up_src(m, P, "19", cable="active")
        out += problems
        if on is None:
            return out
        problems, acc = self.swap("DR_Swap", P, "23")
        out += problems
        if acc is None:
            return out
        self.emu.run(0.2)
        t16 = cvs.now()
        if not holds(events(self, m, "vbus"), lambda e: e["mv"] >= pd.V_SAFE5V_MIN, acc.t, t16):
            out.append(F(P + "20", acc.t, "VBUS not kept through the DR_Swap"))
        if self.vconn_at(m, acc.t) and not holds(self.cc(m), lambda e: e["vconn"], acc.t, t16):
            out.append(F(P + "21", acc.t, "VCONN not kept through the DR_Swap"))
        if not holds(self.cc(m), lambda e: is_rp(our_cc(e)), acc.t, t16):
            out.append(F(P + "22", acc.t, "Rp not kept through the DR_Swap"))
        self.tester.send("Get_Status")
        self.emu.run(0.1)
        if self.data_role(m, acc.end) != 0:
            out.append(F(P + "23", acc.t, "not the UFP after the DR_Swap"))
        if self.vif.get("DR_Swap_To_DFP_Supported"):
            problems, acc = self.swap("DR_Swap", P, "27")
            out += problems
            if acc is not None:
                self.tester.send("Get_Status")
                self.emu.run(0.2)
                if not holds(self.cc(m), lambda e: is_rp(our_cc(e)), acc.t, cvs.now()):
                    out.append(F(P + "26", acc.t, "Rp not kept through the DR_Swap"))
                if self.data_role(m, acc.end) != 1:
                    out.append(F(P + "27", acc.t, "not the DFP after the DR_Swap back"))
        return out


@with_gaps
@with_scenarios
class TypeCDeadBatteryTest(TypeCCase):
    """TD 4.11.2, Sink Dead Battery Test: the board comes up from VBUS with
    a dead battery. Its own emulator: the tester is attached (Rp default, the
    cable's Ra, VBUS) before the first instruction. Before that the chip is
    unpowered (its dead-battery Rd: hardware), and so is the charger's
    input current limit until the firmware first sets it (ILIM_HIZ:
    hardware); what the firmware does from then on is checked."""

    SCENARIOS = {"TD.4.11.2": "td4_11_2"}

    @classmethod
    def setUpClass(cls):
        if not FULL:
            raise unittest.SkipTest("full set only (F1EMU_CTS=full)")
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_PD_TRACE": "pd.trace", "M33MU_FUSB302_LOG": "fusb302.log",
                                **DEAD_BATTERY}).start()
        cls.tester = pd.Tester(cls.emu)
        cls.vif = cls.tester.vif
        cls.results = {}
        for name, value in (("cable", "passive"), ("partner", "manual"), ("pd", 0), ("cc1", "default"),
                            ("cc2", "Ra"), ("vbus", 5000)):
            cls.tester.set(name, value)
        Device(cls.emu).boot()

    def scenario(self, name):
        if name not in self.results:
            self.cvs = Cvs(self)
            self.results[name] = getattr(self, self.SCENARIOS[name])()
        return self.results[name]

    def td4_11_2(self):
        P, out = "TD.4.11.2.V.", []
        if not self.vif.get("Port_Battery_Powered"):
            out.append(F(P + "1", 0, "a battery, Port_Battery_Powered is NO"))
        self.run_until(1000 * MS + TC["tDRP"][1])
        cc = self.cc(0)
        now = cc[-1]["ours"] if cc else ["open", "open"]
        if now != ["Rd", "Rd"]:
            out.append(F(P + "4", self.cvs.now(), f"{now[0]} on CC1, {now[1]} on CC2, not Rd on both"))
        # the charger's limit to 1 s after VBUS, once the ILIM pin is out of it
        out += self.sink_limit_problems(0, P + "5", 500, 0, 1000 * MS, "a dead battery, 1 s after VBUS")
        if all(e.get("ilim") for e in events(self, 0, "sink") if e["t"] <= 1000 * MS):
            out.append(F(P + "5", 0, "the charger's limit left to its ILIM pin for 1 s after VBUS"))
        self.emu.run(2.0)
        rp = next((e for e in self.cc(0) if any(is_rp(x) for x in e["ours"])), None)
        if rp is not None:
            out.append(F(P + "3", rp["t"], f"Rp ({rp['ours']}) with a dead battery"))
        return out


if __name__ == "__main__":
    unittest.main()
