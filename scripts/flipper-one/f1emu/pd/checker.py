"""The CTS common checks (USB PD CTS Q4 2026, section 3.1) over a stretch
of the trace, and the failures they give."""

from .messages import DATA_NDO, REV2, REV3, pdo, rdo, scedb, skedb
from .timing import T
from .trace import Frame


def allows(entry, f):
    """Whether an allowed or known check, "<check>[:<cause>]", covers failure
    f: the check itself or a check under it ("COMMON.CHECK.PD.5" covers
    #1 and #2); a failure with a cause only when the entry names it."""
    check, _, cause = entry.partition(":")
    if f.check != check and not f.check.startswith(check + "#"):
        return False
    return cause == (f.cause or "")


def allowed(f, entries):
    return any(allows(a, f) for a in entries)


class Failure:
    """A check that failed: the CTS check ("COMMON.CHECK.PD.7#4"), when, what;
    `cause` where one check covers different faults (the field that is
    wrong: "msg_id", "data_role", ...), so a known one can be told apart
    from a new one under the same check."""

    def __init__(self, check, t, text, cause=None):
        self.check = check
        self.t = t
        self.text = text
        self.cause = cause

    @property
    def key(self):
        """The check with its cause: what a known gap names."""
        return f"{self.check}:{self.cause}" if self.cause else self.check

    def __repr__(self):
        return f"{self.key} at {self.t} us: {self.text}"


# SPR normative fixed voltages by PDP (PD R3.2 table 3.1), mV
_NORMATIVE = ((15000, (5000,)), (27000, (5000, 9000)), (45000, (5000, 9000, 15000)),
              (100000, (5000, 9000, 15000, 20000)))
# PPS Prog voltage classes (PD R3.2 tables 3.4, 4.2): max mV of the class
_PPS_CLASS = {9000: 11000, 15000: 16000, 20000: 21000}


class Checker:
    """Runs the common checks of CTS 3.1 over the events of one test: the
    UUT's frames (PD.2, .3, .5, .6, .7, .8, .10, .11, .12, .15). uut_role
    is the UUT's power role when the stretch starts, "source" or "sink";
    rev the test condition's revision (3 or 2). allow: check IDs (as
    "COMMON.CHECK.PD.5#1" or a prefix) that this test expects to break."""

    def __init__(self, vif, uut_role, rev=3, allow=(), fresh=True):
        self.vif = vif
        self.fresh = fresh  # the stretch starts at attach: MessageIDs from 0
        self.role0 = uut_role
        self.rev = REV3 if rev == 3 else REV2
        self.allow = tuple(allow)
        self.failures = []

    def fail(self, check, t, text, cause=None):
        f = Failure(check, t, text, cause)
        if not allowed(f, self.allow):
            self.failures.append(f)

    def fail_each(self, check, t, prefix, bad):
        """One failure of `check` per cause in bad, a list of (cause, text)."""
        causes = {}
        for cause, text in bad:
            causes.setdefault(cause, []).append(text)
        for cause, texts in causes.items():
            self.fail(check, t, prefix + ", ".join(texts), cause)

    def run(self, events):
        self.source = self.role0 == "source"
        self.dfp = self.source
        self.tester_requested = False      # a Request from the tester since attach or Hard Reset
        self.aligned = not self.source     # Revision Alignment done: a source's runs to the tester's Request
        self.detached = False              # the UUT's CC open (Error Recovery, detach): a new session follows
        self.last_caps = None              # the last Source_Capabilities either way (words)
        self.prev = {}                     # sop -> the UUT's last frame (not GoodCRC)
        self.acked = {}                    # sop -> it got its GoodCRC
        self.expect_zero = {"SOP", "SOP1", "SOP2"} if self.fresh else set()  # the next UUT MessageID must be 0
        self.prs = None                    # PR_Swap accepted: who sent the Accept
        self.prs_to_sink = False           # the UUT is a sink now, the new source's PS_RDY still to come
        self.drs_accept = None             # the UUT's DR_Swap Accept waiting for its GoodCRC
        self.last_partner = None
        frames = [e for e in events if isinstance(e, Frame) or e.get("ev") == "cc"]
        cc_t = [e["t"] for e in frames if not isinstance(e, Frame)]
        cc_i = 0
        for i, f in enumerate(frames):
            if not isinstance(f, Frame):
                cc_i += 1
                self._cc(f, cc_t[cc_i] - f["t"] if cc_i < len(cc_t) else None)
                continue
            nxt = next((e for e in frames[i + 1:] if isinstance(e, Frame)), None)
            if f.signal:
                self._reset_signal(f)
            elif f.sender == "partner":
                self._partner_frame(f, nxt)
            else:
                self._uut_frame(f, nxt)
        return self.failures

    # roles, MessageIDs, swaps

    def _cc(self, e, lasts):
        """The UUT's CC open for tDRPTransition or longer (lasts, us; None:
        to the end) ends the session (Error Recovery, detach); the next one
        starts afresh: MessageIDs from 0, the roles of its attach (Rp:
        source and DFP, Rd: sink and UFP), no Revision Alignment yet."""
        ours = e["ours"]
        if ours == ["open", "open"] and (lasts is None or lasts >= 1000):
            if not self.detached:
                self.detached = True
                self.expect_zero = {"SOP", "SOP1", "SOP2"}
                self.prev.clear()
                self.acked.clear()
                self.prs = None
                self.prs_to_sink = False
                self.drs_accept = None
                self.last_partner = None
                self.last_caps = None
                self.tester_requested = False
            return
        if self.detached:
            self.source = any(x.startswith("Rp") for x in ours)
            self.dfp = self.source
            self.aligned = not self.source

    def _reset_signal(self, f):
        if f.sop == "HARD_RESET":
            if f.sender == "uut":
                self.fail("COMMON.CHECK.PD.5#2", f.t, "the UUT sent Hard Reset")
            self.expect_zero = {"SOP", "SOP1", "SOP2"}
            self.prev.clear()
            self.dfp = self.source
            self.tester_requested = False
            self.aligned = not self.source
            self.prs = None
            self.prs_to_sink = False
        else:
            if f.sender == "uut":
                self.fail("COMMON.CHECK.PD.5#2", f.t, "the UUT sent Cable Reset")
            self.expect_zero |= {"SOP1", "SOP2"}

    def _partner_frame(self, f, nxt):
        if not f.crc_ok or f.overlap or f.sop != "SOP":
            return
        if f.name != "GoodCRC":
            self.last_partner = f
            self._check_goodcrc(f, nxt)
            if f.name == "Soft_Reset":
                self.expect_zero.add("SOP")
            if f.name == "PS_RDY" and self.prs_to_sink:
                self._startup()
            if f.name == "Request":
                self.tester_requested = True
                self.aligned = True
            if f.name == "Source_Capabilities":
                self.last_caps = f.objects
            if f.name == "Accept" and self._pending_swap(f) == "PR_Swap":
                self.prs = "partner"
            if f.name == "Accept" and self._pending_swap(f) == "DR_Swap":
                self.dfp = not self.dfp  # once our GoodCRC to it is out
            return
        # the tester's GoodCRC to one of ours
        p = self.prev.get(f.sop)
        if p is not None and f.msg_id == p.msg_id:
            self.acked[f.sop] = True
            if self.drs_accept is p:
                self.dfp = not self.dfp
                self.drs_accept = None

    def _startup(self):
        """A PR_Swap ends in PE_SRC_Startup or PE_SNK_Startup, which reset the
        protocol layer (PD R3.2 §9.2.3.1, §9.2.4.1): MessageIDs from 0."""
        self.prs_to_sink = False
        self.expect_zero.add("SOP")

    def _pending_swap(self, accept):
        """The swap an Accept answers: the other side's last request."""
        other = self.prev.get("SOP") if accept.sender == "partner" else self.last_partner
        return other.name if other is not None and other.name in ("PR_Swap", "DR_Swap") else None

    def _check_goodcrc(self, f, nxt):
        """COMMON.CHECK.PD.3: the UUT's GoodCRC to the tester's frame f."""
        if nxt is None or nxt.sender != "uut" or nxt.name != "GoodCRC" or nxt.t - f.end > T["tCtsGoodCRC"]:
            self.fail("COMMON.CHECK.PD.3#1", f.end, f"no GoodCRC to {f.name}")
            return
        if nxt.t - f.end > T["tTransmit"]:
            self.fail("COMMON.CHECK.PD.3#1", nxt.t, f"GoodCRC to {f.name} {nxt.t - f.end} us after it, "
                      f"tTransmit is {T['tTransmit']}")
        bad = []
        if nxt.ext:
            bad.append(("ext", "Extended set"))
        if nxt.msg_id != f.msg_id:
            bad.append(("msg_id", f"MessageID {nxt.msg_id}, not {f.msg_id}"))
        if nxt.power_role != self.source:
            bad.append(("power_role", f"Port Power Role {nxt.power_role}"))
        if nxt.data_role != self.dfp:
            bad.append(("data_role", f"Port Data Role {nxt.data_role}"))
        if f.rev == REV2 and nxt.rev != REV2:
            bad.append(("rev", f"Specification Revision {nxt.rev} to a revision 2.0 message"))
        if nxt.rev == 3:
            bad.append(("rev", "Specification Revision 11b"))
        if nxt.ndo or len(nxt.payload):
            bad.append(("size", "data after the header"))
        if bad:
            self.fail_each("COMMON.CHECK.PD.3#2", nxt.t, "GoodCRC to " + f.name + ": ", bad)

    def _uut_frame(self, f, nxt):
        self.detached = False
        if f.name == "GoodCRC":
            return  # checked against the frame it answers
        if not f.crc_ok and not f.overlap:
            return
        self._check_header(f)
        if f.sop != "SOP":
            return
        if f.name == "Soft_Reset":
            self.fail("COMMON.CHECK.PD.5#1", f.t, "the UUT sent Soft_Reset")
        if f.name == "Accept" and self._pending_swap(f) == "PR_Swap":
            self.prs = "uut"
        if f.name == "Accept" and self._pending_swap(f) == "DR_Swap":
            self.drs_accept = f
        ctl = not f.ext and f.ndo == 0
        if ctl and (len(f.payload) != 0):
            self.fail("COMMON.CHECK.PD.6#1", f.t, f"{f.name}: {len(f.payload)} bytes after the header")
        if f.ext:
            self._check_ext(f)
        name = f.name
        if name == "Source_Capabilities":
            self._check_src_caps(f)
            self.last_caps = f.objects
        elif name == "Sink_Capabilities":
            self._check_snk_caps(f)
        elif name == "Request":
            self._check_request(f)
        elif name == "Source_Capabilities_Extended":
            self._check_scedb(f)
        elif name == "Sink_Capabilities_Extended":
            self._check_skedb(f)

    def _check_header(self, f):
        """COMMON.CHECK.PD.2."""
        bad = []
        sop = f.sop
        swapped = False
        if sop == "SOP":
            if self.prs is not None and f.name == "PS_RDY":
                self.source = not self.source  # the UUT's PS_RDY in a PR_Swap carries its new role
                self.prs = None
                swapped = True
            if f.name == "Request" and f.power_role != 0:
                bad.append(("power_role", "Request with Port Power Role Source"))
            elif f.power_role != self.source:
                bad.append(("power_role", f"Port Power Role {f.power_role}, the UUT is a {'source' if self.source else 'sink'}"))
            if f.data_role != self.dfp:
                bad.append(("data_role", f"Port Data Role {f.data_role}, the UUT is a {'DFP' if self.dfp else 'UFP'}"))
        else:
            if f.data_role:
                bad.append(("data_role", "Port Data Role set on SOP'/SOP''"))
            if f.power_role:
                bad.append(("cable_plug", "Cable Plug set by a port"))
        if self.source and not self.aligned and sop == "SOP":
            if f.rev != REV3:
                bad.append(("rev", f"Specification Revision {f.rev} before Revision Alignment, not 10b"))
        elif f.rev != self.rev:
            bad.append(("rev", f"Specification Revision {f.rev}, the test runs at {self.rev}"))
        # sizes
        n = len(f.payload)
        if not f.ext and n != 4 * f.ndo:
            bad.append(("size", f"{f.ndo} data objects but {n} bytes"))
        if f.ext:
            eh = f.ext_header or 0
            if eh >> 15 and n != 4 * f.ndo:
                bad.append(("size", f"chunked: {f.ndo} data objects but {n} bytes"))
            if not eh >> 15 and f.ndo:
                bad.append(("size", "unchunked with data objects"))
        if not f.ext and f.name in DATA_NDO and f.ndo != DATA_NDO[f.name]:
            bad.append(("size", f"{f.name} with {f.ndo} data objects"))
        # MessageID
        prev = self.prev.get(sop)
        retry = prev is not None and not self.acked.get(sop, False) and prev.raw == f.raw
        if retry:
            return self._header_verdict(f, bad)
        if f.name == "Soft_Reset" or sop in self.expect_zero:
            if f.msg_id != 0:
                bad.append(("msg_id", f"MessageID {f.msg_id}, 0 expected"))
        elif prev is not None:
            want = (prev.msg_id + 1) & 7
            if f.msg_id != want:
                bad.append(("msg_id", f"MessageID {f.msg_id}, {want} expected after {prev.msg_id}"))
        self.expect_zero.discard(sop)
        self.prev[sop] = f
        self.acked[sop] = False
        if swapped and self.source:
            self._startup()  # the new source's PS_RDY is the UUT's own
        elif swapped:
            self.prs_to_sink = True
        self._header_verdict(f, bad)

    def _header_verdict(self, f, bad):
        if bad:
            self.fail_each("COMMON.CHECK.PD.2#1", f.t, f"{f.name}: ", bad)

    def _check_ext(self, f):
        """COMMON.CHECK.PD.10."""
        eh = f.ext_header or 0
        bad = []
        chunked = eh >> 15 & 1
        # unchunked only when both ends say so; the partner model never does
        if not chunked:
            bad.append(("chunked", "Chunked bit clear"))
        if chunked:
            size = eh & 0x1FF
            body = f.payload[2:]
            if size <= 26 and any(body[size:]):
                bad.append(("padding", "padding not zero"))
        if not chunked and (eh >> 11) & 0xF:
            bad.append(("chunk_number", "Chunk Number set in an unchunked message"))
        if eh >> 9 & 1:
            bad.append(("reserved", "reserved bit 9 set"))
        size = eh & 0x1FF
        want = {"Source_Capabilities_Extended": 25, "Get_Battery_Status": 1, "Battery_Capabilities": 9}.get(f.name)
        if f.name == "Status":
            want = 7 if f.sop == "SOP" else 2
        if want is not None and size != want:
            bad.append(("data_size", f"Data Size {size}, {want} expected"))
        if f.name == "Manufacturer_Info" and not 5 <= size <= 26:
            bad.append(("data_size", f"Data Size {size}"))
        if bad:
            self.fail_each("COMMON.CHECK.PD.10#1", f.t, f"{f.name}: ", bad)

    def _full_capability(self, words):
        """FULL CAPABILITY ONLY checks run (CTS table 8 and COMMON.CHECK.PD.7):
        always with invariant PDOs, else when the PDOs are the VIF's."""
        def key(w):
            return w & 0xC03FFFFF if w >> 30 == 0 else w
        return bool(self.vif.get("Has_Invariant_PDOs")) or [key(w) for w in words] == [key(w) for w in
                                                                                   self.vif.src_pdos]

    def _check_src_caps(self, f):
        """COMMON.CHECK.PD.7."""
        vif = self.vif
        words = f.objects
        p = [pdo(w) for w in words]
        t = f.t
        if not self.source:
            if self.last_partner is None or self.last_partner.name != "Get_Source_Cap":
                self.fail("COMMON.CHECK.PD.7#2", t, "a sink UUT sent Source_Capabilities unasked")
        for d in p:
            if (d.get("ma", 0) > 3000 or d.get("mv", 0) > 20000 or d.get("max_mv", 0) > 21000) \
                    and not vif.get("Captive_Cable"):
                self.fail("COMMON.CHECK.PD.7#1", t, f"{d} without cable discovery")
        full = self._full_capability(words)
        if full:
            want = len(vif.src_pdos) - (sum(1 for w in vif.src_pdos if w >> 30 == 3) if self.rev == REV2 else 0)
            if len(words) != want:
                self.fail("COMMON.CHECK.PD.7#3", t, f"{len(words)} PDOs, the VIF has {want}")
        if not p:
            return
        first, bad = p[0], []
        if first["kind"] != "fixed":
            bad.append(("kind", "not a fixed supply"))
        else:
            if first["drp"] != vif.drp:
                bad.append(("drp", f"Dual-Role Power {first['drp']}"))
            if not vif.get("USB_Suspend_May_Be_Cleared") and not first["usb_suspend"]:
                bad.append(("usb_suspend", "USB Suspend Supported clear, USB_Suspend_May_Be_Cleared is NO"))
            if first["unconstrained"] != bool(vif.get("Unconstrained_Power")):
                bad.append(("unconstrained", f"Unconstrained Power {first['unconstrained']}"))
            if first["usb_comms"] != bool(vif.get("USB_Comms_Capable")):
                bad.append(("usb_comms", f"USB Communications Capable {first['usb_comms']}"))
            if first["drd"] != bool(vif.get("DR_Swap_To_UFP_Supported") or vif.get("DR_Swap_To_DFP_Supported")):
                bad.append(("drd", f"Dual-Role Data {first['drd']}"))
            if self.rev == REV3 and first["epr"] != bool(vif.get("EPR_Supported_As_Src")):
                bad.append(("epr", f"EPR Mode Capable {first['epr']}"))
            if self.rev == REV3 or not self.tester_requested:
                if first["unchunked"] != bool(vif.get("Unchunked_Extended_Messages_Supported")):
                    bad.append(("unchunked", f"Unchunked Extended Messages Supported {first['unchunked']}"))
                if first["reserved"]:
                    bad.append(("reserved", "bit 22 set"))
            elif first["unchunked"] or first["epr"] or first["reserved"]:
                bad.append(("reserved", "bits 24..22 set at revision 2.0"))
            if vif.src_pdos and first["peak"] != (vif.src_pdos[0] >> 20) & 3:
                bad.append(("peak", f"Peak Current {first['peak']}"))
            if first["mv"] != 5000:
                bad.append(("voltage", f"{first['mv']} mV"))
            if full and vif.src_pdos and first["ma"] != min(3000, (vif.src_pdos[0] & 0x3FF) * 10):
                bad.append(("current", f"{first['ma']} mA, the VIF has {(vif.src_pdos[0] & 0x3FF) * 10}"))
        if bad:
            self.fail_each("COMMON.CHECK.PD.7#4", t, "first PDO: ", bad)
        for i, (w, d) in enumerate(zip(words, p)):
            if i and d["kind"] == "fixed" and (w >> 22) & 0xFF:
                self.fail("COMMON.CHECK.PD.7#5", t, f"PDO {i + 1}: bits 29..22 set")
            if d["kind"] == "pps" and d["reserved"]:
                self.fail("COMMON.CHECK.PD.7#6", t, f"PDO {i + 1}: reserved PPS bits set")
        self._power_rules(p, t, full)
        if full:
            for i, (w, v) in enumerate(zip(words, vif.src_pdos)):
                mask = 0xC03FFFFF if w >> 30 == 0 else 0xFFFFFFFF
                if i == 0:
                    mask &= 0xC03FFFFF  # the flag bits are checked above
                if w & mask != v & mask:
                    self.fail("COMMON.CHECK.PD.7#8", t, f"PDO {i + 1} {pdo(w)} is not the VIF's {pdo(v)}")
        kinds = [d["kind"] for d in p]
        order = {"fixed": 0, "battery": 1, "variable": 2, "spr_avs": 3, "pps": 4}
        if kinds != sorted(kinds, key=lambda k: order.get(k, 5)):
            self.fail("COMMON.CHECK.PD.7#9", t, f"PDO order {kinds}")
        fixed = [d["mv"] for d in p if d["kind"] == "fixed"]
        if fixed[1:] != sorted(fixed[1:]):
            self.fail("COMMON.CHECK.PD.7#9", t, f"fixed voltages out of order: {fixed}")
        pps = [d["max_mv"] for d in p if d["kind"] == "pps"]
        if pps != sorted(pps):
            self.fail("COMMON.CHECK.PD.7#9", t, f"PPS out of order: {pps}")
        if len(set(fixed)) != len(fixed):
            self.fail("COMMON.CHECK.PD.7#10", t, f"two fixed PDOs at one voltage: {fixed}")

    def _power_rules(self, p, t, full):
        """COMMON.CHECK.PD.7#7: the PDOs against the Power Rules for the PDP."""
        fixed = [d for d in p if d["kind"] == "fixed"]
        calc = max((d["mv"] * d["ma"] // 1000 for d in fixed), default=0)
        pdp = self.vif.get("PD_Power_As_Source", calc) if (full and self.vif.get("Has_Invariant_PDOs")) else calc
        normative = next((v for limit, v in _NORMATIVE if pdp <= limit), ())
        for d in fixed:
            if d["mv"] > 20000:
                self.fail("COMMON.CHECK.PD.7#7", t, f"fixed {d['mv']} mV above 20 V")
            want = min(3000, pdp * 1000 // d["mv"])
            if abs(d["ma"] - want) >= 10 and d["ma"] != min(3000, -(-pdp * 1000 // d["mv"])):
                self.fail("COMMON.CHECK.PD.7#7", t, f"fixed {d['mv']} mV at {d['ma']} mA, PDP {pdp} mW "
                          f"gives {want} mA")
        for mv in normative:
            if mv not in [d["mv"] for d in fixed]:
                self.fail("COMMON.CHECK.PD.7#7", t, f"no {mv} mV PDO, which PDP {pdp} mW requires")
        for d in p:
            if d["kind"] != "pps":
                continue
            prog = next((v for v, top in _PPS_CLASS.items() if top == d["max_mv"]), None)
            if d["max_mv"] > 21000:
                self.fail("COMMON.CHECK.PD.7#7", t, f"PPS up to {d['max_mv']} mV")
            if prog is None or d["min_mv"] not in (5000, 3300):
                self.fail("COMMON.CHECK.PD.7#7", t, f"PPS {d['min_mv']}-{d['max_mv']} mV is no Prog class")
                continue
            want = min(3000, (pdp * 1000 // prog) // 50 * 50)
            if d["ma"] != want:
                self.fail("COMMON.CHECK.PD.7#7", t, f"PPS {prog} mV Prog at {d['ma']} mA, PDP {pdp} mW gives {want}")

    def _check_request(self, f):
        """COMMON.CHECK.PD.8."""
        vif = self.vif
        if f.ndo != 1:
            return
        w = f.objects[0]
        caps = self.last_caps or []
        pos = (w >> 28) & 0xF
        ref = caps[pos - 1] if 0 < pos <= len(caps) else None
        d = rdo(w, ref)
        bad = []
        if ref is None:
            bad.append(("position", f"Object Position {pos} of {len(caps)} PDOs"))
        if d["usb_comms"] != bool(vif.get("USB_Comms_Capable")):
            bad.append(("usb_comms", f"USB Communications Capable {d['usb_comms']}"))
        if d["no_suspend"] != bool(vif.get("No_USB_Suspend_May_Be_Set")):
            bad.append(("no_suspend", f"No USB Suspend {d['no_suspend']}"))
        if self.rev == REV3:
            if d["unchunked"] != bool(vif.get("Unchunked_Extended_Messages_Supported")):
                bad.append(("unchunked", f"Unchunked Extended Messages Supported {d['unchunked']}"))
            if d["epr"] and not vif.get("EPR_Supported_As_Snk"):
                bad.append(("epr", "EPR Mode Capable set"))
            if d["reserved21"]:
                bad.append(("reserved", "bit 21 set"))
        elif (w >> 20) & 0xF:
            bad.append(("reserved", "bits 23..20 set at revision 2.0"))
        if ref is not None:
            r = pdo(ref)
            if d["giveback"]:
                bad.append(("reserved", "bit 27 set"))
            if d["kind"] == "pps":
                if d["ma"] > r["ma"]:
                    bad.append(("current", f"PPS {d['ma']} mA above the APDO's {r['ma']}"))
                if not r["min_mv"] <= d["mv"] <= r["max_mv"]:
                    bad.append(("voltage", f"PPS {d['mv']} mV outside {r['min_mv']}-{r['max_mv']}"))
                if d["reserved"]:
                    bad.append(("reserved", "bits 8..7 set"))
            elif d["kind"] in ("fixed", "variable"):
                if d["op_ma"] > r["ma"]:
                    bad.append(("current", f"Operating Current {d['op_ma']} mA above the PDO's {r['ma']}"))
                if self.rev == REV3 and d["max_ma"] != d["op_ma"]:
                    bad.append(("max_current", f"Maximum Operating Current {d['max_ma']} mA, not the Operating Current"))
                if self.rev == REV2 and d["max_ma"] > r["ma"] and not d["mismatch"]:
                    bad.append(("mismatch", "Maximum Operating Current above the PDO without Capability Mismatch"))
                if d["reserved20"]:
                    bad.append(("reserved", "bit 20 set"))
        if bad:
            self.fail_each("COMMON.CHECK.PD.8#1", f.t, "Request: ", bad)

    def _check_snk_caps(self, f):
        """COMMON.CHECK.PD.12."""
        vif = self.vif
        words = f.objects
        t = f.t
        bad = []
        want = len(vif.snk_pdos) - (sum(1 for w in vif.snk_pdos if w >> 30 == 3) if self.rev == REV2 else 0)
        if not words:
            bad.append(("count", "no PDOs"))
        elif len(words) != want:
            bad.append(("count", f"{len(words)} PDOs, the VIF has {want}"))
        max_mw = (vif.get("Snk_SPR_Maximum_PDP") or 0) * 1000
        p = [pdo(w, source=False) for w in words]
        if p:
            first = p[0]
            if first["kind"] != "fixed":
                bad.append(("kind", "first PDO not fixed"))
            else:
                if first["drp"] != vif.drp:
                    bad.append(("drp", f"first PDO Dual-Role Power {first['drp']}"))
                if first["higher_cap"] != bool(vif.get("Higher_Capability_Set")):
                    bad.append(("higher_cap", f"Higher Capability {first['higher_cap']}"))
                if first["unconstrained"] != bool(vif.get("Unconstrained_Power")):
                    bad.append(("unconstrained", f"Unconstrained Power {first['unconstrained']}"))
                if first["usb_comms"] != bool(vif.get("USB_Comms_Capable")):
                    bad.append(("usb_comms", f"USB Communications Capable {first['usb_comms']}"))
                drd = bool(vif.get("DR_Swap_To_UFP_Supported") or vif.get("DR_Swap_To_DFP_Supported"))
                if first["drd"] != drd:
                    bad.append(("drd", f"Dual-Role Data {first['drd']}"))
                frs = vif.get("FR_Swap_Reqd_Type_C_Current_As_Initial_Source", 0) if self.rev == REV3 else 0
                if first["frs"] != frs:
                    bad.append(("frs", f"Fast Role Swap current {first['frs']}"))
                if first["reserved"]:
                    bad.append(("reserved", "first PDO bits 22..20 set"))
                if first["mv"] != 5000:
                    bad.append(("voltage", f"first PDO {first['mv']} mV"))
        for i, (w, d) in enumerate(zip(words, p)):
            if i < len(vif.snk_pdos) and w >> 30 != vif.snk_pdos[i] >> 30:
                bad.append(("kind", f"PDO {i + 1} is {d['kind']}, the VIF's is {pdo(vif.snk_pdos[i], False)['kind']}"))
            if d["kind"] == "fixed":
                if i and (w >> 20) & 0x3FF:
                    bad.append(("reserved", f"PDO {i + 1} bits 29..20 set"))
                if d["ma"] > 5000:
                    bad.append(("current", f"PDO {i + 1} {d['ma']} mA above 5 A"))
                if d["mv"] * d["ma"] > max_mw * 1000:
                    bad.append(("power", f"PDO {i + 1} {d['mv']} mV x {d['ma']} mA above Snk_SPR_Maximum_PDP {max_mw} mW"))
            elif d["kind"] == "pps":
                if (w >> 25) & 0xF or (w >> 16) & 1 or (w >> 7) & 1:
                    bad.append(("reserved", f"PDO {i + 1} reserved PPS bits set"))
                if d["max_mv"] * d["ma"] > max_mw * 1000:
                    bad.append(("power", f"PDO {i + 1} {d['max_mv']} mV x {d['ma']} mA above Snk_SPR_Maximum_PDP"))
            elif d["kind"] in ("spr_avs", "epr_avs"):
                bad.append(("kind", f"PDO {i + 1} is an AVS APDO"))
        fixed = [d["mv"] for d in p if d["kind"] == "fixed"]
        if fixed != sorted(fixed) or len(set(fixed)) != len(fixed):
            bad.append(("order", f"fixed voltages {fixed}"))
        if bad:
            self.fail_each("COMMON.CHECK.PD.12#1", t, "Sink_Capabilities: ", bad)

    def _check_scedb(self, f):
        """COMMON.CHECK.PD.11."""
        vif = self.vif
        s = scedb(f.data_block)
        bad = []
        if s["voltage_regulation"] & 3 > 1 or s["voltage_regulation"] >> 3:
            bad.append(("voltage_regulation", f"Voltage Regulation 0x{s['voltage_regulation']:02x}"))
        if s["compliance"] >> 3:
            bad.append(("compliance", f"Compliance 0x{s['compliance']:02x}"))
        if s["touch_current"] >> 3:
            bad.append(("touch_current", f"Touch Current 0x{s['touch_current']:02x}"))
        if s["touch_temp"] > 2:
            bad.append(("touch_temp", f"Touch Temp {s['touch_temp']}"))
        if not s["source_inputs"] & 1 and s["source_inputs"] & 2 or s["source_inputs"] >> 3:
            bad.append(("source_inputs", f"Source Inputs 0x{s['source_inputs']:02x}"))
        if s["batteries"] >> 4 != vif.get("Num_Swappable_Battery_Slots", 0) \
                or s["batteries"] & 0xF != vif.get("Num_Fixed_Batteries", 0):
            bad.append(("batteries", f"Batteries 0x{s['batteries']:02x}"))
        if not vif.get("EPR_Supported_As_Src"):
            want = vif.get("PD_Power_As_Source", 0) // 1000
            if s["spr_pdp"] & 0x7F != want or s["spr_pdp"] >> 7:
                bad.append(("spr_pdp", f"SPR Source PDP {s['spr_pdp']} W, PD_Power_As_Source is {want} W"))
            if s["epr_pdp"]:
                bad.append(("epr_pdp", f"EPR Source PDP {s['epr_pdp']}"))
        if bad:
            self.fail_each("COMMON.CHECK.PD.11#1", f.t, "SCEDB: ", bad)

    def _check_skedb(self, f):
        """COMMON.CHECK.PD.15."""
        vif = self.vif
        s = skedb(f.data_block)
        bad = []
        if s["version"] != 1:
            bad.append(("version", f"SKEDB Version {s['version']}"))
        if s["load_step"] & 3 > 1 or s["load_step"] >> 2:
            bad.append(("load_step", f"Load Step 0x{s['load_step']:02x}"))
        if s["compliance"] >> 3:
            bad.append(("compliance", f"Compliance 0x{s['compliance']:02x}"))
        if s["touch_temp"] > 3:
            bad.append(("touch_temp", f"Touch Temp {s['touch_temp']}"))
        if s["battery_info"] >> 4 != vif.get("Num_Swappable_Battery_Slots", 0) \
                or s["battery_info"] & 0xF != vif.get("Num_Fixed_Batteries", 0):
            bad.append(("battery_info", f"Battery Info 0x{s['battery_info']:02x}"))
        modes = (bool(vif.get("Snk_PPS_Charging_Supported")) | bool(vif.get("Snk_VBUS_Powered")) << 1
                 | bool(vif.get("Snk_AC_Supply_Powered")) << 2 | bool(vif.get("Snk_Battery_Powered")) << 3
                 | bool(vif.get("Snk_Battery_Essentially_Unlimited")) << 4 | bool(vif.get("Snk_AVS_Supported")) << 5)
        if s["sink_modes"] != modes:
            bad.append(("sink_modes", f"Sink Modes 0x{s['sink_modes']:02x}, the VIF gives 0x{modes:02x}"))
        for key, field in (("min_pdp", "Snk_SPR_Minimum_PDP"), ("op_pdp", "Snk_SPR_Operational_PDP"),
                           ("max_pdp", "Snk_SPR_Maximum_PDP")):
            if s[key] != vif.get(field):
                bad.append(("pdp", f"{field} {s[key]}, the VIF has {vif.get(field)}"))
        if not s["min_pdp"] <= s["op_pdp"] <= s["max_pdp"] <= 100:
            bad.append(("order", "PDPs out of order"))
        if not vif.get("EPR_Supported_As_Snk") and (s["epr_min_pdp"] or s["epr_op_pdp"] or s["epr_max_pdp"]):
            bad.append(("epr_pdp", "EPR PDPs set"))
        if bad:
            self.fail_each("COMMON.CHECK.PD.15#1", f.t, "SKEDB: ", bad)
