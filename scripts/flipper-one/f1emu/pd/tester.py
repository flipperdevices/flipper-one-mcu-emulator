"""The tester: the PD partner model driven as the CTS tester, and the
bring-up procedures (COMMON.PROC.BU.1, BU.2)."""

from .messages import REV3, fixed_src_pdo, header, rdo, rdo_fixed
from .timing import T, V_SAFE5V_MIN
from .trace import Frame, Trace
from .vif import Vif
from .checker import Failure


class Tester:
    """The partner model as a compliance tester: its settings, the wire
    trace, and the bring-up procedures of CTS 3.2. Each procedure returns
    the failures of its own checks (COMMON.PROC.BU.n#m); the common checks
    run over the whole trace afterwards (Checker)."""

    PIO_ADDR = 0x22

    def __init__(self, emu, vif=None):
        self.emu = emu
        self.vif = vif or Vif()
        self.trace = Trace(emu)
        self.contract = False  # the last bring-up's explicit contract

    def set(self, name, value):
        self.emu.dev_set("pio", self.PIO_ADDR, name, value)

    def send(self, name):
        """The partner sends `name` now (its `send` setting)."""
        self.set("send", name)

    def send_msg(self, name, objs=(), ext=False, source=False, dfp=False, rev=REV3):
        """The partner sends `name` with these data objects as a raw message
        (header with its roles as given, its own MessageID)."""
        h = header(name, ndo=len(objs), rev=rev, power_source=source, data_dfp=dfp, ext=ext)
        self.send(",".join(hex(w) for w in [h, *objs]))

    def fault(self, rule):
        """A fault rule of the partner (`clear` drops them all)."""
        self.set("fault", rule)

    def reset(self, rev=3):
        """Nothing plugged, the partner's defaults, revision `rev`."""
        self.set("partner", "none")
        for name, value in (("flip", 0), ("emarker", 0), ("rp", "default"), ("pd", 1), ("rev", rev),
                            ("pdos", "5000:3000,9000:3000"), ("snk_pdos", "default"), ("req", 1), ("rdo", 0),
                            ("fault", "clear"), ("t_first_caps_us", 150000), ("t_caps_retry_us", 150000),
                            ("t_src_transition_us", 30000), ("t_ps_rdy_us", 0), ("t_prs_vbus_off_us", 30000),
                            ("t_prs_ps_rdy_us", 0), ("cable_ma", 3000)):
            self.set(name, value)
        self.emu.run(0.5)

    def wait(self, mark, done, timeout):
        """Runs until done(events since mark) is true or timeout (s) passes."""
        step, spent = 0.02, 0.0
        while spent < timeout:
            self.emu.run(step)
            spent += step
            if done(self.trace.events(mark)):
                return True
        return False

    @staticmethod
    def _contract(events):
        """An explicit contract in events: a Request, the other side's Accept
        to it and then its PS_RDY, each taken (the receiver's GoodCRC right
        after it). A Reject or Wait to the Request, a Soft_Reset or a Hard
        Reset in between, starts over."""
        fr = [e for e in events if isinstance(e, Frame) and e.crc_ok and (e.sop in ("SOP", "HARD_RESET"))]
        step, sink = 0, None
        for i, f in enumerate(fr):
            if f.sop == "HARD_RESET" or f.name == "Soft_Reset":
                step = 0
                continue
            if f.name == "GoodCRC":
                continue
            nxt = fr[i + 1] if i + 1 < len(fr) else None
            if nxt is None or nxt.name != "GoodCRC" or nxt.sender == f.sender:
                continue  # not taken: as if never sent
            if f.name == "Request":
                step, sink = 1, f.sender
            elif f.sender == sink and step:
                continue
            elif f.name == "Accept" and step == 1:
                step = 2
            elif f.name == "PS_RDY" and step == 2:
                return True
            elif f.name in ("Reject", "Wait") and step == 1:
                step = 0
        return False

    def bring_up_source_uut(self, rev=3, rdo=None, proc="BU.1"):
        """COMMON.PROC.BU.1: the tester a sink (Rd and Ra), Request for 5 V
        at 100 mA; with `rdo` and proc "BU.4" that Request instead (BU.4
        asks for the PPS APDO; its checks are BU.1's). Returns (failures,
        mark)."""
        self.set("emarker", 1)
        self.set("rdo", hex(rdo if rdo is not None else rdo_fixed(1, 100, no_suspend=True)))
        mark = self.trace.mark()
        self.set("partner", "snk")
        self.contract = self.wait(mark, self._contract, 2.0)
        ev = self.trace.events(mark)
        out = []
        vbus_t = next((e["t"] for e in ev if isinstance(e, dict) and e["ev"] == "vbus" and e["mv"] >= V_SAFE5V_MIN),
                      None)
        fr = [e for e in ev if isinstance(e, Frame) and e.sop == "SOP"]
        caps = [f for f in fr if f.sender == "uut" and f.name == "Source_Capabilities"]
        if vbus_t is None or not caps or caps[0].t - vbus_t > T["tFirstSourceCap"]:
            out.append(Failure(f"COMMON.PROC.{proc}#1", caps[0].t if caps else 0,
                               "no Source_Capabilities within tFirstSourceCap of vSafe5V"
                               + (f" (VBUS at {vbus_t}, caps at {caps[0].t})" if caps and vbus_t else "")))
        req = next((f for f in fr if f.sender == "partner" and f.name == "Request"), None)
        if req is None:
            out.append(Failure(f"COMMON.PROC.{proc}#2", 0, "the tester sent no Request"))
            return out, mark
        after = [f for f in fr if f.t > req.end and f.name != "GoodCRC"]
        ans = next((f for f in after if f.sender == "uut"), None)
        if ans is not None and ans.name == "Source_Capabilities":
            out.append(Failure(f"COMMON.PROC.{proc}#2", ans.t, "the UUT sent Source_Capabilities again"))
        if ans is None or ans.name not in ("Accept", "Wait"):
            out.append(Failure(f"COMMON.PROC.{proc}#2", ans.t if ans else req.end,
                               f"answer to the Request: {ans.name if ans else 'none'}"))
            return out, mark
        if ans.name == "Wait":
            out.append(Failure(f"COMMON.PROC.{proc}#4", ans.t, "Wait to the Request (the tester does not repeat it)"))
            return out, mark
        gcrc = next((f for f in fr if f.sender == "partner" and f.name == "GoodCRC" and f.t >= ans.end), None)
        ps = next((f for f in fr if f.sender == "uut" and f.name == "PS_RDY" and f.t > ans.end), None)
        if gcrc is None or ps is None or ps.t - gcrc.end > T["tSrcTransReq"]:
            out.append(Failure(f"COMMON.PROC.{proc}#3", ps.t if ps else ans.end,
                               "no PS_RDY within tSrcTransReq of the Accept"
                               + (f" ({(ps.t - gcrc.end) // 1000} ms)" if ps and gcrc else "")))
        elif not self.contract:
            out.append(Failure(f"COMMON.PROC.{proc}#3", ps.t, "no explicit contract (Request, Accept, PS_RDY, "
                               "each taken)"))
        self.emu.run(T["tCtsAfterLastPoint"] / 1e6)
        return out, mark

    def bring_up_sink_uut(self, rev=3):
        """COMMON.PROC.BU.2: the tester a source at Rp default, one PDO of
        5 V 500 mA (Dual-Role Power, Unconstrained Power); SinkTxOk (Rp
        3.0 A) once the contract is there. Returns (failures, mark);
        `contract` says whether it is there. With no contract a failure of
        step 10 (#10: the CTS numbers no check there, it is where the
        procedure has the contract) and no SinkTxOk."""
        self.set("pdos", hex(fixed_src_pdo(5000, 500, drp=True, unconstrained=True)))
        mark = self.trace.mark()
        self.set("partner", "src")
        self.contract = self.wait(mark, self._contract, 2.0)
        fr = [e for e in self.trace.events(mark) if isinstance(e, Frame) and e.sop == "SOP"]
        out = []
        if not any(f.sender == "uut" and f.name == "Request" for f in fr):
            out.append(Failure("COMMON.PROC.BU.2#1", 0, "the UUT sent no Request"))
        elif not self.contract:
            out.append(Failure("COMMON.PROC.BU.2#10", 0, "no explicit contract (Request, Accept, PS_RDY, each taken)"))
        elif rev == 3:
            self.set("rp", "3.0")  # SinkTxOk
        self.emu.run(T["tCtsAfterLastPoint"] / 1e6)
        return out, mark
