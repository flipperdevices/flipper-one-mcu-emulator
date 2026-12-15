"""USB PD on the emulated cable, as a compliance tester sees it.

    trace = Trace(emu)           # needs M33MU_PD_TRACE=pd.trace
    mark = trace.mark()
    ...
    frames = trace.frames(mark)
    vif = Vif()                  # tests/flipper-one.vif.xml
    failures = Checker(vif, uut_role="source").run(trace.events(mark))

The trace (rp2350_typec.c) holds every frame on the CC wire with its bytes
and times, both ends' terminations and VBUS. Frame decodes the PD header and
payload; the functions below decode data objects and build the ones a test
sends; Vif reads the port's Vendor Info File; Checker runs the CTS common
checks (USB PD CTS Q4 2026, section 3.1) over a stretch of the trace. Times
are microseconds of emulated time, as in the trace.
"""

import json
import os
import xml.etree.ElementTree as ET

# --- messages (PD R3.2 tables 6.5, 6.6, 6.53) -------------------------------

CONTROL = {
    0x01: "GoodCRC", 0x02: "GotoMin", 0x03: "Accept", 0x04: "Reject", 0x05: "Ping", 0x06: "PS_RDY",
    0x07: "Get_Source_Cap", 0x08: "Get_Sink_Cap", 0x09: "DR_Swap", 0x0A: "PR_Swap", 0x0B: "VCONN_Swap",
    0x0C: "Wait", 0x0D: "Soft_Reset", 0x0E: "Data_Reset", 0x0F: "Data_Reset_Complete", 0x10: "Not_Supported",
    0x11: "Get_Source_Cap_Extended", 0x12: "Get_Status", 0x13: "FR_Swap", 0x14: "Get_PPS_Status",
    0x15: "Get_Country_Codes", 0x16: "Get_Sink_Cap_Extended", 0x17: "Get_Source_Info", 0x18: "Get_Revision",
}
DATA = {
    0x01: "Source_Capabilities", 0x02: "Request", 0x03: "BIST", 0x04: "Sink_Capabilities", 0x05: "Battery_Status",
    0x06: "Alert", 0x07: "Get_Country_Info", 0x08: "Enter_USB", 0x09: "EPR_Request", 0x0A: "EPR_Mode",
    0x0B: "Source_Info", 0x0C: "Revision", 0x0F: "Vendor_Defined",
}
EXTENDED = {
    0x01: "Source_Capabilities_Extended", 0x02: "Status", 0x03: "Get_Battery_Cap", 0x04: "Get_Battery_Status",
    0x05: "Battery_Capabilities", 0x06: "Get_Manufacturer_Info", 0x07: "Manufacturer_Info",
    0x08: "Security_Request", 0x09: "Security_Response", 0x0A: "Firmware_Update_Request",
    0x0B: "Firmware_Update_Response", 0x0C: "PPS_Status", 0x0D: "Country_Info", 0x0E: "Country_Codes",
    0x0F: "Sink_Capabilities_Extended", 0x10: "Extended_Control", 0x11: "EPR_Source_Capabilities",
    0x12: "EPR_Sink_Capabilities", 0x1E: "Vendor_Defined_Extended",
}
# data messages whose object count is fixed (COMMON.CHECK.PD.2 item 2.d)
DATA_NDO = {"Request": 1, "Battery_Status": 1, "Alert": 1, "Get_Country_Info": 1, "Enter_USB": 1, "EPR_Request": 2}

REV2, REV3 = 1, 2  # Specification Revision field values


def _code(table, name):
    for code, n in table.items():
        if n == name:
            return code
    raise KeyError(name)


def header(name, msg_id=0, ndo=0, rev=REV3, power_source=False, data_dfp=False, ext=False):
    """A message header for `name` (a control, data or extended message)."""
    if ext:
        code = _code(EXTENDED, name)
    elif name in DATA.values():
        code = _code(DATA, name)
    else:
        code = _code(CONTROL, name)
    return (code | (data_dfp << 5) | (rev << 6) | (power_source << 8) | ((msg_id & 7) << 9) | ((ndo & 7) << 12)
            | (ext << 15))


# --- the trace -------------------------------------------------------------

class Frame:
    """A frame or reset signal on the wire: t and end (us), sender ("uut" or
    "partner"), sop ("SOP", "SOP1", "SOP2", "HARD_RESET", ...), raw bytes
    (header first, little-endian), crc_ok, overlap (the other side was on the
    wire at the same time)."""

    def __init__(self, ev):
        self.t = ev["t"]
        self.end = ev["end"]
        self.sender = ev["from"]
        self.sop = ev["sop"]
        self.raw = bytes.fromhex(ev["hex"])
        self.crc_ok = ev["crc_ok"]
        self.overlap = ev["overlap"]

    @property
    def signal(self):
        return self.sop in ("HARD_RESET", "CABLE_RESET")

    @property
    def header(self):
        return self.raw[0] | (self.raw[1] << 8) if len(self.raw) >= 2 else 0

    type = property(lambda s: s.header & 0x1F)
    data_role = property(lambda s: (s.header >> 5) & 1)   # SOP: 1 DFP
    rev = property(lambda s: (s.header >> 6) & 3)
    power_role = property(lambda s: (s.header >> 8) & 1)  # SOP: 1 source; SOP'/'': cable plug
    msg_id = property(lambda s: (s.header >> 9) & 7)
    ndo = property(lambda s: (s.header >> 12) & 7)
    ext = property(lambda s: (s.header >> 15) & 1)

    @property
    def name(self):
        if self.signal:
            return "Hard_Reset" if self.sop == "HARD_RESET" else "Cable_Reset"
        if self.ext:
            return EXTENDED.get(self.type, f"Extended_0x{self.type:02X}")
        if self.ndo:
            return DATA.get(self.type, f"Data_0x{self.type:02X}")
        return CONTROL.get(self.type, f"Control_0x{self.type:02X}")

    @property
    def payload(self):
        return self.raw[2:]

    @property
    def objects(self):
        """32-bit data objects (non-extended messages)."""
        p = self.payload
        return [int.from_bytes(p[i:i + 4], "little") for i in range(0, len(p) - len(p) % 4, 4)]

    @property
    def ext_header(self):
        p = self.payload
        return p[0] | (p[1] << 8) if self.ext and len(p) >= 2 else None

    @property
    def data_block(self):
        """An extended message's data (this chunk's part), Data Size long at most."""
        eh = self.ext_header
        if eh is None:
            return b""
        return self.payload[2:2 + (eh & 0x1FF)]

    def __repr__(self):
        if self.signal:
            return f"<{self.t} {self.sender} {self.name}>"
        return (f"<{self.t} {self.sender} {self.sop} {self.name} id={self.msg_id}"
                f"{'' if self.crc_ok else ' bad-CRC'}{' overlap' if self.overlap else ''}>")


class Trace:
    """The wire trace the emulator writes (M33MU_PD_TRACE, default name pd.trace)."""

    def __init__(self, emu, name="pd.trace"):
        self.emu = emu
        self.name = name

    def _lines(self):
        text = self.emu.log(self.name)
        return [ln for ln in text.split("\n") if ln.endswith("}")]

    def mark(self):
        return len(self._lines())

    def events(self, mark=0):
        """Every event since mark: Frame for frames, a dict for "cc" and "vbus"."""
        out = []
        for ln in self._lines()[mark:]:
            ev = json.loads(ln)
            out.append(Frame(ev) if ev["ev"] == "frame" else ev)
        return out

    def frames(self, mark=0, sender=None, name=None, sop="SOP"):
        return [e for e in self.events(mark) if isinstance(e, Frame) and (sender is None or e.sender == sender)
                and (name is None or e.name == name) and (sop is None or e.sop == sop or e.signal)]


# --- data objects (PD R3.2 6.4) --------------------------------------------

def pdo(word, source=True):
    """A PDO or APDO as a dict: kind ("fixed", "battery", "variable", "pps",
    "spr_avs", "epr_avs") and its fields in mV, mA, mW."""
    kind = word >> 30
    if kind == 0:
        d = {"kind": "fixed", "mv": ((word >> 10) & 0x3FF) * 50, "ma": (word & 0x3FF) * 10,
             "drp": bool(word >> 29 & 1), "unconstrained": bool(word >> 27 & 1),
             "usb_comms": bool(word >> 26 & 1), "drd": bool(word >> 25 & 1)}
        if source:
            d.update(usb_suspend=bool(word >> 28 & 1), unchunked=bool(word >> 24 & 1), epr=bool(word >> 23 & 1),
                     peak=(word >> 20) & 3, reserved=(word >> 22) & 1)
        else:
            d.update(higher_cap=bool(word >> 28 & 1), frs=(word >> 23) & 3, reserved=(word >> 20) & 7)
        return d
    if kind == 1:
        return {"kind": "battery", "max_mv": ((word >> 20) & 0x3FF) * 50, "min_mv": ((word >> 10) & 0x3FF) * 50,
                "mw": (word & 0x3FF) * 250}
    if kind == 2:
        return {"kind": "variable", "max_mv": ((word >> 20) & 0x3FF) * 50, "min_mv": ((word >> 10) & 0x3FF) * 50,
                "ma": (word & 0x3FF) * 10}
    sub = (word >> 28) & 3
    if sub == 0:
        return {"kind": "pps", "max_mv": ((word >> 17) & 0xFF) * 100, "min_mv": ((word >> 8) & 0xFF) * 100,
                "ma": (word & 0x7F) * 50, "power_limited": bool(word >> 27 & 1),
                "reserved": (word >> 25) & 3 | ((word >> 16) & 1) << 2 | ((word >> 7) & 1) << 3}
    return {"kind": "epr_avs" if sub == 1 else "spr_avs", "word": word}


def fixed_snk_pdo(mv, ma, drp=False, higher_cap=False, unconstrained=False, usb_comms=False, drd=False):
    return ((drp << 29) | (higher_cap << 28) | (unconstrained << 27) | (usb_comms << 26) | (drd << 25)
            | ((mv // 50) << 10) | (ma // 10))


def fixed_src_pdo(mv, ma, drp=False, usb_suspend=False, unconstrained=False, usb_comms=False, drd=False,
                  unchunked=False, epr=False, peak=0):
    return ((drp << 29) | (usb_suspend << 28) | (unconstrained << 27) | (usb_comms << 26) | (drd << 25)
            | (unchunked << 24) | (epr << 23) | (peak << 20) | ((mv // 50) << 10) | (ma // 10))


def pps_apdo(min_mv, max_mv, ma, power_limited=False):
    return (3 << 30) | (power_limited << 27) | ((max_mv // 100) << 17) | ((min_mv // 100) << 8) | (ma // 50)


def rdo(word, pdo_word):
    """A Request Data Object, read against the PDO it names."""
    d = {"pos": (word >> 28) & 0xF, "giveback": bool(word >> 27 & 1), "mismatch": bool(word >> 26 & 1),
         "usb_comms": bool(word >> 25 & 1), "no_suspend": bool(word >> 24 & 1), "unchunked": bool(word >> 23 & 1),
         "epr": bool(word >> 22 & 1), "reserved21": (word >> 21) & 1}
    kind = pdo(pdo_word)["kind"] if pdo_word is not None else "fixed"
    if kind == "pps":
        d.update(kind="pps", mv=((word >> 9) & 0xFFF) * 20, ma=(word & 0x7F) * 50, reserved=(word >> 7) & 3)
    elif kind == "battery":
        d.update(kind="battery", op_mw=((word >> 10) & 0x3FF) * 250, max_mw=(word & 0x3FF) * 250,
                 reserved20=(word >> 20) & 1)
    else:
        d.update(kind=kind, op_ma=((word >> 10) & 0x3FF) * 10, max_ma=(word & 0x3FF) * 10,
                 reserved20=(word >> 20) & 1)
    return d


def rdo_fixed(pos, op_ma, max_ma=None, mismatch=False, usb_comms=False, no_suspend=False, unchunked=False, epr=False):
    max_ma = op_ma if max_ma is None else max_ma
    return ((pos << 28) | (mismatch << 26) | (usb_comms << 25) | (no_suspend << 24) | (unchunked << 23)
            | (epr << 22) | ((op_ma // 10) << 10) | (max_ma // 10))


def rdo_pps(pos, mv, ma, mismatch=False, usb_comms=False, no_suspend=False, unchunked=False, epr=False):
    return ((pos << 28) | (mismatch << 26) | (usb_comms << 25) | (no_suspend << 24) | (unchunked << 23)
            | (epr << 22) | ((mv // 20) << 9) | (ma // 50))


def ext_objects(data, chunked=True, chunk=0, request=False, size=None):
    """The data objects of an extended message: its extended header, then
    the data, packed little-endian into words."""
    size = len(data) if size is None else size
    eh = (chunked << 15) | (chunk << 11) | (request << 10) | (size & 0x1FF)
    b = bytes((eh & 0xFF, eh >> 8)) + bytes(data)
    b += bytes(-len(b) % 4)
    return [int.from_bytes(b[i:i + 4], "little") for i in range(0, len(b), 4)]


def bcdb(block):
    """Battery_Capabilities data block (PD R3.2 table 6.63)."""
    b = bytes(block) + bytes(max(0, 9 - len(block)))
    return {"vid": b[0] | b[1] << 8, "pid": b[2] | b[3] << 8, "design": b[4] | b[5] << 8,
            "last_full": b[6] | b[7] << 8, "type": b[8]}


def mfr_info(block):
    """Manufacturer_Info data block: VID, PID, the string (up to a NUL)."""
    b = bytes(block)
    return {"vid": b[0] | b[1] << 8 if len(b) > 1 else None, "pid": b[2] | b[3] << 8 if len(b) > 3 else None,
            "string": b[4:].split(b"\0")[0].decode("ascii", "replace"), "nul": b"\0" in b[4:]}


def sdb(block):
    """Status data block, SOP (PD R3.2 table 6.60)."""
    b = bytes(block) + bytes(max(0, 7 - len(block)))
    return {"temp": b[0], "input": b[1], "battery_input": b[2], "events": b[3], "temp_status": b[4],
            "power_status": b[5], "power_state_change": b[6]}


def sdb_problems(block, source, src_pdos, cable_5a):
    """TEST.PD.PROT.ALL3.1#4 a: what is wrong in a SOP Status data block."""
    d = sdb(block)
    bad = []
    if d["input"] & 0xE1:
        bad.append(f"Present Input 0x{d['input']:02x}: reserved bits")
    if not d["input"] & 0x08 and d["battery_input"]:
        bad.append("Present Battery Input without Internal Power from Battery")
    if d["events"] & 0xE1:
        bad.append(f"Event Flags 0x{d['events']:02x}: reserved bits")
    if d["temp_status"] & 0xF9:
        bad.append(f"Temperature Status 0x{d['temp_status']:02x}: reserved bits")
    if d["events"] & 0x04 and (d["temp_status"] >> 1) & 3 != 3:
        bad.append("OTP event without Over Temperature")
    ps = d["power_status"]
    if source:
        if ps & 0xC1:
            bad.append(f"Power Status 0x{ps:02x}: reserved bits")
        over_3a = any(pdo(w)["kind"] == "fixed" and pdo(w)["ma"] > 3000 for w in src_pdos)
        if bool(ps & 2) != (over_3a and not cable_5a):
            bad.append(f"Power Status bit 1 (limited by the cable) {ps >> 1 & 1}")
    elif ps:
        bad.append(f"Power Status 0x{ps:02x} as a sink")
    psc = d["power_state_change"]
    if psc & 0xC0 or (psc & 7) >= 7 or (psc >> 3 & 7) >= 4:
        bad.append(f"Power State Change 0x{psc:02x}")
    return bad


def scedb(block):
    """Source_Capabilities_Extended data block (PD R3.2 table 6.58)."""
    b = bytes(block) + bytes(max(0, 25 - len(block)))
    return {"vid": b[0] | b[1] << 8, "pid": b[2] | b[3] << 8, "xid": int.from_bytes(b[4:8], "little"),
            "fw": b[8], "hw": b[9], "voltage_regulation": b[10], "holdup": b[11], "compliance": b[12],
            "touch_current": b[13], "peak1": b[14] | b[15] << 8, "peak2": b[16] | b[17] << 8,
            "peak3": b[18] | b[19] << 8, "touch_temp": b[20], "source_inputs": b[21], "batteries": b[22],
            "spr_pdp": b[23], "epr_pdp": b[24]}


def skedb(block):
    """Sink_Capabilities_Extended data block (PD R3.2 table 6.61)."""
    b = bytes(block) + bytes(max(0, 24 - len(block)))
    return {"vid": b[0] | b[1] << 8, "pid": b[2] | b[3] << 8, "xid": int.from_bytes(b[4:8], "little"),
            "fw": b[8], "hw": b[9], "version": b[10], "load_step": b[11], "load_char": b[12] | b[13] << 8,
            "compliance": b[14], "touch_temp": b[15], "battery_info": b[16], "sink_modes": b[17],
            "min_pdp": b[18], "op_pdp": b[19], "max_pdp": b[20], "epr_min_pdp": b[21], "epr_op_pdp": b[22],
            "epr_max_pdp": b[23]}


# --- timing (PD R3.2 table 7.9, CTS appendix E), us -------------------------

MS = 1000
T = {
    "tTransmit": 195, "tReceive": (900, 1100), "tRetry": 195, "tInterFrameGap": 25,
    "tFirstSourceCap": 250 * MS, "tTypeCSendSourceCap": (100 * MS, 200 * MS),
    "tTypeCSinkWaitCap": (310 * MS, 620 * MS), "tSenderResponse": (27 * MS, 50 * MS),
    "tReceiverResponse": 15 * MS, "tSrcTransReq": 325 * MS, "tSrcTransition": (25 * MS, 35 * MS),
    "tPSTransition": (450 * MS, 550 * MS), "tPSSourceOff": (750 * MS, 920 * MS),
    "tPSSourceOn": (390 * MS, 480 * MS), "tPSHardReset": (25 * MS, 35 * MS), "tSafe0V": 650 * MS,
    "tSrcRecover": (660 * MS, 1000 * MS), "tSrcTurnOn": 275 * MS, "tSinkTx": (16 * MS, 20 * MS),
    "tSinkRequest": 100 * MS, "tSrcHoldsBus": 50 * MS, "tSinkDelay": 5 * MS,
    "tChunkingNotSupported": (40 * MS, 50 * MS), "tHardResetComplete": (4 * MS, 5 * MS),
    "tHardReset": 5 * MS, "tSoftReset": 15 * MS, "tSendHardReset": 15 * MS, "tProtErrSoftReset": 15 * MS,
    "tSrcSwapStdby": 650 * MS, "tNewSrc": 275 * MS, "tSwapSourceStart": 20 * MS,
    "tCtsErrorRecovery": 15 * MS, "tCtsSenderResponse": 50 * MS, "tCtsSnkRequest": 25260, "tCtsSrcAccept": 25760,
    "tCtsAfterLastPoint": 500 * MS, "tCtsGoodCRC": 10 * MS, "tCtsHardReset": 15 * MS,
    "tVCONNSourceOff": 25 * MS, "tVCONNSourceOn": 50 * MS, "tVCONNSourceTimeout": (100 * MS, 200 * MS),
    "tVCONNSwapWait": 100 * MS, "tDRSwapWait": 100 * MS, "tCtsWait": 1000 * MS,
    "tChunkReceiverRequest": 15 * MS, "tPPSRequest": 10000 * MS, "tPPSTimeout": (12000 * MS, 15000 * MS),
    "tBISTCarrierMode": 300 * MS, "tBISTContMode": (30 * MS, 60 * MS), "tCtsBIST": 15 * MS,
    "tSafe5V": 275 * MS, "tSrcReady": 285 * MS, "tCapabilitiesMismatchResponse": 2000 * MS,
    "tPRSwapWait": 100 * MS,
}
N = {"nRetryCount": 2, "nRetryCountRev2": 3, "nHardResetCount": 2, "nCapsCount": 50, "nBusyCount": 5,
     "nCtsWaitCount": 20}
V_SAFE5V_MIN = 4750
V_SAFE0V_MAX = 800
V_SAFE5V_MAX = 5500


# --- the VIF ----------------------------------------------------------------

VIF_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tests",
                        "flipper-one.vif.xml")


def _local(tag):
    return tag.split("}", 1)[-1]


def _value(el):
    v = el.get("value")
    if v is None:
        return (el.text or "").strip()
    if v in ("true", "false"):
        return v == "true"
    try:
        return int(v, 0)
    except ValueError:
        return v


class Vif:
    """The port's Vendor Info File: vif["PD_Port_Type"] is the field's value
    (bool, int or text); src_pdos and snk_pdos are the PDO lists as words."""

    def __init__(self, path=VIF_PATH):
        root = ET.parse(path).getroot()
        comp = next(el for el in root if _local(el.tag) == "Component")
        self.fields = {}
        self.src_pdos = []
        self.snk_pdos = []
        for el in root:
            if _local(el.tag) != "Component" and len(el) == 0:
                self.fields[_local(el.tag)] = _value(el)
        for el in comp.iter():
            tag = _local(el.tag)
            if tag == "SrcPDO":
                self.src_pdos.append(self._pdo({_local(c.tag): _value(c) for c in el}, True))
            elif tag == "SnkPDO":
                self.snk_pdos.append(self._pdo({_local(c.tag): _value(c) for c in el}, False))
            elif len(el) == 0 and tag not in self.fields:
                self.fields[tag] = _value(el)

    @staticmethod
    def _pdo(f, source):
        p = "Src_PDO_" if source else "Snk_PDO_"
        kind = f[p + "Supply_Type"]
        cur = f.get(p + ("Max_Current" if source else "Op_Current"), 0)
        if kind == 0:
            return (((f.get(p + "Peak_Current", 0) & 3) << 20) if source else 0) | (f[p + "Voltage"] << 10) | cur
        if kind == 3:
            return (3 << 30) | (f[p + "Max_Voltage"] << 17) | (f[p + "Min_Voltage"] << 8) | cur
        if kind == 2:
            return (2 << 30) | (f[p + "Max_Voltage"] << 20) | (f[p + "Min_Voltage"] << 10) | cur
        return (1 << 30) | (f[p + "Max_Voltage"] << 20) | (f[p + "Min_Voltage"] << 10) | f.get(p + "Op_Power", 0)

    def __getitem__(self, name):
        return self.fields[name]

    def get(self, name, default=None):
        return self.fields.get(name, default)

    @property
    def drp(self):
        return self.fields.get("PD_Port_Type") in (2, 3, 4)  # C/P, P/C, DRP

    @property
    def src_caps(self):
        """The Source_Capabilities the port should send: src_pdos with the
        first PDO's flags as the VIF gives them."""
        g = self.get
        flags = fixed_src_pdo(0, 0, drp=self.drp, usb_suspend=not g("USB_Suspend_May_Be_Cleared"),
                              unconstrained=bool(g("Unconstrained_Power")), usb_comms=bool(g("USB_Comms_Capable")),
                              drd=bool(g("DR_Swap_To_UFP_Supported") or g("DR_Swap_To_DFP_Supported")),
                              unchunked=bool(g("Unchunked_Extended_Messages_Supported")),
                              epr=bool(g("EPR_Supported_As_Src")))
        return [self.src_pdos[0] | flags] + self.src_pdos[1:] if self.src_pdos else []


# --- the CTS common checks ----------------------------------------------------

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
        self.last_caps = None              # the last Source_Capabilities either way (words)
        self.prev = {}                     # sop -> the UUT's last frame (not GoodCRC)
        self.acked = {}                    # sop -> it got its GoodCRC
        self.expect_zero = {"SOP", "SOP1", "SOP2"} if self.fresh else set()  # the next UUT MessageID must be 0
        self.prs = None                    # PR_Swap accepted: who sent the Accept
        self.drs_accept = None             # the UUT's DR_Swap Accept waiting for its GoodCRC
        self.last_partner = None
        frames = [e for e in events if isinstance(e, Frame)]
        for i, f in enumerate(frames):
            nxt = frames[i + 1] if i + 1 < len(frames) else None
            if f.signal:
                self._reset_signal(f)
            elif f.sender == "partner":
                self._partner_frame(f, nxt)
            else:
                self._uut_frame(f, nxt)
        return self.failures

    # roles, MessageIDs, swaps

    def _reset_signal(self, f):
        if f.sop == "HARD_RESET":
            if f.sender == "uut":
                self.fail("COMMON.CHECK.PD.5#2", f.t, "the UUT sent Hard Reset")
            self.expect_zero = {"SOP", "SOP1", "SOP2"}
            self.prev.clear()
            self.dfp = self.source
            self.tester_requested = False
            self.prs = None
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
            if f.name == "Request":
                self.tester_requested = True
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
        if sop == "SOP":
            if self.prs is not None and f.name == "PS_RDY":
                self.source = not self.source  # the UUT's PS_RDY in a PR_Swap carries its new role
                self.prs = None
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
        if self.source and self.role0 == "source" and not self.tester_requested and sop == "SOP":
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
        if f.name == "Soft_Reset" or sop in self.expect_zero:
            if f.msg_id != 0:
                bad.append(("msg_id", f"MessageID {f.msg_id}, 0 expected"))
        elif prev is not None and not retry:
            want = (prev.msg_id + 1) & 7
            if f.msg_id != want:
                bad.append(("msg_id", f"MessageID {f.msg_id}, {want} expected after {prev.msg_id}"))
        self.expect_zero.discard(sop)
        if not retry:
            self.prev[sop] = f
            self.acked[sop] = False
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


# --- the tester ---------------------------------------------------------------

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
