"""Messages and data objects (PD R3.2 6.2, 6.4): header and payload
fields, the data objects a test decodes and the ones it sends."""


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
