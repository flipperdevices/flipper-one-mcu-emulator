"""The host's side of UCSI over the MCU's I2C slave: a minimal OPM.

The firmware maps the UCSI 3.0 register file at 0x0500 of its I2C slave
(0x69, 16-bit register addresses, most significant byte first): VERSION +0,
CCI +4, CONTROL +8 (writing its last byte runs the command), MESSAGE_IN
+0x10, MESSAGE_OUT +0x110. This talks to it through the emulator's live I2C1
master, standing in for Linux's ucsi driver; it is not that driver.

It polls CCI, clearing the UCSI bit of the interrupt register 0x0102 (read to
clear; GPIO42 goes low with it) on the way, and reads CCI until two reads
agree: the slave hands out the bytes of CCI one by one while the PPM may be
rewriting them, so a single read can mix old and new bytes.

    emu = Emulator(..., env={"M33MU_I2C1_MASTER": "live"}).start()
    opm = Ucsi(emu)
    opm.reset()
    print(opm.connector_status(1))
"""

import re
import struct

ADDR = 0x69
BASE = 0x0500
STATUS = 0x0000          # bit 1: the UCSI interrupt register has a bit set
UCSI_INTERRUPT = 0x0102
UCSI_INTERRUPT_MASK = 0x0182
INT_GPIO = 42            # CPU_INTn, low while STATUS is not 0
CCI, CONTROL, MESSAGE_IN, MESSAGE_OUT = 0x04, 0x08, 0x10, 0x110

# CCI bits (UCSI 3.0 table 4-3)
CONNECTOR_CHANGE = 0x7F << 1
NOT_SUPPORTED = 1 << 25
CANCEL_COMPLETED = 1 << 26
RESET_COMPLETED = 1 << 27
BUSY = 1 << 28
ACK_COMMAND = 1 << 29
ERROR = 1 << 30
COMMAND_COMPLETED = 1 << 31

# commands (UCSI 3.0 appendix A.1)
PPM_RESET = 0x01
CANCEL = 0x02
CONNECTOR_RESET = 0x03
ACK_CC_CI = 0x04
SET_NOTIFICATION_ENABLE = 0x05
GET_CAPABILITY = 0x06
GET_CONNECTOR_CAPABILITY = 0x07
SET_CCOM = 0x08
SET_UOR = 0x09
SET_PDR = 0x0B
GET_ALTERNATE_MODES = 0x0C
GET_CAM_SUPPORTED = 0x0D
GET_CURRENT_CAM = 0x0E
SET_NEW_CAM = 0x0F
GET_PDOS = 0x10
GET_CABLE_PROPERTY = 0x11
GET_CONNECTOR_STATUS = 0x12
GET_ERROR_STATUS = 0x13
SET_POWER_LEVEL = 0x14
GET_PD_MESSAGE = 0x15
GET_ATTENTION_VDO = 0x16
GET_CAM_CS = 0x18
LPM_FW_UPDATE_REQUEST = 0x19
SECURITY_REQUEST = 0x1A
SET_RETIMER_MODE = 0x1B
SET_SINK_PATH = 0x1C
SET_PDOS = 0x1D
READ_POWER_LEVEL = 0x1E
CHUNKING_SUPPORT = 0x1F
SET_USB = 0x21
GET_LPM_PPM_INFO = 0x22

# GET_CAPABILITY bmOptionalFeatures (UCSI 3.0 table 6-14)
OPT = {"SET_CCOM": 0, "SET_POWER_LEVEL": 1, "ALT_MODE_DETAILS": 2, "ALT_MODE_OVERRIDE": 3, "PDO_DETAILS": 4,
       "CABLE_DETAILS": 5, "EXTERNAL_SUPPLY_NOTIFICATION": 6, "PD_RESET_NOTIFICATION": 7, "GET_PD_MESSAGE": 8,
       "GET_ATTENTION_VDO": 9, "FW_UPDATE_REQUEST": 10, "NEGOTIATED_POWER_LEVEL_CHANGE": 11, "SECURITY_REQUEST": 12,
       "SET_RETIMER_MODE": 13, "CHUNKING": 14}
# bmAttributes
ATTR = {"DISABLED_STATE": 0, "BATTERY_CHARGING": 1, "USB_PD": 2, "TYPEC_CURRENT": 6, "POWER_AC": 8, "POWER_OTHER": 10,
        "POWER_VBUS": 14}
# SET_NOTIFICATION_ENABLE bits (UCSI 3.0 table 6-24), the same as the
# GET_CONNECTOR_STATUS change bits from 1 to 15; Sink Path Status Change is
# bit 13 of the change field and bit 16 here
NTFY = {"COMMAND_COMPLETED": 0, "EXTERNAL_SUPPLY": 1, "POWER_OP_MODE": 2, "ATTENTION": 3, "FW_UPDATE_REQUEST": 4,
        "PROVIDER_CAPS": 5, "NEGOTIATED_POWER_LEVEL": 6, "PD_RESET": 7, "CAM": 8, "BATTERY_CHARGING": 9,
        "SECURITY_REQUEST": 10, "PARTNER": 11, "POWER_DIRECTION": 12, "SET_RETIMER_MODE": 13, "CONNECT": 14,
        "ERROR": 15, "SINK_PATH": 16}
CHANGE = {"EXTERNAL_SUPPLY": 1, "POWER_OP_MODE": 2, "ATTENTION": 3, "FW_UPDATE_REQUEST": 4, "PROVIDER_CAPS": 5,
          "NEGOTIATED_POWER_LEVEL": 6, "PD_RESET": 7, "CAM": 8, "BATTERY_CHARGING": 9, "SECURITY_REQUEST": 10,
          "PARTNER": 11, "POWER_DIRECTION": 12, "SINK_PATH": 13, "CONNECT": 14, "ERROR": 15}
# GET_ERROR_STATUS Error Information (UCSI 3.0 table 6-48)
ERR = {"UNRECOGNIZED_COMMAND": 0, "NONEXISTENT_CONNECTOR": 1, "INVALID_PARAMETERS": 2, "INCOMPATIBLE_PARTNER": 3,
       "CC_COMMUNICATION": 4, "DEAD_BATTERY": 5, "CONTRACT_NEGOTIATION": 6, "OVERCURRENT": 7, "UNDEFINED": 8,
       "PARTNER_REJECTED_SWAP": 9, "HARD_RESET": 10, "POLICY_CONFLICT": 11, "SWAP_REJECTED": 12,
       "REVERSE_CURRENT": 13, "SINK_PATH_REJECTED": 14}

POWER_OP_MODES = {1: "USB default", 2: "BC", 3: "PD", 4: "Type-C 1.5A", 5: "Type-C 3A", 6: "Type-C 5A"}
PARTNER_TYPES = {1: "DFP", 2: "UFP", 3: "powered cable", 4: "powered cable + UFP", 5: "debug accessory",
                 6: "audio accessory"}


class UcsiError(Exception):
    pass


def fixed_pdo(mv, ma, dual_role_power=True, usb_comms=True, dual_role_data=True):
    """A Fixed Supply PDO, source or sink (PD R3.0 Tables 6-9 and 6-14: the
    same bits here; bit 28, USB Suspend or Higher Capability, stays 0)."""
    return (int(dual_role_power) << 29) | (int(usb_comms) << 26) | (int(dual_role_data) << 25) | ((mv // 50) << 10) | (ma // 10)


class Result:
    def __init__(self, cci, data):
        self.cci = cci
        self.data = data

    @property
    def error(self):
        return bool(self.cci & ERROR)

    @property
    def not_supported(self):
        return bool(self.cci & NOT_SUPPORTED)

    @property
    def cancelled(self):
        return bool(self.cci & CANCEL_COMPLETED)

    @property
    def connector_change(self):
        return (self.cci & CONNECTOR_CHANGE) >> 1

    def __repr__(self):
        return f"Result(cci=0x{self.cci:08x}, data={self.data.hex()})"


class Ucsi:
    def __init__(self, emu, poll=0.001):
        self.emu = emu
        self.poll = poll

    # --- the register file --------------------------------------------------

    def read(self, offset, n):
        out = b""
        while n > 0:
            k = min(n, 32)
            a = BASE + offset + len(out)
            line = self.emu.i2c1(f"write_read {ADDR:02x} {a >> 8:02x} {a & 0xff:02x} : {k}")
            m = re.search(r"-> OK read: ([0-9a-f ]+)$", line)
            if not m:
                raise UcsiError(f"read 0x{a:04x}: {line}")
            out += bytes.fromhex(m.group(1))
            n -= k
        return out

    def write(self, offset, data):
        done = 0
        while done < len(data):
            chunk = data[done:done + 32]
            a = BASE + offset + done
            line = self.emu.i2c1(f"write {ADDR:02x} {a >> 8:02x} {a & 0xff:02x} " + " ".join(f"{b:02x}" for b in chunk))
            if "-> OK" not in line:
                raise UcsiError(f"write 0x{a:04x}: {line}")
            done += len(chunk)

    def alert(self):
        """Read (and so clear) the UCSI interrupt bit."""
        a = UCSI_INTERRUPT
        line = self.emu.i2c1(f"write_read {ADDR:02x} {a >> 8:02x} {a & 0xff:02x} : 2")
        m = re.search(r"-> OK read: ([0-9a-f ]+)$", line)
        if not m:
            raise UcsiError(f"read 0x{a:04x}: {line}")
        return bool(int.from_bytes(bytes.fromhex(m.group(1)), "little") & 1)

    def reg16(self, address):
        """A 16-bit register of the intercom map (not of the UCSI window)."""
        line = self.emu.i2c1(f"write_read {ADDR:02x} {address >> 8:02x} {address & 0xff:02x} : 2")
        m = re.search(r"-> OK read: ([0-9a-f ]+)$", line)
        if not m:
            raise UcsiError(f"read 0x{address:04x}: {line}")
        return int.from_bytes(bytes.fromhex(m.group(1)), "little")

    def set_reg16(self, address, value):
        line = self.emu.i2c1(f"write {ADDR:02x} {address >> 8:02x} {address & 0xff:02x} "
                             f"{value & 0xff:02x} {value >> 8:02x}")
        if "-> OK" not in line:
            raise UcsiError(f"write 0x{address:04x}: {line}")

    def mask_alert(self, masked=True):
        """The UCSI bit of the interrupt mask register 0x0182."""
        self.set_reg16(UCSI_INTERRUPT_MASK, int(masked))

    def int_line(self):
        """CPU_INTn (GPIO42): True while it is low, an interrupt pending."""
        return self.emu.pin(INT_GPIO) == 0

    def wait_alert(self, timeout=1.0):
        waited = 0.0
        while not self.alert():
            if waited >= timeout:
                raise UcsiError(f"no UCSI interrupt within {timeout} s")
            self.emu.run(self.poll)
            waited += self.poll

    def version(self):
        """bcdUCSI, e.g. 0x0300."""
        return struct.unpack("<H", self.read(0, 2))[0]

    def cci(self):
        return struct.unpack("<I", self.read(CCI, 4))[0]

    # --- commands ---------------------------------------------------------------

    def stable_cci(self):
        a, b = self.cci(), self.cci()
        while a != b:
            a, b = b, self.cci()
        return a

    def wait_cci(self, mask, timeout=1.0):
        """CCI once it has one of the mask bits and is not busy. Each round
        clears the UCSI interrupt bit and reads CCI until two reads agree."""
        waited = 0.0
        while True:
            self.alert()
            cci = self.stable_cci()
            if cci & mask and not cci & BUSY:
                return cci
            if waited >= timeout:
                raise UcsiError(f"CCI 0x{cci:08x}: no 0x{mask:08x} after {timeout} s")
            self.emu.run(self.poll)
            waited += self.poll

    def control(self, code, params=0, length=0):
        """Write CONTROL and go on: no wait for the PPM."""
        self.write(CONTROL, struct.pack("<Q", code | (length << 8) | (params << 16)))

    def command(self, code, params=0, data_out=b"", ack=True, timeout=1.0):
        """Run a command: MESSAGE_OUT, CONTROL, wait for Command Completed,
        read MESSAGE_IN, then ACK_CC_CI unless ack is False. params are the
        CONTROL bits from bit 16 up."""
        if data_out:
            self.write(MESSAGE_OUT, data_out)
        control = code | (len(data_out) << 8) | (params << 16)
        self.write(CONTROL, struct.pack("<Q", control))
        cci = self.wait_cci(RESET_COMPLETED if code == PPM_RESET else COMMAND_COMPLETED, timeout)
        length = (cci >> 8) & 0xFF
        data = self.read(MESSAGE_IN, length) if length else b""
        if ack and code not in (PPM_RESET, ACK_CC_CI):
            self.ack(command=True)
        return Result(cci, data)

    def ack(self, command=False, connector_change=False):
        params = (1 if connector_change else 0) | (2 if command else 0)
        self.write(CONTROL, struct.pack("<Q", ACK_CC_CI | (params << 16)))
        return self.wait_cci(ACK_COMMAND)

    def reset(self):
        return self.command(PPM_RESET)

    def cancel(self):
        """CANCEL: nothing is ever Busy here, so it only completes."""
        return self.command(CANCEL)

    def set_notifications(self, mask=0xFFFF):
        return self.command(SET_NOTIFICATION_ENABLE, mask)

    def capability(self):
        return self.command(GET_CAPABILITY)

    def capability_fields(self):
        """GET_CAPABILITY, decoded."""
        r = self.capability()
        if r.error or len(r.data) < 16:
            raise UcsiError(f"GET_CAPABILITY: {r}")
        d = r.data
        return {
            "attributes": int.from_bytes(d[0:4], "little"),
            "connectors": d[4] & 0x7F,
            "optional": int.from_bytes(d[5:8], "little"),
            "alt_modes": d[8],
            "bcd_bc": int.from_bytes(d[10:12], "little"),
            "bcd_pd": int.from_bytes(d[12:14], "little"),
            "bcd_typec": int.from_bytes(d[14:16], "little"),
        }

    def connector_capability(self, connector=1):
        """GET_CONNECTOR_CAPABILITY: the raw Result; bits() decodes its data."""
        return self.command(GET_CONNECTOR_CAPABILITY, connector)

    def set_ccom(self, connector=1, rp=False, rd=False, drp=False, disabled=False):
        """SET_CCOM: the CC operation modes the OPM accepts."""
        mode = int(rp) | (int(rd) << 1) | (int(drp) << 2) | (int(disabled) << 3)
        return self.command(SET_CCOM, connector | (mode << 7))

    def current_cam(self, connector=1):
        return self.command(GET_CURRENT_CAM, connector)

    def alternate_modes(self, connector=1, recipient=0, offset=0, count=1):
        """GET_ALTERNATE_MODES: [(svid, mode VDO)]; recipient 0 the
        connector, 1 SOP, 2 SOP', 3 SOP''. The connector number sits at
        bit 24 in this one command (Linux UCSI_GET_ALTMODE_*)."""
        r = self.command(GET_ALTERNATE_MODES, recipient | (connector << 8) | (offset << 16) | ((count - 1) << 24))
        if r.error or r.not_supported:
            return r, []
        modes = [struct.unpack_from("<HI", r.data, i) for i in range(0, len(r.data) - 5, 6)]
        return r, [m for m in modes if m[0]]

    def connector_status(self, connector=1):
        """GET_CONNECTOR_STATUS, decoded."""
        r = self.command(GET_CONNECTOR_STATUS, connector)
        if r.error or len(r.data) < 19:
            raise UcsiError(f"GET_CONNECTOR_STATUS: {r}")
        bits = int.from_bytes(r.data[:19], "little")

        def field(offset, size):
            return (bits >> offset) & ((1 << size) - 1)

        scale_mv = field(125, 4) * 5
        return {
            "change": field(0, 16),
            "power_op_mode": POWER_OP_MODES.get(field(16, 3), field(16, 3)),
            "connected": bool(field(19, 1)),
            "provider": bool(field(20, 1)),
            "partner_flags": field(21, 8),
            "partner_type": PARTNER_TYPES.get(field(29, 3), field(29, 3)),
            "rdo": field(32, 32),
            "orientation_flipped": bool(field(86, 1)),
            "sink_path": bool(field(87, 1)),
            "voltage_mv": field(129, 16) * scale_mv,
        }

    def cable_property(self, connector=1):
        """GET_CABLE_PROPERTY, decoded; raises on an error CCI."""
        r = self.command(GET_CABLE_PROPERTY, connector)
        if r.error or len(r.data) < 5:
            raise UcsiError(f"GET_CABLE_PROPERTY: {r}")
        speed = int.from_bytes(r.data[:2], "little")
        return {
            "speed": (speed >> 2) * (1000 ** (speed & 3)),  # bit/s
            "current_ma": r.data[2] * 50,
            "vbus": bool(r.data[3] & 1),
            "active": bool(r.data[3] & 2),
            "plug": ("Type-A", "Type-B", "Type-C", "other")[(r.data[3] >> 3) & 3],
        }

    def pdos(self, connector=1, partner=True, source=True, offset=0, count=4):
        params = connector | (int(partner) << 7) | (offset << 8) | ((count - 1) << 16) | (int(source) << 18)
        r = self.command(GET_PDOS, params)
        return [struct.unpack_from("<I", r.data, i)[0] for i in range(0, len(r.data) - 3, 4)]

    def set_pdr(self, connector=1, to_source=False, to_sink=False, accept=True):
        role = int(to_source) | (int(to_sink) << 1) | (int(accept) << 2)
        return self.command(SET_PDR, connector | (role << 7))

    def set_uor(self, connector=1, to_dfp=False, to_ufp=False, accept=True):
        role = int(to_dfp) | (int(to_ufp) << 1) | (int(accept) << 2)
        return self.command(SET_UOR, connector | (role << 7))

    def set_power_level(self, connector=1, sink_ma=0, source=False, max_w=0, source_ma=0, watt_lsb=False):
        """SET_POWER_LEVEL: as a sink, Request the contract's PDO again at
        sink_ma (0: its maximum); as a source (source=True), advertise the
        PDOs under max_w watts with their current trimmed to source_ma
        (0: no cap) and let the sink pick again. A renegotiation started by
        the OPM. Max Power goes in 0.5 W units, or 1 W with watt_lsb (the
        LSB bit); the Operating Current field is 7 bits of 50 mA."""
        ma = source_ma if source else sink_ma
        power = int(max_w) if watt_lsb else int(max_w * 2)
        return self.command(SET_POWER_LEVEL, connector | (int(source) << 7) | ((power & 0xFF) << 8) |
                            (int(watt_lsb) << 19) | (((ma // 50) & 0x7F) << 20))

    def error_status(self, connector=1):
        """GET_ERROR_STATUS: the Error Information bits, cleared by the read."""
        r = self.command(GET_ERROR_STATUS, connector)
        return int.from_bytes(r.data[:2], "little") if len(r.data) >= 2 else 0

    def set_sink_path(self, connector=1, enable=True):
        """SET_SINK_PATH: our draw from the partner's VBUS on or off. Not
        Supported until the firmware wires the charger's input switch."""
        return self.command(SET_SINK_PATH, connector | (int(enable) << 7))

    def set_pdos(self, connector=1, pdos=(), source=True):
        """SET_PDOS: replace our own source (or sink) PDO list in one chunk.
        pdos are raw 32-bit objects, see fixed_pdo."""
        data = b"".join(struct.pack("<I", p) for p in pdos)
        params = connector | (int(source) << 10) | (len(pdos) << 11) | (1 << 22)  # Data Index 0, End of Message
        return self.command(SET_PDOS, params, data)

    def connector_reset(self, connector=1, data_reset=False):
        """Hard Reset (Type-C ErrorRecovery) by default, Data Reset with data_reset."""
        return self.command(CONNECTOR_RESET, connector | (int(data_reset) << 7))

    def wait_connector_change(self, timeout=2.0):
        """The connector number from CCI once a connector change shows."""
        cci = self.wait_cci(CONNECTOR_CHANGE, timeout)
        return (cci & CONNECTOR_CHANGE) >> 1
