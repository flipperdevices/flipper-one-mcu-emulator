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
UCSI_INTERRUPT = 0x0102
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
CONNECTOR_RESET = 0x03
ACK_CC_CI = 0x04
SET_NOTIFICATION_ENABLE = 0x05
GET_CAPABILITY = 0x06
GET_CONNECTOR_CAPABILITY = 0x07
SET_UOR = 0x09
SET_PDR = 0x0B
GET_PDOS = 0x10
GET_CONNECTOR_STATUS = 0x12
GET_ERROR_STATUS = 0x13
SET_POWER_LEVEL = 0x14

POWER_OP_MODES = {1: "USB default", 2: "BC", 3: "PD", 4: "Type-C 1.5A", 5: "Type-C 3A", 6: "Type-C 5A"}
PARTNER_TYPES = {1: "DFP", 2: "UFP", 3: "powered cable", 4: "powered cable + UFP", 5: "debug accessory",
                 6: "audio accessory"}


class UcsiError(Exception):
    pass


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

    def set_notifications(self, mask=0xFFFF):
        return self.command(SET_NOTIFICATION_ENABLE, mask)

    def capability(self):
        return self.command(GET_CAPABILITY)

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

    def set_power_level(self, connector=1, sink_ma=0, source=False):
        """SET_POWER_LEVEL: as a sink, Request the contract's PDO again at
        sink_ma (0: its maximum); a renegotiation started by the OPM."""
        return self.command(SET_POWER_LEVEL, connector | (int(source) << 7) | ((sink_ma // 50) << 20))

    def connector_reset(self, connector=1, data_reset=False):
        """Hard Reset (Type-C ErrorRecovery) by default, Data Reset with data_reset."""
        return self.command(CONNECTOR_RESET, connector | (int(data_reset) << 7))

    def wait_connector_change(self, timeout=2.0):
        """The connector number from CCI once a connector change shows."""
        cci = self.wait_cci(CONNECTOR_CHANGE, timeout)
        return (cci & CONNECTOR_CHANGE) >> 1
