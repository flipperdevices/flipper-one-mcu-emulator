"""The OPM as Linux's ucsi driver is one: the command sequences of
drivers/usb/typec/ucsi/ucsi.c (kernel 7.4) over the Flipper One transport
(ucsi_flipper_one.c, the flipper-one-mcu regmap-irq), in emulated time.

It sends what the driver sends, in its order, and keeps what it would have
learned; every command lands in `steps` with its CCI, data and the error
the driver would return. Not modelled: the typec class, power supplies,
locking between works (one thing runs at a time here).

The interrupt: CPU_INTn (GPIO42) low, sampled every millisecond; the
regmap-irq reads the status register 0x0000 and the UCSI interrupt register
0x0102 (read to clear); the handler reads CCI (ucsi_notify_common).

    linux = Linux(Ucsi(emu))
    linux.init()                 # ucsi_init: reset, capabilities, the port
    emu.dev_set("pio", 0x22, "partner", "src")
    linux.wait_events(2.0)       # connector changes, partner tasks
    linux.pr_swap("source")      # ucsi_pr_swap
"""

import struct

from . import ucsi as U

TIMEOUT = 5.0          # UCSI_TIMEOUT_MS
SWAP_TIMEOUT = 5.0     # UCSI_SWAP_TIMEOUT_MS
PARTNER_TASK_DELAY = 1.0  # ucsi_partner_task(..., 1, HZ)
NTFY_CMD_COMPLETE, NTFY_ERROR, NTFY_CONNECTOR_CHANGE = 1 << 0, 1 << 15, 1 << 14
NTFY_ALL = 0xDBE7      # UCSI_ENABLE_NTFY_ALL >> 16
NAMES = {v: k for k, v in vars(U).items() if k.isupper() and isinstance(v, int) and 0 < v <= 0x22
         and k not in ("ADDR", "BASE", "STATUS", "CCI", "CONTROL", "MESSAGE_IN", "INT_GPIO")}


class Step:
    def __init__(self, name, command, cci, data, err):
        self.name, self.command, self.cci, self.data, self.err = name, command, cci, data, err

    def __repr__(self):
        return f"{self.name} 0x{self.command:016x} -> cci 0x{self.cci:08x} {self.data.hex()} {self.err or 'ok'}"


class Linux:
    def __init__(self, opm, poll=0.001):
        self.opm = opm
        self.emu = opm.emu
        self.poll = poll
        self.steps = []
        self.cap = {}
        self.ntfy = 0
        self.con_cap = 0
        self.status = {}
        self.partner = False
        self.partner_pd = False     # con->partner_pd: partner PDOs registered
        self.partner_pdos = {"source": [], "sink": []}
        self.port_pdos = {"source": [], "sink": []}
        self.port_altmodes = []
        self.partner_altmodes = []
        self.cable = None
        self.pending = set()       # connector change events (EVENT_PENDING)
        self.tasks = []            # partner tasks: [due, fn]
        self.swap_waiting = None   # "data" or ("power", previous role)
        self.swap_done = False

    # --- the transport ----------------------------------------------------------

    def _irq(self):
        """One sample of CPU_INTn; if low, what the irq thread does."""
        if self.emu.pin(U.INT_GPIO) != 0:
            return None
        if not self.opm.reg16(U.STATUS) & 2:
            return None
        if not self.opm.reg16(U.UCSI_INTERRUPT) & 1:
            return None
        cci = self.opm.cci()
        self._notify(cci)
        return cci

    def _notify(self, cci):
        """ucsi_notify_common."""
        if cci & U.BUSY:
            return
        num = (cci & U.CONNECTOR_CHANGE) >> 1
        if num and self.ntfy & NTFY_CONNECTOR_CHANGE and num <= self.cap.get("connectors", 0):
            self.pending.add(num)
        if cci & U.ACK_COMMAND and self._waiting == "ack":
            self._waiting = None
        if cci & U.COMMAND_COMPLETED and self._waiting == "cmd":
            self._waiting = None

    _waiting = None

    def sync_control(self, command, size=0):
        """ucsi_sync_control_common: CONTROL, wait for the interrupt that
        completes it, then CCI and MESSAGE_IN."""
        self._waiting = "ack" if command & 0xFF == U.ACK_CC_CI else "cmd"
        self.opm.write(U.CONTROL, struct.pack("<Q", command))
        waited, err = 0.0, None
        while self._waiting:
            if self._irq() is None:
                if waited >= TIMEOUT:
                    err = "ETIMEDOUT"
                    break
                self.emu.run(self.poll)
                waited += self.poll
        self._waiting = None
        cci = self.opm.cci()
        data = b""
        if not err and size and cci & U.COMMAND_COMPLETED:
            data = self.opm.read(U.MESSAGE_IN, size + (size & 1))[:size]
        return cci, data, err

    def run_command(self, command, size=0, conn_ack=False):
        """ucsi_run_command: (cci, data, error or None, length)."""
        cci, data, err = self.sync_control(command, size)
        if cci & U.BUSY:
            c2, _, e2, _ = self.run_command(U.CANCEL)
            return c2, data, e2 or "EBUSY", 0
        if err:
            return cci, data, err, 0
        if not cci & U.COMMAND_COMPLETED:
            return cci, data, "EIO", 0
        err = "EOPNOTSUPP" if cci & U.NOT_SUPPORTED else "EIO" if cci & U.ERROR else None
        ack = U.ACK_CC_CI | (1 << 17) | ((1 << 16) if conn_ack and not err else 0)
        if conn_ack and not err:
            self.pending.clear()
        _, _, aerr = self.sync_control(ack)
        if aerr:
            return cci, data, aerr, 0
        return cci, data, err, (cci >> 8) & 0xFF

    def send(self, command, size=0, conn_ack=False):
        """ucsi_send_command_common: the Step, its error as the driver's."""
        code = command & 0xFF
        if code == U.GET_ALTERNATE_MODES:
            num = (command >> 24) & 0x7F
        elif code in (U.PPM_RESET, U.CANCEL, U.ACK_CC_CI, U.SET_NOTIFICATION_ENABLE, U.GET_CAPABILITY):
            num = 0
        else:
            num = (command >> 16) & 0x7F
        cci, data, err, length = self.run_command(command, size, conn_ack)
        if cci & U.ERROR:
            err = self.read_error(num)
        step = Step(NAMES.get(code, f"0x{code:02x}"), command, cci, data, err)
        step.length = length
        self.steps.append(step)
        return step

    def read_error(self, num):
        """ucsi_read_error: GET_ERROR_STATUS, the error mapped."""
        cci, data, err, _ = self.run_command(U.GET_ERROR_STATUS | (num << 16), 2)
        if err:
            return err
        error = int.from_bytes(data[:2], "little")
        return {1 << 3: "EOPNOTSUPP", 1 << 4: "ECOMM", 1 << 6: "EPROTO", 1 << 5: "EPERM", 1 << 1: "EINVAL",
                1 << 0: "EINVAL", 1 << 2: "EINVAL"}.get(error, f"EIO(0x{error:04x})")

    # --- init -------------------------------------------------------------------

    def reset_ppm(self):
        """ucsi_reset_ppm: polled, no interrupts."""
        cci = self.opm.cci()
        if cci & U.RESET_COMPLETED:
            self.opm.write(U.CONTROL, struct.pack("<Q", U.SET_NOTIFICATION_ENABLE))
            waited = 0.0
            while waited < TIMEOUT:
                cci = self.opm.cci()
                if cci & U.COMMAND_COMPLETED:
                    break
                self.emu.run(0.02)
                waited += 0.02
            self.steps.append(Step("SET_NOTIFICATION_ENABLE", U.SET_NOTIFICATION_ENABLE, cci, b"",
                                   "EIO" if cci & U.RESET_COMPLETED else None))
        self.opm.write(U.CONTROL, struct.pack("<Q", U.PPM_RESET))
        waited, err = 0.0, None
        while True:
            if waited >= TIMEOUT:
                err = "ETIMEDOUT"
                break
            self.emu.run(0.02)
            waited += 0.02
            cci = self.opm.cci()
            if cci & ~U.RESET_COMPLETED:
                self.opm.write(U.CONTROL, struct.pack("<Q", U.PPM_RESET))
            if cci & U.RESET_COMPLETED:
                break
        self.steps.append(Step("PPM_RESET", U.PPM_RESET, cci, b"", err))
        return err

    def init(self):
        """ucsi_init: the steps, None or the first error."""
        if self.reset_ppm():
            return "reset"
        if self.send(U.SET_NOTIFICATION_ENABLE | ((NTFY_CMD_COMPLETE | NTFY_ERROR) << 16)).err:
            return "notifications"
        s = self.send(U.GET_CAPABILITY, 16)
        if s.err or len(s.data) < 16:
            return "capability"
        d = s.data
        self.cap = {"attributes": int.from_bytes(d[0:4], "little"), "connectors": d[4] & 0x7F,
                    "features": int.from_bytes(d[5:7], "little"), "alt_modes": d[8],
                    "pd_version": int.from_bytes(d[12:14], "little")}
        if not self.cap["connectors"]:
            return "connectors"
        err = self.register_port()
        if err:
            return err
        self.ntfy = self.supported_notifications()
        if self.send(U.SET_NOTIFICATION_ENABLE | (self.ntfy << 16)).err:
            return "notifications"
        cci = self.opm.cci()
        if (cci & U.CONNECTOR_CHANGE) >> 1:
            self.pending.add((cci & U.CONNECTOR_CHANGE) >> 1)
        return None

    def feature(self, name):
        return self.cap.get("features", 0) >> U.OPT[name] & 1

    def supported_notifications(self):
        """ucsi_get_supported_notifications, bits from 16 shifted down."""
        ntfy = NTFY_ALL
        if not self.feature("ALT_MODE_DETAILS"):
            ntfy &= ~(1 << 8)
        if not self.feature("PDO_DETAILS"):
            ntfy &= ~((1 << 6) | (1 << 5))
        if not self.feature("EXTERNAL_SUPPLY_NOTIFICATION"):
            ntfy &= ~(1 << 1)
        if not self.feature("PD_RESET_NOTIFICATION"):
            ntfy &= ~(1 << 7)
        ntfy |= 1 << 16  # sink path, UCSI 2.0 and up
        for feature, bit in (("GET_ATTENTION_VDO", 3), ("FW_UPDATE_REQUEST", 4), ("SECURITY_REQUEST", 10),
                             ("SET_RETIMER_MODE", 13)):
            if self.feature(feature):
                ntfy |= 1 << bit
        return ntfy

    def register_port(self):
        """ucsi_register_port, connector 1."""
        s = self.send(U.GET_CONNECTOR_CAPABILITY | (1 << 16), 4)
        if s.err:
            return "connector capability"
        self.con_cap = int.from_bytes(s.data[:4], "little")
        self.register_device_pdos()
        if self.register_altmodes(0):
            return "altmodes"
        if self.get_connector_status(False):
            return "status"
        if self.status["connected"]:
            self.partner = True
            self.pwr_opmode_change()
            if self.feature("CABLE_DETAILS"):
                self.check_cable()
            if self.status["power_op_mode"] == "PD":
                self.get_pdos("source", True)
                self.check_altmodes()
                self.check_connector_capability()
        return None

    # --- what it reads ----------------------------------------------------------

    def get_connector_status(self, conn_ack):
        s = self.send(U.GET_CONNECTOR_STATUS | (1 << 16), 19, conn_ack)
        if s.err:
            return s.err
        bits = int.from_bytes(s.data[:19].ljust(19, b"\0"), "little")

        def field(offset, size):
            return (bits >> offset) & ((1 << size) - 1)

        self.status = {"change": field(0, 16), "power_op_mode": U.POWER_OP_MODES.get(field(16, 3), field(16, 3)),
                       "connected": bool(field(19, 1)), "provider": bool(field(20, 1)),
                       "partner_type": U.PARTNER_TYPES.get(field(29, 3), field(29, 3)), "rdo": field(32, 32)}
        return None

    def get_pdos(self, role, partner):
        """ucsi_get_pdos: four, then the rest if four came."""
        if not self.feature("PDO_DETAILS"):
            return []
        out = []
        for offset, num in ((0, 4), (4, 3)):
            cmd = U.GET_PDOS | (1 << 16) | (int(partner) << 23) | (offset << 24) | ((num - 1) << 32)
            cmd |= (1 << 34) if role == "source" else 0
            s = self.send(cmd, num * 4)
            if s.err:
                return out
            got = s.length // 4
            out += [struct.unpack_from("<I", s.data, 4 * i)[0] for i in range(got)]
            if got < 4:
                break
        (self.partner_pdos if partner else self.port_pdos)[role] = out
        return out

    def register_device_pdos(self):
        self.get_pdos("source", False)
        self.get_pdos("sink", False)

    def register_altmodes(self, recipient):
        """ucsi_register_altmodes: one mode at a time until an empty SVID."""
        if not self.feature("ALT_MODE_DETAILS"):
            return None
        if recipient == 1 and self.partner_altmodes:
            return None
        modes = self.port_altmodes if recipient == 0 else self.partner_altmodes
        limit = self.cap["alt_modes"] if recipient == 0 else 30
        i = 0
        while i < limit:
            s = self.send(U.GET_ALTERNATE_MODES | (recipient << 16) | (1 << 24) | (i << 32), 12)
            if s.err:
                return s.err
            if s.length <= 0:
                return None
            num = s.length // 6
            i += num
            for j in range(num):
                svid, mid = struct.unpack_from("<HI", s.data, 6 * j)
                if not svid:
                    return None
                modes.append((svid, mid))
            if num == 0:
                return None
        return None

    def check_altmodes(self):
        self.register_altmodes(1)
        if self.partner_altmodes:
            self.send(U.GET_CURRENT_CAM | (1 << 16), 1)

    def check_connector_capability(self):
        """Partner PD revision, UCSI 2.1 and up."""
        if not self.partner:
            return
        s = self.send(U.GET_CONNECTOR_CAPABILITY | (1 << 16), 4)
        if not s.err:
            self.con_cap = int.from_bytes(s.data[:4], "little")

    def check_cable(self):
        if self.cable is not None:
            return
        s = self.send(U.GET_CABLE_PROPERTY | (1 << 16), 5)
        if not s.err and len(s.data) >= 4:
            self.cable = ("A", "B", "C", "other")[(s.data[3] >> 3) & 3]

    def register_partner_pdos(self):
        if self.partner_pd:
            return
        self.partner_pd = True
        self.get_pdos("source", True)
        self.get_pdos("sink", True)

    def check_connection(self):
        prev = self.status.get("connected")
        if self.get_connector_status(False):
            return
        if self.status["connected"] and not prev:
            self.partner = True
            self.pwr_opmode_change()
        elif not self.status["connected"]:
            self.unregister_partner()

    def pwr_opmode_change(self):
        """ucsi_pwr_opmode_change: in a PD contract, the source's PDOs now,
        the partner's modes, PDOs and PD revision a second later."""
        if self.status.get("power_op_mode") != "PD" or not self.partner:
            return
        now = self.emu.now()
        self.tasks.append([now, lambda: self.get_pdos("source", True)])
        for fn in (self.check_altmodes, self.register_partner_pdos, self.check_connector_capability):
            self.tasks.append([now + PARTNER_TASK_DELAY, fn])

    def unregister_partner(self):
        self.partner = False
        self.partner_pd = False
        self.partner_pdos = {"source": [], "sink": []}
        self.partner_altmodes = []
        self.cable = None
        self.tasks = []

    # --- events -----------------------------------------------------------------

    def handle_connector_change(self):
        """ucsi_handle_connector_change."""
        prev_role = self.status.get("provider")
        if self.get_connector_status(True):
            self.pending.clear()
            return
        change, role = self.status["change"], self.status["provider"]
        if change & (1 << U.CHANGE["POWER_DIRECTION"]) and role != prev_role:
            if self.swap_waiting == "power":
                self.swap_done = True
        if change & (1 << U.CHANGE["CONNECT"]):
            if self.status["connected"]:
                self.partner = True
                due = self.emu.now() + PARTNER_TASK_DELAY
                self.tasks.append([due, self.check_connection])
                if self.feature("CABLE_DETAILS"):
                    self.tasks.append([due, self.check_cable])
                if self.status["power_op_mode"] == "PD":
                    self.tasks.append([due, self.register_partner_pdos])
                    self.tasks.append([due, self.check_connector_capability])
            else:
                self.unregister_partner()
        if change & ((1 << U.CHANGE["POWER_OP_MODE"]) | (1 << U.CHANGE["NEGOTIATED_POWER_LEVEL"])):
            self.pwr_opmode_change()
        if self.partner and change & (1 << U.CHANGE["PARTNER"]):
            if self.partner_altmodes:
                self.send(U.GET_CURRENT_CAM | (1 << 16), 1)
            if self.swap_waiting == "data":
                self.swap_done = True
        if change & (1 << U.CHANGE["CAM"]) and self.partner:
            self.tasks.append([self.emu.now() + PARTNER_TASK_DELAY, self.check_altmodes])

    def wait_events(self, seconds):
        """Run for `seconds`: interrupts, connector change work, partner
        tasks, as the kernel would in that time."""
        end = self.emu.now() + seconds
        while self.emu.now() < end:
            self._irq()
            if self.pending:
                self.handle_connector_change()
                continue
            due = [t for t in self.tasks if t[0] <= self.emu.now()]
            for t in due:
                self.tasks.remove(t)
                t[1]()
            if not due:
                self.emu.run(self.poll)

    def _swap(self, kind, command):
        self.swap_waiting, self.swap_done = kind, False
        s = self.send(command)
        if s.err == "ETIMEDOUT":
            self.reset_ppm()
            self.send(U.SET_NOTIFICATION_ENABLE | (self.ntfy << 16))
            self.send(U.CONNECTOR_RESET | (1 << 16))
        if s.err:
            self.swap_waiting = None
            return s.err
        end = self.emu.now() + SWAP_TIMEOUT
        while not self.swap_done and self.emu.now() < end:
            self.wait_events(0.01)
        self.swap_waiting = None
        return None if self.swap_done else "ETIMEDOUT"

    def dr_swap(self, role):
        """ucsi_dr_swap: role "host" or "device"."""
        if not self.partner:
            return "ENOTCONN"
        if (self.status["partner_type"] == "DFP" and role == "device") or \
                (self.status["partner_type"] == "UFP" and role == "host"):
            return None
        return self._swap("data", U.SET_UOR | (1 << 16) | ((1 if role == "host" else 2) << 23) | (1 << 25))

    def pr_swap(self, role):
        """ucsi_pr_swap: role "source" or "sink"."""
        if not self.partner:
            return "ENOTCONN"
        if self.status["provider"] == (role == "source"):
            return None
        err = self._swap("power", U.SET_PDR | (1 << 16) | ((1 if role == "source" else 2) << 23) | (1 << 25))
        if err:
            return err
        if self.status["power_op_mode"] != "PD":
            self.send(U.CONNECTOR_RESET | (1 << 16))
            return "EPROTO"
        return None

    def unregister(self):
        """ucsi_unregister: notifications off, no wait."""
        self.opm.write(U.CONTROL, struct.pack("<Q", U.SET_NOTIFICATION_ENABLE))
        self.ntfy = 0
