"""UCSI 3.0 over the MCU's I2C slave against the target device: what an OPM
(Linux's ucsi driver) may rely on. See docs/ucsi-compliance.md.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests/ucsi -p test_ucsi_cts.py -v
    F1EMU_CTS=full ...    # the full set, not only the core one

The target is the port of tests/flipper-one.vif.xml (a DRP, USB 3.2 Gen 1,
DisplayPort as DFP_D) behind an honest PPM: it claims in GET_CAPABILITY what
it does, does what it claims, and answers the rest Not Supported. Scenarios
return pd.Failure lists, as the CTS tests do; GAPS names what the firmware
does instead of a check (runner.py), each a line of docs/ucsi-compliance-gaps.md.
"""

import os
import struct
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))  # f1emu
sys.path.insert(0, os.path.join(HERE, ".."))  # runner, gaps

from f1emu import Device, Emulator, Ucsi, UcsiError  # noqa: E402
from f1emu import pd  # noqa: E402
from f1emu import ucsi as U  # noqa: E402
from f1emu.ucsi import fixed_pdo  # noqa: E402
from f1emu.ucsi_linux import Linux  # noqa: E402
from runner import BUILD, Scenario, ScenarioCase, build  # noqa: E402

F = pd.Failure
VIF = pd.Vif()
SRC_PDOS, SNK_PDOS = len(VIF.src_pdos), len(VIF.snk_pdos)

# the DisplayPort mode of the VIF (SVID FF01, DFP_D, pin assignments C, D, E)
DP_SVID, DP_VDO = 0xFF01, 0x1C46
# every notification the target supports (UCSI 3.0 table 6-24)
NTFY_ALL = sum(1 << U.NTFY[n] for n in ("COMMAND_COMPLETED", "POWER_OP_MODE", "PROVIDER_CAPS",
                                        "NEGOTIATED_POWER_LEVEL", "PD_RESET", "CAM", "PARTNER", "POWER_DIRECTION",
                                        "CONNECT", "ERROR"))
# GET_CAPABILITY of the target
OPT_SET = ("SET_CCOM", "SET_POWER_LEVEL", "ALT_MODE_DETAILS", "PDO_DETAILS", "CABLE_DETAILS",
           "PD_RESET_NOTIFICATION", "NEGOTIATED_POWER_LEVEL_CHANGE")
OPT_CLEAR = ("ALT_MODE_OVERRIDE", "EXTERNAL_SUPPLY_NOTIFICATION", "GET_PD_MESSAGE", "GET_ATTENTION_VDO",
             "FW_UPDATE_REQUEST", "SECURITY_REQUEST", "SET_RETIMER_MODE", "CHUNKING")
ATTR_SET = ("USB_PD", "TYPEC_CURRENT", "POWER_VBUS")
ATTR_CLEAR = ("DISABLED_STATE",)
# commands the target answers Not Supported, with the GET_CAPABILITY bit
# that would claim them
UNSUPPORTED = {"SET_NEW_CAM": "ALT_MODE_OVERRIDE", "GET_CAM_CS": None, "GET_ATTENTION_VDO": "GET_ATTENTION_VDO",
               "GET_PD_MESSAGE": "GET_PD_MESSAGE", "READ_POWER_LEVEL": None, "CHUNKING_SUPPORT": "CHUNKING",
               "SET_USB": None, "GET_LPM_PPM_INFO": None, "SET_RETIMER_MODE": "SET_RETIMER_MODE",
               "LPM_FW_UPDATE_REQUEST": "FW_UPDATE_REQUEST", "SECURITY_REQUEST": "SECURITY_REQUEST"}
# MESSAGE_IN lengths (UCSI 3.0 section 6.5)
DATA_LENGTH = {"GET_CAPABILITY": 16, "GET_CONNECTOR_CAPABILITY": 4, "GET_CONNECTOR_STATUS": 19,
               "GET_ERROR_STATUS": 16, "GET_CURRENT_CAM": 1, "GET_CABLE_PROPERTY": 5}
# connector-scoped commands, the rest of CONTROL valid; f(connector) -> params
SCOPED = {
    "GET_CONNECTOR_CAPABILITY": lambda c: c,
    "GET_CONNECTOR_STATUS": lambda c: c,
    "GET_PDOS": lambda c: c | (1 << 18),
    "GET_CABLE_PROPERTY": lambda c: c,
    "SET_UOR": lambda c: c | (4 << 7),
    "SET_PDR": lambda c: c | (4 << 7),
    "SET_POWER_LEVEL": lambda c: c,
    "SET_CCOM": lambda c: c | (4 << 7),
    "GET_CURRENT_CAM": lambda c: c,
    "GET_CAM_SUPPORTED": lambda c: c,
    "CONNECTOR_RESET": lambda c: c,
    "SET_SINK_PATH": lambda c: c | (1 << 7),
    "GET_ALTERNATE_MODES": lambda c: c << 8,
}
# out of range: (name, command, params) -> Invalid Command Specific Parameters
BAD_PARAMETERS = (
    ("GET_PDOS_OFFSET", U.GET_PDOS, 1 | (8 << 8) | (1 << 18)),
    ("SET_PDR_NO_ROLE", U.SET_PDR, 1),
    ("SET_PDR_BOTH", U.SET_PDR, 1 | (7 << 7)),
    ("SET_UOR_BOTH", U.SET_UOR, 1 | (7 << 7)),
    ("SET_CCOM_NONE", U.SET_CCOM, 1),
    ("SET_CCOM_DISABLED", U.SET_CCOM, 1 | (8 << 7)),
    ("SET_PDOS_NONE", U.SET_PDOS, 1 | (1 << 10) | (1 << 22)),
)


def change_bits(*names):
    return sum(1 << U.CHANGE[n] for n in names)


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class UcsiCase(ScenarioCase):
    """One emulator for the class; every scenario starts with nothing
    plugged, the PPM reset and every notification on."""

    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_I2C1_MASTER": "live", "M33MU_FUSB302_LOG": "fusb302.log",
                                "M33MU_PD_TRACE": "pd.trace"}).start()
        Device(cls.emu).boot()
        cls.opm = Ucsi(cls.emu)
        cls.trace = pd.Trace(cls.emu)
        if cls.opm.version() == 0:
            cls.emu.close()
            raise unittest.SkipTest("the firmware exposes no UCSI")
        cls.results = {}

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    # --- the partner --------------------------------------------------------

    def set(self, name, value):
        self.emu.dev_set("pio", 0x22, name, value)

    def plug(self, partner, seconds=1.5, **settings):
        for name, value in settings.items():
            self.set(name, value)
        self.set("partner", partner)
        self.emu.run(seconds)

    def base(self, notifications=NTFY_ALL):
        self.set("partner", "none")
        for name, value in (("flip", 0), ("rp", "default"), ("pd", 1), ("pdos", "5000:3000,9000:3000"),
                            ("req", 1), ("dp", 0), ("fault", "clear")):
            self.set(name, value)
        self.emu.run(0.7)
        self.opm.reset()
        self.opm.set_notifications(notifications)
        self.opm.reg16(0x0104)  # system interrupts: not ours
        self.opm.alert()

    def run_scenario(self, sc):
        self.fails = []
        self.base()
        sc.run(self) if callable(sc.run) else getattr(self, sc.run)()
        return self.fails

    # --- checks -------------------------------------------------------------

    def check(self, ok, check, text, cause=None):
        if not ok:
            self.fails.append(F(check, int(self.emu.now() * 1e6), text, cause))
        return ok

    def status(self):
        st = self.opm.connector_status(1)
        self.opm.ack(connector_change=True)
        return st

    def completed(self, check, r, length=None):
        """A command that should simply work."""
        ok = self.check(not r.error and not r.not_supported, check, f"failed: {r}")
        if ok and length is not None:
            ok = self.check(len(r.data) == length, check, f"{len(r.data)} bytes, not {length}: {r}", "length")
        return ok

    def not_supported(self, check, r):
        self.check(r.not_supported and not r.error and not r.data, check, f"not Not Supported alone: {r}")

    def fails_with(self, check, r, error):
        if not self.check(r.error and not r.not_supported, check, f"not an Error: {r}"):
            return
        got = self.opm.error_status(1)
        self.check(got == 1 << U.ERR[error], check, f"Error Information 0x{got:04x}, not {error}", "code")
        self.check(self.opm.error_status(1) == 0, check, "Error Information not cleared by its read", "clear")


# --- commands the firmware has, untested so far ---------------------------------

def get_connector_capability(case):
    r = case.opm.connector_capability(1)
    if not case.completed("CMD.CONCAP", r, 4):
        return
    cap = int.from_bytes(r.data[:4], "little")
    for name, bit, want in (("DRP", 2, 1), ("RP_ONLY", 0, 0), ("RD_ONLY", 1, 0), ("AUDIO", 3, 0), ("DEBUG", 4, 0),
                            ("USB2", 5, 1), ("USB3", 6, 1), ("ALT_MODE", 7, 1), ("PROVIDER", 8, 1),
                            ("CONSUMER", 9, 1), ("SWAP_TO_DFP", 10, 1), ("SWAP_TO_UFP", 11, 1),
                            ("SWAP_TO_SRC", 12, 1), ("SWAP_TO_SNK", 13, 1), ("PARTNER_PD_REV", 27, 0)):
        case.check((cap >> bit) & 1 == want, f"CMD.CONCAP.{name}", f"0x{cap:08x}: bit {bit} not {want}")
    case.plug("src")
    case.status()
    r = case.opm.connector_capability(1)
    if case.completed("CMD.CONCAP", r, 4):
        rev = (int.from_bytes(r.data[:4], "little") >> 27) & 3
        case.check(rev == 2, "CMD.CONCAP.PARTNER_PD_REV", f"Partner PD Revision {rev} with a PD 3 source, not 2")


def set_ccom(case):
    def attached():
        return case.opm.connector_status(1)["connected"]

    case.completed("CMD.SET_CCOM", case.opm.set_ccom(1, rd=True))
    case.emu.run(0.2)
    case.plug("snk")
    case.check(not attached(), "CMD.SET_CCOM.RD", "Rd only, yet attached to a sink")
    case.set("partner", "none")
    case.emu.run(0.5)
    case.plug("src")
    st = case.opm.connector_status(1)
    case.check(st["connected"] and not st["provider"], "CMD.SET_CCOM.RD", f"Rd only, to a source: {st}")
    case.set("partner", "none")
    case.emu.run(0.7)

    case.completed("CMD.SET_CCOM", case.opm.set_ccom(1, rp=True))
    case.emu.run(0.2)
    case.plug("src")
    case.check(not attached(), "CMD.SET_CCOM.RP", "Rp only, yet attached to a source")
    case.set("partner", "none")
    case.emu.run(0.5)
    case.plug("snk")
    st = case.opm.connector_status(1)
    case.check(st["connected"] and st["provider"], "CMD.SET_CCOM.RP", f"Rp only, to a sink: {st}")
    case.set("partner", "none")
    case.emu.run(0.7)

    case.completed("CMD.SET_CCOM", case.opm.set_ccom(1, drp=True))
    case.emu.run(0.2)
    case.plug("src")
    st = case.opm.connector_status(1)
    case.check(st["connected"] and not st["provider"], "CMD.SET_CCOM.DRP", f"DRP again, to a source: {st}")


def get_partner_sink_pdos(case):
    # ucsi_register_partner_pdos asks for the partner's sink PDOs too: a
    # Get_Sink_Cap to the partner, its answer
    case.plug("snk")
    case.status()
    r = case.opm.command(U.GET_PDOS, 1 | (1 << 7) | (3 << 16))
    if case.completed("CMD.GET_PDOS.PARTNER_SINK", r):
        pdos = [struct.unpack_from("<I", r.data, i)[0] for i in range(0, len(r.data) - 3, 4)]
        case.check(pdos[:1] and pdos[0] >> 10 & 0x3FF == 100, "CMD.GET_PDOS.PARTNER_SINK",
                   f"the sink's PDOs: {[hex(p) for p in pdos]}", "content")


def get_partner_source_pdos(case):
    # ... and its source PDOs while we are the source: a Get_Source_Cap; a
    # sink-only partner has none, an empty list rather than an Error
    case.plug("snk")
    case.status()
    r = case.opm.command(U.GET_PDOS, 1 | (1 << 7) | (3 << 16) | (1 << 18))
    case.completed("CMD.GET_PDOS.PARTNER_SOURCE", r)


def get_current_cam(case):
    r = case.opm.current_cam(1)
    if case.completed("CMD.CURRENT_CAM", r, 1):
        case.check(r.data[0] == 0xFF, "CMD.CURRENT_CAM", f"0x{r.data[0]:02x} with nothing plugged, not 0xFF")


# --- our sink limit, set by the OPM ----------------------------------------------

def sink_limit(case, mark=0):
    """The most the charger may draw now, mA (the last "sink" event)."""
    sk = [e for e in case.trace.events(mark) if isinstance(e, dict) and e["ev"] == "sink"]
    return sk[-1]["ma"] if sk else None


def lower_sink_limit(how):
    # SET_PDOS with Sink Caps under the contract's current: the charger
    # keeps to the new limit at once, whatever the source says to the
    # Request that follows (Accept, Reject, or no Request while it holds
    # Rp at SinkTxNG)
    def run(case):
        check = f"PWR.SINK_LIMIT.{how.upper()}"
        case.plug("src", pdos="5000:3000")
        if not case.check(sink_limit(case) == 3000, check, f"{sink_limit(case)} mA on a 3 A contract", "setup"):
            return
        if how == "reject":
            case.set("fault", "rx:Request:reject:1")
        elif how == "txng":
            case.set("rp", "1.5")
        case.completed(check, case.opm.set_pdos(1, [fixed_pdo(5000, 1000)], source=False))
        case.emu.run(1.0)
        ma = sink_limit(case)
        case.check(ma is not None and ma <= 1000, check, f"the charger may draw {ma} mA under Sink Caps of 1000 mA")
    return run


def sink_request_wait(case):
    # Wait to our Request: the same Request again no sooner than
    # tSinkRequest, also when the OPM sets the same Sink Caps once more
    # while it is out
    case.completed("PWR.SINK_REQUEST.WAIT", case.opm.set_pdos(1, [fixed_pdo(5000, 1000)], source=False))
    case.plug("src", pdos="5000:3000")
    case.set("fault", "rx:Request:wait:1")
    m = case.trace.mark()
    for _ in range(2):
        case.completed("PWR.SINK_REQUEST.WAIT", case.opm.set_pdos(1, [fixed_pdo(5000, 3000)], source=False))
    case.emu.run(0.5)
    fr = case.trace.frames(m)
    wait = next((f for f in fr if f.sender == "partner" and f.name == "Wait"), None)
    if not case.check(wait is not None, "PWR.SINK_REQUEST.WAIT", "no Request answered Wait", "setup"):
        return
    again = next((f for f in fr if f.sender == "uut" and f.name == "Request" and f.t > wait.t), None)
    gap = (again.t - wait.end) if again else None
    case.check(gap is not None and gap >= pd.T["tSinkRequest"], "PWR.SINK_REQUEST.WAIT",
               f"the Request again {gap / 1000:.1f} ms after Wait, not tSinkRequest" if gap is not None
               else "no Request again after Wait")


# --- the DisplayPort mode of the VIF ---------------------------------------------

def alternate_modes(case):
    r, modes = case.opm.alternate_modes(1, recipient=0)
    if case.completed("ALT.CONNECTOR", r):
        case.check(modes == [(DP_SVID, DP_VDO)], "ALT.CONNECTOR",
                   f"{[(hex(s), hex(v)) for s, v in modes]}, not the VIF's DisplayPort DFP_D mode")
    r, modes = case.opm.alternate_modes(1, recipient=0, offset=1)
    if case.completed("ALT.CONNECTOR", r):
        case.check(not modes, "ALT.CONNECTOR", f"a mode past the last one: {modes}", "offset")

    case.plug("snk", seconds=2.0, dp=1)
    case.status()
    r, modes = case.opm.alternate_modes(1, recipient=1)
    if case.completed("ALT.PARTNER", r):
        case.check([s for s, _ in modes] == [DP_SVID], "ALT.PARTNER", f"the monitor's modes: {modes}")
    r = case.opm.command(U.GET_CAM_SUPPORTED, 1)
    if case.completed("ALT.CAM_SUPPORTED", r):
        case.check(r.data[:1] == b"\x01", "ALT.CAM_SUPPORTED", f"{r.data.hex()}, not DisplayPort (bit 0)")
    r = case.opm.current_cam(1)
    if case.completed("ALT.CURRENT_CAM", r, 1):
        case.check(r.data[0] == 0, "ALT.CURRENT_CAM", f"0x{r.data[0]:02x} with a DisplayPort monitor, not mode 0")


# --- GET_CAPABILITY and the commands the target does not have -------------------

def capability(case):
    try:
        cap = case.opm.capability_fields()
    except UcsiError as e:
        case.check(False, "CAP", str(e))
        return
    case.check(cap["connectors"] == 1, "CAP.CONNECTORS", f"{cap['connectors']} connectors")
    for name in OPT_SET:
        case.check(cap["optional"] >> U.OPT[name] & 1, f"CAP.OPT.{name}", f"0x{cap['optional']:06x}: not claimed")
    for name in OPT_CLEAR:
        case.check(not cap["optional"] >> U.OPT[name] & 1, f"CAP.OPT.{name}",
                   f"0x{cap['optional']:06x}: claimed, not there")
    for name in ATTR_SET:
        case.check(cap["attributes"] >> U.ATTR[name] & 1, f"CAP.ATTR.{name}", f"0x{cap['attributes']:08x}")
    for name in ATTR_CLEAR:
        case.check(not cap["attributes"] >> U.ATTR[name] & 1, f"CAP.ATTR.{name}", f"0x{cap['attributes']:08x}")
    case.check(cap["alt_modes"] == 1, "CAP.ALT_MODES", f"bNumAltModes {cap['alt_modes']}, the VIF has DisplayPort")
    case.check(cap["bcd_pd"] >> 8 == 3, "CAP.BCD_PD", f"bcdUSBPD 0x{cap['bcd_pd']:04x}")


def unsupported(case):
    cap = case.opm.capability_fields()
    for name, bit in UNSUPPORTED.items():
        r = case.opm.command(getattr(U, name), 1)
        case.not_supported(f"UNSUP.{name}", r)
        if bit:
            case.check(not cap["optional"] >> U.OPT[bit] & 1, f"UNSUP.{name}", f"{bit} claimed", "claimed")
        case.check(case.opm.error_status(1) == 0, f"UNSUP.{name}", "left Error Information", "error")
    case.completed("UNSUP.AFTER", case.opm.command(U.GET_CONNECTOR_STATUS, 1), 19)


# --- the transport --------------------------------------------------------------

def connector_number(case):
    for name, params in SCOPED.items():
        for connector in (0, 2):
            r = case.opm.command(getattr(U, name), params(connector))
            case.fails_with(f"XPORT.CONNECTOR.{name}", r, "NONEXISTENT_CONNECTOR")
    r = case.opm.set_pdos(2, [fixed_pdo(5000, 3000)])
    case.fails_with("XPORT.CONNECTOR.SET_PDOS", r, "NONEXISTENT_CONNECTOR")


def parameters(case):
    for name, code, params in BAD_PARAMETERS:
        case.fails_with(f"XPORT.PARAMS.{name}", case.opm.command(code, params), "INVALID_PARAMETERS")
    # MESSAGE_OUT: a length that is not whole PDOs, one past the count
    before = case.opm.pdos(1, partner=False, source=True, count=4)
    pdos = struct.pack("<II", fixed_pdo(5000, 3000), fixed_pdo(9000, 3000))
    r = case.opm.command(U.SET_PDOS, 1 | (1 << 10) | (2 << 11) | (1 << 22), pdos[:6])
    case.fails_with("XPORT.MESSAGE_OUT.PARTIAL", r, "INVALID_PARAMETERS")
    r = case.opm.command(U.SET_PDOS, 1 | (1 << 10) | (1 << 11) | (1 << 22), pdos)
    case.fails_with("XPORT.MESSAGE_OUT.OVER", r, "INVALID_PARAMETERS")
    after = case.opm.pdos(1, partner=False, source=True, count=4)
    case.check(after == before, "XPORT.MESSAGE_OUT.KEPT", f"our source PDOs {before} became {after}")


def message_in(case):
    def length(name, r, want):
        case.check(not r.error and len(r.data) == want, f"XPORT.MESSAGE_IN.{name}",
                   f"Data Length {len(r.data)}, not {want}: {r}")

    for name in ("GET_CAPABILITY", "GET_CONNECTOR_CAPABILITY", "GET_CONNECTOR_STATUS", "GET_CURRENT_CAM"):
        length(name, case.opm.command(getattr(U, name), 0 if name == "GET_CAPABILITY" else 1), DATA_LENGTH[name])
    length("GET_ERROR_STATUS", case.opm.command(U.GET_ERROR_STATUS, 1), 16)
    for name, code, params in (("SET_NOTIFICATION_ENABLE", U.SET_NOTIFICATION_ENABLE, NTFY_ALL),
                               ("SET_CCOM", U.SET_CCOM, 1 | (4 << 7)), ("CANCEL", U.CANCEL, 0)):
        length(name, case.opm.command(code, params), 0)
    # GET_PDOS hands over the PDOs there are: Linux takes Data Length / 4 for
    # their number and asks for more when it reads four
    length("GET_PDOS.SOURCE", case.opm.command(U.GET_PDOS, 1 | (3 << 16) | (1 << 18)), 4 * min(SRC_PDOS, 4))
    length("GET_PDOS.SINK", case.opm.command(U.GET_PDOS, 1 | (3 << 16)), 4 * min(SNK_PDOS, 4))
    length("GET_PDOS.SINK", case.opm.command(U.GET_PDOS, 1 | (4 << 8) | (2 << 16)), 4 * max(SNK_PDOS - 4, 0))
    case.plug("src")
    case.status()
    length("GET_PDOS.PARTNER", case.opm.command(U.GET_PDOS, 1 | (1 << 7) | (3 << 16) | (1 << 18)), 8)
    length("GET_CABLE_PROPERTY", case.opm.command(U.GET_CABLE_PROPERTY, 1), 5)
    # Linux reads MESSAGE_IN in one transfer of an even length
    r = case.opm.command(U.GET_CONNECTOR_STATUS, 1)
    line = case.emu.i2c1("write_read 69 05 10 : 20")
    whole = bytes.fromhex(line.split("read: ")[1]) if "read: " in line else b""
    case.check(whole[:19] == r.data, "XPORT.MESSAGE_IN.ONE_READ", f"{whole.hex()} against {r.data.hex()}")
    # read only: a write to CCI or MESSAGE_IN changes neither
    cci = case.opm.stable_cci()
    for offset in (U.CCI, U.MESSAGE_IN):
        try:
            case.opm.write(offset, b"\x55\xaa\x55\xaa")
        except UcsiError:
            pass
    case.check(case.opm.stable_cci() == cci, "XPORT.READONLY", "a write changed CCI")
    case.check(case.opm.read(U.MESSAGE_IN, 4) == whole[:4], "XPORT.READONLY", "a write changed MESSAGE_IN")


def control_writes(case):
    o = case.opm
    # two PPM_RESETs back to back, as ucsi_reset_ppm sends again: one reset
    o.control(U.PPM_RESET)
    o.control(U.PPM_RESET)
    cci = o.wait_cci(U.RESET_COMPLETED)
    case.check(cci == U.RESET_COMPLETED, "XPORT.CONTROL.RESET_TWICE", f"CCI 0x{cci:08x}")
    # Reset Completed pending: SET_NOTIFICATION_ENABLE clears it (ucsi_reset_ppm)
    o.control(U.SET_NOTIFICATION_ENABLE)
    cci = o.wait_cci(U.COMMAND_COMPLETED)
    case.check(not cci & U.RESET_COMPLETED, "XPORT.CONTROL.AFTER_RESET", f"CCI 0x{cci:08x}")
    o.set_notifications(NTFY_ALL)
    # the next command with the last one not acknowledged
    o.command(U.GET_CAPABILITY, ack=False)
    case.completed("XPORT.CONTROL.NO_ACK", o.command(U.GET_CONNECTOR_STATUS, 1), 19)
    # CONTROL one byte at a time: the command runs once, on the last byte
    o.ack(command=True)
    o.alert()
    control = struct.pack("<Q", U.GET_CONNECTOR_STATUS | (1 << 16))
    for i in range(7):
        o.write(U.CONTROL + i, control[i:i + 1])
        case.emu.run(0.002)
    cci = o.stable_cci()
    case.check(not cci & U.COMMAND_COMPLETED, "XPORT.CONTROL.BYTEWISE", f"ran before the last byte: 0x{cci:08x}")
    o.write(U.CONTROL + 7, control[7:])
    cci = o.wait_cci(U.COMMAND_COMPLETED)
    case.check((cci >> 8) & 0xFF == 19, "XPORT.CONTROL.BYTEWISE", f"CCI 0x{cci:08x}")
    o.ack(command=True)


def busy(case):
    # a command while a swap is under way: it completes, or Busy until
    # CANCEL (ucsi_run_command); never silence
    o = case.opm
    case.plug("src")
    case.status()
    o.command(U.SET_PDR, 1 | (5 << 7), ack=False)
    o.ack(command=True)
    o.control(U.GET_CONNECTOR_STATUS, 1)
    try:
        cci = o.wait_cci(U.COMMAND_COMPLETED | U.BUSY, timeout=0.1)
    except UcsiError as e:
        case.check(False, "XPORT.BUSY", str(e))
        return
    if cci & U.BUSY:
        r = o.command(U.CANCEL)
        case.check(r.cancelled, "XPORT.BUSY", f"CANCEL while Busy: {r}", "cancel")
    else:
        case.check((cci >> 8) & 0xFF == 19, "XPORT.BUSY", f"CCI 0x{cci:08x}")
        o.ack(command=True)
    case.emu.run(1.5)


def interrupt(case):
    o = case.opm
    case.check(not o.int_line() and o.reg16(U.STATUS) == 0, "XPORT.INT.IDLE",
               f"line {'low' if o.int_line() else 'high'}, status 0x{o.reg16(U.STATUS):04x} with nothing pending")
    o.control(U.GET_CAPABILITY)
    case.emu.run(0.005)
    case.check(o.int_line(), "XPORT.INT.LINE", "CPU_INTn high after a command completed")
    status = o.reg16(U.STATUS)
    case.check(status & 2, "XPORT.INT.STATUS", f"status 0x{status:04x}: no UCSI bit")
    case.check(o.reg16(U.UCSI_INTERRUPT) == 1, "XPORT.INT.REGISTER", "0x0102 without bit 0")
    case.check(o.reg16(U.UCSI_INTERRUPT) == 0, "XPORT.INT.REGISTER", "0x0102 not cleared by its read", "clear")
    case.check(not o.int_line() and o.reg16(U.STATUS) == 0, "XPORT.INT.RELEASE", "line or status still set")
    o.control(U.ACK_CC_CI, 2)
    case.emu.run(0.005)
    case.check(o.alert(), "XPORT.INT.ACK", "no interrupt for the ACK_CC_CI (Linux waits for it)")
    o.mask_alert(True)
    o.control(U.GET_CAPABILITY)
    case.emu.run(0.005)
    case.check(not o.int_line() and not o.alert(), "XPORT.INT.MASK", "masked, yet the interrupt came")
    o.mask_alert(False)
    o.ack(command=True)
    o.alert()


def cci_tear(case):
    # CCI read across its update: every read one value or the other, as a
    # 4-byte register of one transfer should be; the connector change
    # indicator (bits 1-7) is left out, an earlier scenario's unread change
    # rides on both
    o = case.opm
    control = struct.pack("<Q", U.GET_CONNECTOR_STATUS | (1 << 16))
    write = "write 69 05 08 " + " ".join(f"{b:02x}" for b in control)
    seen = set()
    for delay in range(0, 200, 5):
        case.emu.gdb.must("i2c1 " + write)
        case.emu.gdb.must(f"i2c1 delay_us {delay}")
        line = case.emu.i2c1("write_read 69 05 04 : 4")
        seen.add(int.from_bytes(bytes.fromhex(line.split("read: ")[1]), "little") & ~0xFE)
        o.wait_cci(U.COMMAND_COMPLETED)
        o.ack(command=True)
    bad = sorted(hex(v) for v in seen - {U.ACK_COMMAND, U.COMMAND_COMPLETED | (19 << 8)})
    case.check(not bad, "XPORT.CCI_TEAR", f"CCI read as {bad}: bytes of two values")


# --- notifications --------------------------------------------------------------

def ntfy_command(case):
    o = case.opm
    o.set_notifications(0)
    o.alert()
    o.command(U.GET_CAPABILITY, ack=False)
    case.emu.run(0.005)
    case.check(not o.alert(), "NTFY.COMMAND.DISABLED", "Command Completed notified with bit 0 off")
    o.ack(command=True)
    o.set_notifications(1 << U.NTFY["COMMAND_COMPLETED"])
    o.alert()
    o.control(U.GET_CAPABILITY)
    case.emu.run(0.005)
    case.check(o.alert(), "NTFY.COMMAND.ENABLED", "no notification for Command Completed")
    o.ack(command=True)


def ntfy_reset(case):
    # PPM_RESET turns every notification off: an attach goes unreported
    o = case.opm
    o.reset()
    o.alert()
    case.plug("src")
    case.check(not o.alert(), "NTFY.RESET", "a notification after PPM_RESET")
    cci = o.stable_cci()
    case.check(not cci & U.CONNECTOR_CHANGE, "NTFY.RESET", f"CCI 0x{cci:08x} after PPM_RESET", "cci")


# event: (what it needs first, what makes it, the change bit it must raise)
EVENTS = {
    "ATTACH_SNK": (None, lambda c: c.plug("src"), "CONNECT"),
    "ATTACH_SRC": (None, lambda c: c.plug("snk"), "CONNECT"),
    "DETACH": ("src", lambda c: (c.set("partner", "none"), c.emu.run(0.7)), "CONNECT"),
    "PR_SWAP": ("src", lambda c: (c.opm.command(U.SET_PDR, 1 | (5 << 7), ack=False), c.emu.run(1.5)),
                "POWER_DIRECTION"),
    "DR_SWAP": ("src", lambda c: (c.opm.command(U.SET_UOR, 1 | (5 << 7), ack=False), c.emu.run(0.5)), "PARTNER"),
    "PARTNER_PR_SWAP": ("src", lambda c: (c.set("send", "PR_Swap"), c.emu.run(1.5)), "POWER_DIRECTION"),
    "PARTNER_DR_SWAP": ("src", lambda c: (c.set("send", "DR_Swap"), c.emu.run(0.5)), "PARTNER"),
    "RENEGOTIATION": ("src", lambda c: (c.opm.command(U.SET_POWER_LEVEL, 1 | (20 << 20), ack=False),
                                        c.emu.run(0.5)), "NEGOTIATED_POWER_LEVEL"),
    "HARD_RESET": ("src", lambda c: (c.set("send", "Hard_Reset"), c.emu.run(1.5)), "PD_RESET"),
    "PARTNER_CAPS": ("src", lambda c: (c.set("pdos", "5000:3000,9000:2000,15000:1500"),
                                       c.set("send", "Source_Capabilities"), c.emu.run(0.5)), "PROVIDER_CAPS"),
    "RP_CHANGE": ("src-typec", lambda c: (c.set("rp", "1.5"), c.emu.run(0.5)), "POWER_OP_MODE"),
}


def ntfy_event(name):
    """Three runs: every notification on (the change field must have the
    event's bit), only the event's (it comes), none (nothing comes, CCI
    keeps quiet)."""
    first, make, bit = EVENTS[name]

    def run(case):
        o = case.opm
        for mode, mask in (("CHANGE", NTFY_ALL), ("ENABLED", 1 << U.NTFY[bit]), ("DISABLED", 0)):
            case.base()
            if first == "src":
                case.plug("src")
                case.status()
            elif first == "src-typec":
                case.plug("src", seconds=2.0, pd=0, rp="3.0")
                case.status()
            o.set_notifications(mask)
            o.alert()
            make(case)
            alert = o.alert()
            cci = o.stable_cci()
            if mode == "CHANGE":
                if case.check(alert and cci & U.CONNECTOR_CHANGE, f"NTFY.{name}.CHANGE",
                              f"no notification, CCI 0x{cci:08x}"):
                    st = o.connector_status(1)
                    case.check(st["change"] & change_bits(bit), f"NTFY.{name}.CHANGE",
                               f"change 0x{st['change']:04x} without {bit}")
            elif mode == "ENABLED":
                case.check(alert and cci & U.CONNECTOR_CHANGE, f"NTFY.{name}.ENABLED",
                           f"{bit} alone enabled: no notification, CCI 0x{cci:08x}")
            else:
                case.check(not alert, f"NTFY.{name}.DISABLED", "notified with every notification off")
                case.check(not cci & U.CONNECTOR_CHANGE, f"NTFY.{name}.DISABLED",
                           f"CCI 0x{cci:08x} with every notification off", "cci")
    return run


# --- Linux's ucsi driver, step by step ---------------------------------------------

def linux_steps(case, name, linux):
    """Every command the driver sent went through."""
    for st in linux.steps:
        case.check(not st.err, f"{name}.{st.name}", repr(st), st.err.split("(")[0] if st.err else None)
    linux.steps = []


def linux_partner(case, name, linux, provider):
    st = linux.status
    case.check(linux.partner and st.get("connected"), f"{name}.PARTNER", f"no partner: {st}")
    case.check(st.get("provider") == provider, f"{name}.PARTNER", f"provider {st.get('provider')}", "role")
    case.check(st.get("power_op_mode") == "PD", f"{name}.PARTNER", f"{st.get('power_op_mode')}", "opmode")
    case.check(st.get("partner_type") == ("UFP" if provider else "DFP"), f"{name}.PARTNER",
               f"partner {st.get('partner_type')}", "data_role")


def linux_init(case):
    linux = Linux(case.opm)
    case.check(linux.init() is None, "LINUX.INIT", "ucsi_init failed")
    linux_steps(case, "LINUX.INIT", linux)
    case.check(not linux.status.get("connected"), "LINUX.INIT.STATUS", f"{linux.status}")
    case.check(linux.con_cap & 0x3F04 == 0x3F04, "LINUX.INIT.PORT", f"connector capability 0x{linux.con_cap:08x}")
    case.check(len(linux.port_pdos["source"]) == SRC_PDOS and len(linux.port_pdos["sink"]) == SNK_PDOS,
               "LINUX.INIT.PDOS",
               f"the port's PDOs as Linux has them: {linux.port_pdos}")
    case.check(linux.port_altmodes == [(DP_SVID, DP_VDO)], "LINUX.INIT.ALTMODES",
               f"the port's modes as Linux has them: {linux.port_altmodes}")
    linux.unregister()


def linux_init_attached(case):
    case.plug("src")
    linux = Linux(case.opm)
    case.check(linux.init() is None, "LINUX.INIT_ATTACHED", "ucsi_init failed")
    linux.wait_events(3.0)
    linux_steps(case, "LINUX.INIT_ATTACHED", linux)
    linux_partner(case, "LINUX.INIT_ATTACHED", linux, provider=False)
    case.check([p >> 10 & 0x3FF for p in linux.partner_pdos["source"]] == [100, 180], "LINUX.INIT_ATTACHED.PDOS",
               f"the source's PDOs as Linux has them: {linux.partner_pdos}")
    linux.unregister()


def linux_attach(provider):
    name = "LINUX." + ("SOURCE" if provider else "SINK")

    def run(case):
        linux = Linux(case.opm)
        case.check(linux.init() is None, name, "ucsi_init failed")
        case.set("partner", "snk" if provider else "src")
        linux.wait_events(3.0)
        linux_steps(case, name, linux)
        linux_partner(case, name, linux, provider)
        role = "sink" if provider else "source"
        case.check(len(linux.partner_pdos[role]) >= 1, f"{name}.PDOS",
                   f"the partner's {role} PDOs as Linux has them: {linux.partner_pdos}")
        case.check(linux.cable == "C", f"{name}.CABLE", f"the cable as Linux has it: {linux.cable}")
        case.check((linux.con_cap >> 27) & 3 == 2, f"{name}.PD_REVISION",
                   f"partner PD revision {(linux.con_cap >> 27) & 3}")
        case.set("partner", "none")
        linux.wait_events(1.5)
        linux_steps(case, name, linux)
        case.check(not linux.partner and not linux.status.get("connected"), f"{name}.DETACH", f"{linux.status}")
        linux.unregister()
    return run


def linux_swaps(case):
    linux = Linux(case.opm)
    case.check(linux.init() is None, "LINUX.SWAPS", "ucsi_init failed")
    case.set("partner", "src")
    linux.wait_events(3.0)
    for kind, role, provider, partner in (("dr", "host", False, "UFP"), ("dr", "device", False, "DFP"),
                                          ("pr", "source", True, "DFP"), ("pr", "sink", False, "DFP")):
        check = f"LINUX.SWAPS.{kind.upper()}_{role.upper()}"
        err = (linux.dr_swap if kind == "dr" else linux.pr_swap)(role)
        case.check(err is None, check, f"{err}")
        linux.wait_events(0.5)
        st = linux.status
        case.check(st.get("provider") == provider and st.get("partner_type") == partner, check, f"{st}", "state")
    linux_steps(case, "LINUX.SWAPS", linux)
    linux.unregister()


def linux_recovery(case):
    # ucsi_role_cmd after a timeout: PPM_RESET, notifications, CONNECTOR_RESET;
    # the partner comes back and Linux hears it
    linux = Linux(case.opm)
    case.check(linux.init() is None, "LINUX.RECOVERY", "ucsi_init failed")
    case.set("partner", "src")
    linux.wait_events(3.0)
    linux.steps = []
    case.check(linux.reset_ppm() is None, "LINUX.RECOVERY", "PPM_RESET")
    linux.send(U.SET_NOTIFICATION_ENABLE | (linux.ntfy << 16))
    linux.send(U.CONNECTOR_RESET | (1 << 16))
    linux.wait_events(4.0)
    linux_steps(case, "LINUX.RECOVERY", linux)
    linux_partner(case, "LINUX.RECOVERY", linux, provider=False)
    # the driver reloaded: unregister, init with the partner there
    linux.unregister()
    linux = Linux(case.opm)
    case.check(linux.init() is None, "LINUX.RELOAD", "ucsi_init failed")
    linux.wait_events(4.0)
    linux_steps(case, "LINUX.RELOAD", linux)
    linux_partner(case, "LINUX.RELOAD", linux, provider=False)
    linux.unregister()


S = Scenario
SCENARIOS = {sc.name: sc for sc in [
    S("CMD.GET_CONNECTOR_CAPABILITY", get_connector_capability),
    S("CMD.SET_CCOM", set_ccom),
    S("CMD.GET_CURRENT_CAM", get_current_cam),
    S("CMD.GET_PDOS", get_partner_sink_pdos),
    S("CMD.GET_PDOS_AS_SOURCE", get_partner_source_pdos),
    S("PWR.SINK_LIMIT.ACCEPT", lower_sink_limit("accept")),
    S("PWR.SINK_LIMIT.REJECT", lower_sink_limit("reject")),
    S("PWR.SINK_LIMIT.TXNG", lower_sink_limit("txng")),
    S("PWR.SINK_REQUEST", sink_request_wait),
    S("ALT.MODES", alternate_modes),
    S("CAP.GET_CAPABILITY", capability),
    S("UNSUP", unsupported),
    S("XPORT.CONNECTOR", connector_number),
    S("XPORT.PARAMETERS", parameters),
    S("XPORT.MESSAGE_IN", message_in),
    S("XPORT.CONTROL", control_writes),
    S("XPORT.BUSY", busy),
    S("XPORT.INTERRUPT", interrupt),
    S("XPORT.CCI_TEAR", cci_tear),
    S("NTFY.COMMAND", ntfy_command),
    S("NTFY.RESET", ntfy_reset),
    S("LINUX.INIT", linux_init),
    S("LINUX.INIT_ATTACHED", linux_init_attached),
    S("LINUX.SINK", linux_attach(False)),
    S("LINUX.SOURCE", linux_attach(True)),
    S("LINUX.SWAPS", linux_swaps),
    S("LINUX.RECOVERY", linux_recovery),
] + [S(f"NTFY.{name}", ntfy_event(name), full=name not in ("ATTACH_SNK", "DETACH", "DR_SWAP", "PR_SWAP"))
     for name in EVENTS]}

# (scenario, check) -> what the firmware does instead; each entry is a line
# of docs/ucsi-compliance-gaps.md, kept in step
GAPS = {
    ("CAP.GET_CAPABILITY", "CAP.OPT.ALT_MODE_DETAILS"): "no Alternate Modes: the VIF's DisplayPort is missing",
    ("CAP.GET_CAPABILITY", "CAP.ALT_MODES"): "no Alternate Modes: the VIF's DisplayPort is missing",
    ("CMD.GET_CONNECTOR_CAPABILITY", "CMD.CONCAP.ALT_MODE"): "no Alternate Modes: the VIF's DisplayPort is missing",
    ("ALT.MODES", "ALT.CONNECTOR"): "no Alternate Modes: GET_ALTERNATE_MODES is Not Supported",
    ("ALT.MODES", "ALT.PARTNER"): "no Alternate Modes: GET_ALTERNATE_MODES is Not Supported",
    ("ALT.MODES", "ALT.CAM_SUPPORTED"): "no Alternate Modes: GET_CAM_SUPPORTED is Not Supported",
    ("ALT.MODES", "ALT.CURRENT_CAM"): "no Alternate Modes: never in DisplayPort with a DisplayPort monitor",
    ("XPORT.CONNECTOR", "XPORT.CONNECTOR.GET_ALTERNATE_MODES"): "Not Supported, as ALT.CONNECTOR",
    ("XPORT.CONNECTOR", "XPORT.CONNECTOR.GET_CAM_SUPPORTED"): "Not Supported, as ALT.CAM_SUPPORTED",
    ("LINUX.INIT", "LINUX.INIT.ALTMODES"): "no Alternate Modes: Linux registers no DisplayPort",
    ("XPORT.MESSAGE_IN", "XPORT.MESSAGE_IN.GET_PDOS.SOURCE"): "no PPS: the VIF's source and sink APDOs are missing",
    ("XPORT.MESSAGE_IN", "XPORT.MESSAGE_IN.GET_PDOS.SINK"): "no PPS: the VIF's source and sink APDOs are missing",
    ("LINUX.INIT", "LINUX.INIT.PDOS"): "no PPS: the VIF's source and sink APDOs are missing",
    ("PWR.SINK_LIMIT.REJECT", "PWR.SINK_LIMIT.REJECT"): "the charger keeps the contract's current until a new one",
    ("PWR.SINK_LIMIT.TXNG", "PWR.SINK_LIMIT.TXNG"): "the charger keeps the contract's current until a new one",
    ("PWR.SINK_REQUEST", "PWR.SINK_REQUEST.WAIT"): "Sink Caps set again restart the Request at once",
}


@build
class UcsiCtsTest(UcsiCase):
    SCENARIOS = SCENARIOS
    GAPS = GAPS


if __name__ == "__main__":
    unittest.main()
