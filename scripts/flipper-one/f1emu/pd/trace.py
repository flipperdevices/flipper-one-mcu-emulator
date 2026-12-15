"""The wire trace (M33MU_PD_TRACE, rp2350_trace.c): Frame decodes a frame,
Trace reads the events."""

import json

from .messages import CONTROL, DATA, EXTENDED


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
