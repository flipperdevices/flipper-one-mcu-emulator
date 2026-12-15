"""The port's Vendor Info File (tests/flipper-one.vif.xml)."""

import os
import xml.etree.ElementTree as ET

from .messages import fixed_src_pdo


VIF_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "tests",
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
