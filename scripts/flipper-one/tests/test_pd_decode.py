"""f1emu.pd without the emulator: data object decoders, the VIF reader and
the common checks over hand-made traces.

    python3 -m unittest discover -s scripts/flipper-one/tests -p test_pd_decode.py -v
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import pd  # noqa: E402


def frame(t, sender, name, msg_id=0, objs=(), source=None, dfp=None, rev=pd.REV3, sop="SOP", gap=0):
    """A frame event as the trace writes it. The UUT is a source DFP unless
    source/dfp say otherwise; the tester is the other end."""
    uut = sender == "uut"
    source = uut if source is None else source
    dfp = uut if dfp is None else dfp
    h = pd.header(name, msg_id, len(objs), rev, power_source=source, data_dfp=dfp)
    raw = h.to_bytes(2, "little") + b"".join(o.to_bytes(4, "little") for o in objs)
    return pd.Frame({"t": t, "end": t + 100 + 40 * len(raw), "ev": "frame", "from": sender, "sop": sop,
                     "hex": raw.hex(), "crc_ok": True, "overlap": False})


class Wire:
    """Builds a trace: every message gets the receiver's GoodCRC 60 us later."""

    def __init__(self):
        self.t = 1000
        self.ev = []

    def send(self, sender, name, msg_id, objs=(), crc_delay=60, **kw):
        f = frame(self.t, sender, name, msg_id, objs, **kw)
        self.ev.append(f)
        other = "partner" if sender == "uut" else "uut"
        g = frame(f.end + crc_delay, other, "GoodCRC", msg_id,
                  source=f.power_role != 1, dfp=f.data_role != 1)
        self.ev.append(g)
        self.t = g.end + 1000
        return f


def source_bring_up(caps=None, accept_id=1):
    """BU.1 as a clean UUT source would do it."""
    w = Wire()
    w.send("uut", "Source_Capabilities", 0, caps or pd.Vif().src_caps)
    w.send("partner", "Request", 0, [pd.rdo_fixed(1, 100, no_suspend=True)])
    w.send("uut", "Accept", accept_id)
    w.send("uut", "PS_RDY", accept_id + 1)
    return w


class DecodeTest(unittest.TestCase):
    def test_fixed_source_pdo(self):
        p = pd.pdo(0x2601912C)
        self.assertEqual((p["kind"], p["mv"], p["ma"]), ("fixed", 5000, 3000))
        self.assertTrue(p["drp"] and p["usb_comms"] and p["drd"])
        self.assertFalse(p["unconstrained"] or p["usb_suspend"])

    def test_built_pdos_decode_back(self):
        p = pd.pdo(pd.fixed_src_pdo(9000, 2220))
        self.assertEqual((p["mv"], p["ma"], p["drp"]), (9000, 2220, False))
        a = pd.pdo(pd.pps_apdo(5000, 11000, 2200))
        self.assertEqual((a["kind"], a["min_mv"], a["max_mv"], a["ma"]), ("pps", 5000, 11000, 2200))

    def test_rdo(self):
        r = pd.rdo(pd.rdo_fixed(2, 1500, 2000, no_suspend=True), pd.fixed_src_pdo(9000, 2220))
        self.assertEqual((r["pos"], r["op_ma"], r["max_ma"], r["no_suspend"]), (2, 1500, 2000, True))

    def test_header_round_trip(self):
        f = frame(0, "uut", "Request", 5, [0])
        self.assertEqual((f.name, f.msg_id, f.ndo, f.rev, f.power_role, f.data_role), ("Request", 5, 1, 2, 1, 1))


class VifTest(unittest.TestCase):
    def test_reads_the_ports_vif(self):
        v = pd.Vif()
        self.assertTrue(v.drp)
        self.assertEqual([pd.pdo(w)["kind"] for w in v.src_pdos], ["fixed", "fixed", "pps"])
        self.assertEqual(len(v.snk_pdos), 6)
        self.assertEqual(pd.pdo(v.src_pdos[1])["ma"], 2200)


class CheckerTest(unittest.TestCase):
    def check(self, w, role="source", **kw):
        return [f.check for f in pd.Checker(pd.Vif(), role, **kw).run(w.ev)]

    def test_a_clean_source_bring_up_passes(self):
        self.assertEqual(self.check(source_bring_up()), [])

    def test_flags_beyond_the_first_pdo(self):
        caps = pd.Vif().src_caps
        caps[1] |= 1 << 29
        self.assertIn("COMMON.CHECK.PD.7#5", self.check(source_bring_up(caps)))

    def test_a_skipped_message_id(self):
        self.assertTrue(any(c.startswith("COMMON.CHECK.PD.2") for c in self.check(source_bring_up(accept_id=2))))

    def test_message_ids_start_over_after_a_pr_swap(self):
        """PE_SRC_Startup and PE_SNK_Startup reset the protocol layer."""
        def to_sink(req_id):
            w = source_bring_up()
            w.send("partner", "PR_Swap", 1)
            w.send("uut", "Accept", 3)
            w.send("uut", "PS_RDY", 4, source=False)
            w.send("partner", "PS_RDY", 2, source=True)
            w.send("partner", "Source_Capabilities", 0, [pd.fixed_src_pdo(5000, 500)], source=True)
            w.send("uut", "Request", req_id, [pd.rdo_fixed(1, 500, usb_comms=True, no_suspend=True)], source=False)
            return w
        ids = "COMMON.CHECK.PD.2#1"
        self.assertNotIn(ids, self.check(to_sink(0)))
        self.assertIn(ids, self.check(to_sink(5)))

        def to_source(caps_id):
            w = Wire()
            w.send("partner", "Source_Capabilities", 0, [pd.fixed_src_pdo(5000, 500)], source=True, dfp=True)
            w.send("uut", "Request", 0, [pd.rdo_fixed(1, 500, usb_comms=True, no_suspend=True)], source=False, dfp=False)
            w.send("partner", "PR_Swap", 1, source=True, dfp=True)
            w.send("uut", "Accept", 1, source=False, dfp=False)
            w.send("partner", "PS_RDY", 2, source=False, dfp=True)
            w.send("uut", "PS_RDY", 2, source=True, dfp=False)
            w.send("uut", "Source_Capabilities", caps_id, pd.Vif().src_caps, source=True, dfp=False)
            return w
        self.assertNotIn(ids, self.check(to_source(0), role="sink"))
        self.assertIn(ids, self.check(to_source(3), role="sink"))

    def test_a_late_goodcrc(self):
        w = Wire()
        w.send("uut", "Source_Capabilities", 0, pd.Vif().src_caps)
        w.send("partner", "Request", 0, [pd.rdo_fixed(1, 100)], crc_delay=pd.T["tTransmit"] + 50)
        self.assertIn("COMMON.CHECK.PD.3#1", self.check(w))

    def test_a_uut_hard_reset(self):
        w = source_bring_up()
        w.ev.append(pd.Frame({"t": w.t, "end": w.t + 200, "ev": "frame", "from": "uut", "sop": "HARD_RESET",
                              "hex": "", "crc_ok": True, "overlap": False}))
        self.assertIn("COMMON.CHECK.PD.5#2", self.check(w))
        self.assertEqual(self.check(w, allow=("COMMON.CHECK.PD.5",)), [])

    def test_a_clean_sink_request_passes(self):
        w = Wire()
        w.send("partner", "Source_Capabilities", 0, [pd.fixed_src_pdo(5000, 500, drp=True, unconstrained=True)],
               source=True, dfp=True)
        w.send("uut", "Request", 0, [pd.rdo_fixed(1, 500, usb_comms=True, no_suspend=True)], source=False, dfp=False)
        self.assertEqual(self.check(w, role="sink"), [])

    def test_one_failure_per_cause(self):
        w = source_bring_up(accept_id=2)  # Accept with a skipped MessageID
        fails = pd.Checker(pd.Vif(), "source").run(w.ev)
        self.assertIn("COMMON.CHECK.PD.2#1:msg_id", [f.key for f in fails])


class AllowsTest(unittest.TestCase):
    """A known gap covers its check and, where the check has causes, only
    the cause it names."""

    def test_a_gap_with_a_cause(self):
        role = pd.Failure("COMMON.CHECK.PD.2#1", 0, "", "data_role")
        msg_id = pd.Failure("COMMON.CHECK.PD.2#1", 0, "", "msg_id")
        self.assertTrue(pd.allows("COMMON.CHECK.PD.2#1:data_role", role))
        self.assertFalse(pd.allows("COMMON.CHECK.PD.2#1:data_role", msg_id))
        self.assertFalse(pd.allows("COMMON.CHECK.PD.2#1", msg_id))

    def test_a_check_without_causes(self):
        hr = pd.Failure("COMMON.CHECK.PD.5#2", 0, "")
        self.assertTrue(pd.allows("COMMON.CHECK.PD.5#2", hr))
        self.assertTrue(pd.allows("COMMON.CHECK.PD.5", hr))
        self.assertFalse(pd.allows("COMMON.CHECK.PD.5#1", hr))
        self.assertFalse(pd.allows("COMMON.CHECK.PD.5#2:x", hr))


class ContractTest(unittest.TestCase):
    """Tester._contract: one Request, the other side's Accept and PS_RDY,
    each taken."""

    @staticmethod
    def sink_bring_up(upto=None):
        w = Wire()
        steps = [("partner", "Source_Capabilities", [pd.fixed_src_pdo(5000, 500)]),
                 ("uut", "Request", [pd.rdo_fixed(1, 500)]), ("partner", "Accept", []), ("partner", "PS_RDY", [])]
        for i, (sender, name, objs) in enumerate(steps[:upto]):
            w.send(sender, name, i // 2, objs, source=sender == "partner", dfp=sender == "partner")
        return w

    def contract(self, w):
        return pd.Tester._contract(w.ev)

    def test_a_whole_exchange_is_one(self):
        self.assertTrue(self.contract(self.sink_bring_up()))

    def test_cut_after_the_request(self):
        self.assertFalse(self.contract(self.sink_bring_up(upto=2)))

    def test_an_accept_of_another_exchange(self):
        w = Wire()
        w.send("partner", "PR_Swap", 0, source=True, dfp=True)
        w.send("uut", "Accept", 0, source=False, dfp=False)
        w.send("partner", "PS_RDY", 1, source=True, dfp=True)
        w.send("uut", "PS_RDY", 1, source=False, dfp=False)
        self.assertFalse(self.contract(w))

    def test_a_reset_between_accept_and_ps_rdy(self):
        for reset in ("Soft_Reset", "HARD_RESET"):
            w = self.sink_bring_up(upto=3)
            if reset == "Soft_Reset":
                w.send("partner", "Soft_Reset", 0, source=True, dfp=True)
            else:
                w.ev.append(pd.Frame({"t": w.t, "end": w.t + 200, "ev": "frame", "from": "partner",
                                      "sop": "HARD_RESET", "hex": "", "crc_ok": True, "overlap": False}))
                w.t += 1000
            w.send("partner", "PS_RDY", 2, source=True, dfp=True)
            self.assertFalse(self.contract(w), reset)

    def test_a_ps_rdy_not_taken(self):
        w = self.sink_bring_up()
        w.ev.pop()  # the UUT's GoodCRC to PS_RDY
        self.assertFalse(self.contract(w))

    def test_accept_and_ps_rdy_from_the_requester(self):
        w = self.sink_bring_up(upto=2)
        w.send("uut", "Accept", 1, source=False, dfp=False)
        w.send("uut", "PS_RDY", 2, source=False, dfp=False)
        self.assertFalse(self.contract(w))

    def test_a_reject_then_a_new_request(self):
        w = self.sink_bring_up(upto=2)
        w.send("partner", "Reject", 1, source=True, dfp=True)
        w.send("partner", "PS_RDY", 2, source=True, dfp=True)
        self.assertFalse(self.contract(w))
        w.send("uut", "Request", 1, [pd.rdo_fixed(1, 100)], source=False, dfp=False)
        w.send("partner", "Accept", 3, source=True, dfp=True)
        w.send("partner", "PS_RDY", 4, source=True, dfp=True)
        self.assertTrue(self.contract(w))


if __name__ == "__main__":
    unittest.main()
