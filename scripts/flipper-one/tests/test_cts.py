"""USB PD compliance (USB PD CTS Q4 2026) against the target port's VIF,
tests/flipper-one.vif.xml. See docs/pd-compliance.md.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_cts.py -v
    F1EMU_CTS=full ...    # the full set, not only the core one

The tests describe the target device, not the firmware as it is. Where the
firmware falls short, GAPS names the check and why: the CTS test lets that
check pass, and a test_gap_* test of its own fails as expected until the
firmware is fixed (then it succeeds unexpectedly: drop the scenario from GAPS).

Each scenario (a bring-up and what follows) runs once per class; its
failures, procedure and common checks (f1emu.pd.Checker), are kept by name.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402
from f1emu import pd  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
FULL = os.environ.get("F1EMU_CTS") == "full"
# scenarios of the full set only (the core is the rest)
FULL_SET = {"SRC.1", "SRC.7", "SRC.8", "SRC.12", "SNK.1", "SNK.2", "SNK.10", "SNK.11"}

# (scenario or tuple of scenarios, check[:cause]) -> what the firmware does
# instead; each entry is a line of docs/pd-compliance-gaps.md, kept in step.
# A scenario with @rev2 is a gap of the revision 2.0 condition only.
GAPS = {
    (
        ("BU.1", "ALL.1/snk", "ALL.1/snk@rev2", "ALL.1/src", "ALL.1/src@rev2", "ALL.2/src", "ALL.2/src@rev2",
         "ALL.3/src", "ALL.3/src@rev2", "ALL.4/src", "ALL.4/src@rev2", "ALL.5/src", "ALL.5/src@rev2",
         "ALL3.1/src", "ALL3.2/src", "ALL3.3/src", "ALL3.4/src", "ALL3.5/src", "ALL3.6/src", "ALL3.7/src",
         "ALL3.8/src", "PHY.PORT.1/src", "PORT3.1/src", "PORT3.2/src", "PORT3.3/src", "PORT3.4/src",
         "PORT3.5/src", "PORT3.6/src", "PS.SNK.2", "PS.SNK.2@rev2", "PS.SRC.2", "PS.SRC.2@rev2", "PS.SRC.5",
         "PS.SRC.5@rev2", "SNK.13", "SNK.13@rev2", "SNK.2", "SNK.2@rev2", "SRC.1", "SRC.10", "SRC.10@rev2",
         "SRC.11", "SRC.11@rev2", "SRC.12", "SRC.12@rev2", "SRC.13", "SRC.13@rev2", "SRC.1@rev2", "SRC.2",
         "SRC.2@rev2", "SRC.3", "SRC.3@rev2", "SRC.4", "SRC.4@rev2", "SRC.5", "SRC.5@rev2", "SRC.7",
         "SRC.7@rev2", "SRC.8", "SRC.8@rev2", "SRC.9", "SRC.9@rev2", "SRC3.1", "SRC3.10", "SRC3.12", "SRC3.14",
         "SRC3.15", "SRC3.2", "SRC3.3", "SRC3.4", "SRC3.5", "SRC3.6", "SRC3.7", "SRC3.8", "SRC3.9",
         "VDM.SRC.1", "VDM.SRC.1@rev2", "VDM.SRC.2", "VDM.SRC.2@rev2", "VDM.SRC.3", "VDM.SRC.3@rev2"),
        "COMMON.CHECK.PD.7#5",
    ):
        "pd.c sets Dual-Role Power, USB Communications and Dual-Role Data in every source PDO, "
        "not only the first",
    (
        ("BU.1", "ALL.1/snk", "ALL.1/snk@rev2", "ALL.1/src", "ALL.1/src@rev2", "ALL.2/src", "ALL.2/src@rev2",
         "ALL.3/src", "ALL.3/src@rev2", "ALL.4/src", "ALL.4/src@rev2", "ALL.5/src", "ALL.5/src@rev2",
         "ALL3.1/src", "ALL3.2/src", "ALL3.3/src", "ALL3.4/src", "ALL3.5/src", "ALL3.6/src", "ALL3.7/src",
         "ALL3.8/src", "PHY.PORT.1/src", "PORT3.1/src", "PORT3.2/src", "PORT3.3/src", "PORT3.4/src",
         "PORT3.5/src", "PORT3.6/src", "PS.SNK.2", "PS.SNK.2@rev2", "PS.SRC.2", "PS.SRC.2@rev2", "PS.SRC.5",
         "PS.SRC.5@rev2", "SNK.13", "SNK.13@rev2", "SNK.2", "SNK.2@rev2", "SRC.1", "SRC.10", "SRC.10@rev2",
         "SRC.11", "SRC.11@rev2", "SRC.12", "SRC.12@rev2", "SRC.13", "SRC.13@rev2", "SRC.1@rev2", "SRC.2",
         "SRC.2@rev2", "SRC.3", "SRC.3@rev2", "SRC.4", "SRC.4@rev2", "SRC.5", "SRC.5@rev2", "SRC.7",
         "SRC.7@rev2", "SRC.8", "SRC.8@rev2", "SRC.9", "SRC.9@rev2", "SRC3.1", "SRC3.10", "SRC3.12", "SRC3.14",
         "SRC3.15", "SRC3.2", "SRC3.3", "SRC3.4", "SRC3.5", "SRC3.6", "SRC3.7", "SRC3.8", "SRC3.9",
         "VDM.SRC.1", "VDM.SRC.1@rev2", "VDM.SRC.2", "VDM.SRC.2@rev2", "VDM.SRC.3", "VDM.SRC.3@rev2"),
        "COMMON.CHECK.PD.7#7",
    ):
        "pd.c advertises 5, 9 and 12 V at 3 A (PDP 36 W, no 15 V), not the VIF's 20 W "
        "(5 V 3 A, 9 V 2.22 A, PPS 5-11 V 2.2 A)",
    ("BU.1", "VIF.SrcPDOs"):
        "the source PDOs are not the VIF's (see COMMON.CHECK.PD.7#7)",
    (
        ("SRC.4", "SRC.1", "SRC.1@rev2"),
        "COMMON.PROC.PD.18",
    ):
        "the source PDOs are not the VIF's, so the full capability procedure is due (the tester lacks it too)",
    ("SRC.4", "TEST.PD.PROT.SRC.4#2"):
        "pe_src_handle_request (ucsi_ppm_pe.c) does not check the requested current against the PDO: "
        "a Request for 200 % gets Accept",
    ("SRC.2", "TEST.PD.PROT.SRC.2#2"):
        "Source_Capabilities sent in answer to Get_Source_Cap start no SenderResponseTimer: no Request, "
        "no Hard Reset",
    ("SRC3.2", "TEST.PD.PROT.SRC3.2#2"):
        "SrcSendCapabilities starts no SenderResponseTimer once the capabilities are acknowledged: it "
        "advertises again every 150 ms instead of a Hard Reset",
    (
        ("ALL.2/src", "ALL.1/snk", "ALL.1/snk@rev2", "ALL.1/src", "ALL.1/src@rev2", "ALL.2/snk",
         "ALL.2/snk@rev2", "ALL.2/src@rev2", "ALL.3/snk", "ALL.3/snk@rev2", "ALL.3/src", "ALL.3/src@rev2",
         "ALL.4/snk", "ALL.4/snk@rev2", "ALL.4/src", "ALL.4/src@rev2", "PHY.PORT.1/snk", "PHY.PORT.1/src",
         "SNK.1", "SNK.1@rev2", "SNK.8", "SNK.8@rev2", "SNK.9", "SNK.9@rev2", "SNK3.4", "SRC.12",
         "SRC.12@rev2"),
        "COMMON.CHECK.PD.12#1:count",
    ):
        "pd.c sink PDOs: 5, 9, 12 and 15 V at 3 A, flags in every PDO, above Snk_SPR_Maximum_PDP, "
        "not the VIF's six",
    (
        ("ALL.2/src", "ALL.1/snk", "ALL.1/snk@rev2", "ALL.1/src", "ALL.1/src@rev2", "ALL.2/snk",
         "ALL.2/snk@rev2", "ALL.2/src@rev2", "ALL.3/snk", "ALL.3/snk@rev2", "ALL.3/src", "ALL.3/src@rev2",
         "ALL.4/snk", "ALL.4/snk@rev2", "ALL.4/src", "ALL.4/src@rev2", "PHY.PORT.1/snk", "PHY.PORT.1/src",
         "SNK.1", "SNK.1@rev2", "SNK.8", "SNK.8@rev2", "SNK.9", "SNK.9@rev2", "SNK3.4", "SRC.12",
         "SRC.12@rev2"),
        "COMMON.CHECK.PD.12#1:power",
    ):
        "pd.c sink PDOs: 5, 9, 12 and 15 V at 3 A, flags in every PDO, above Snk_SPR_Maximum_PDP, "
        "not the VIF's six",
    (
        ("ALL.2/src", "ALL.1/snk", "ALL.1/snk@rev2", "ALL.1/src", "ALL.1/src@rev2", "ALL.2/snk",
         "ALL.2/snk@rev2", "ALL.2/src@rev2", "ALL.3/snk", "ALL.3/snk@rev2", "ALL.3/src", "ALL.3/src@rev2",
         "ALL.4/snk", "ALL.4/snk@rev2", "ALL.4/src", "ALL.4/src@rev2", "PHY.PORT.1/snk", "PHY.PORT.1/src",
         "SNK.1", "SNK.1@rev2", "SNK.8", "SNK.8@rev2", "SNK.9", "SNK.9@rev2", "SNK3.4", "SRC.12",
         "SRC.12@rev2"),
        "COMMON.CHECK.PD.12#1:reserved",
    ):
        "pd.c sink PDOs: 5, 9, 12 and 15 V at 3 A, flags in every PDO, above Snk_SPR_Maximum_PDP, "
        "not the VIF's six",
    (
        ("ALL3.1/src", "ALL3.1/snk"),
        "COMMON.CHECK.PD.10#1:data_size",
    ):
        "Status carries the 6-byte data block of PD R3.0 (SDB_LEN_R30), R3.1 has 7 (Power State Change)",
    ("SRC.6", "TEST.PD.PROT.SRC.6#2"):
        "Get_Sink_Cap in place of the Request is answered (Sink_Capabilities), no Soft_Reset",
    ("SRC.10", "TEST.PD.PROT.SRC.10#3"):
        "PSSourceOnTimer out in a PR_Swap: Hard Reset, not Error Recovery",
    (
        ("SRC.10", "SRC.10@rev2"),
        "COMMON.CHECK.PD.2#1:data_role",
    ):
        "a Hard Reset keeps the data role (pe_restart_after_hard_reset): a sink after PR_Swap stays DFP",
    ("SRC.11", "TEST.PD.PROT.SRC.11#1"):
        "an unexpected Accept in Ready is ignored, no Soft_Reset",
    ("SRC.13", "TEST.PD.PROT.SRC.13#3"):
        "PS_RDY of a PR_Swap not acknowledged: no Error Recovery, a Hard Reset after PSSourceOnTimer",
    (
        ("ALL.1/src", "ALL.1/snk", "ALL.1/snk@rev2"),
        "TEST.PD.PROT.ALL.1#10",
    ):
        "a GoodCRC with the wrong MessageID counts as delivered: the FUSB302 model raises I_TXSENT for any "
        "GoodCRC (the chip is not measured) and the firmware does not check it",
    (
        ("ALL.1/src", "ALL.1/snk", "ALL.1/snk@rev2"),
        "TEST.PD.PROT.ALL.1#12",
    ):
        "a message that comes in while ours waits for its GoodCRC is answered; the AMS cut short brings no "
        "Soft_Reset",
    ("ALL.4/src", "TEST.PD.PROT.ALL.4#5"):
        "a Hard Reset as the source sends capabilities at once (pe_restart_after_hard_reset): VBUS does not go "
        "through vSafe0V",
    ("SNK.8", "TEST.PD.PROT.SNK.8#2"):
        "Get_Sink_Cap in place of the Accept is answered (Sink_Capabilities), no Soft_Reset",
    ("SNK.9", "TEST.PD.PROT.SNK.9#2"):
        "Get_Sink_Cap during the power transition is answered; the Hard Reset comes only with PSTransitionTimer",
    ("SNK.12", "TEST.PD.PROT.SNK.12#2"):
        "PSSourceOffTimer out in a PR_Swap: Hard Reset, not Error Recovery",
    ("SNK.13", "TEST.PD.PROT.SNK.13#6"):
        "as SRC.2: Source_Capabilities to Get_Source_Cap start no SenderResponseTimer",
    (
        ("ALL.2/src@rev2", "ALL.2/snk@rev2"),
        "TEST.PD.PROT.ALL.2#5",
    ):
        "nRetryCount is 2 at any revision (UCSI_PPM_TC_PD_RETRIES, N_RETRIES in CONTROL3): revision 2.0 wants 3",
    (
        ("ALL.2/src@rev2", "ALL.2/snk@rev2"),
        "TEST.PD.PROT.ALL.2#15",
    ):
        "nRetryCount is 2 at any revision, as ALL.2#5",
    (
        ("ALL.2/src@rev2", "ALL.2/snk@rev2"),
        "TEST.PD.PROT.ALL.2#18",
    ):
        "nRetryCount is 2 at any revision, as ALL.2#5 (the Soft_Reset)",
    (
        ("ALL.4/src@rev2", "PS.SRC.5@rev2"),
        "COMMON.CHECK.PD.2#1:rev",
    ):
        "after a Hard Reset the first Source_Capabilities keep revision 2.0, not the port's own highest",
    ("SRC.8", "TEST.PD.PROT.SRC.8#1"):
        "VCONN_Swap always gets Reject: VCONN_Swap is not implemented, the port never sources VCONN",
    ("SNK.11", "TEST.PD.PROT.SNK.11#2"):
        "VCONN_Swap always gets Reject, as SRC.8#1",
    (
        ("SRC3.3", "PORT3.1/src", "PORT3.2/src", "PORT3.3/src", "PORT3.4/src", "SNK3.1"),
        "COMMON.CHECK.PD.3#1",
    ):
        "the chip does not acknowledge Get_Source_Cap_Extended (FUSB302 model item 1): the firmware's own GoodCRC "
        "comes ~460 us after it, tTransmit is 195 us",
    (
        ("SRC3.3", "PORT3.1/src", "PORT3.2/src", "PORT3.3/src", "PORT3.4/src", "SNK3.1"),
        "COMMON.CHECK.PD.10#1:data_size",
    ):
        "Source_Capabilities_Extended has 24 bytes (SCEDB_LEN_R30), revision 3.1 has 25 (EPR Source PDP)",
    (
        ("SRC3.3", "PORT3.1/src", "PORT3.2/src", "PORT3.3/src", "PORT3.4/src", "SNK3.1"),
        "COMMON.CHECK.PD.11#1:spr_pdp",
    ):
        "SCEDB SPR Source PDP 36 W (the pd.c PDOs), the VIF says 20 W",
    ("SRC3.4", "TEST.PD.PROT.SRC3.4#1"):
        "Alert gets Not_Supported though the port offers a PPS APDO (Alert is required with PPS)",
    ("SRC3.5", "TEST.PD.PROT.SRC3.5#2"):
        "Alert gets Not_Supported, as SRC3.4#1",
    ("SNK3.2", "TEST.PD.PROT.SNK3.2#1"):
        "Alert gets Not_Supported though the sink asks for PPS (Alert is required with PPS)",
    ("SNK3.3", "TEST.PD.PROT.SNK3.3#1"):
        "Alert gets Not_Supported, as SNK3.2#1",
    ("SRC3.14", "TEST.PD.PROT.SRC3.14#2"):
        "Get_Source_Info gets Not_Supported; a port whose PDOs change (Has_Invariant_PDOs NO) must send Source_Info",
    ("SRC3.14", "TEST.PD.PROT.SRC3.14#3"):
        "Get_Source_Info gets Not_Supported, as SRC3.14#2",
    ("SRC3.14", "TEST.PD.PROT.SRC3.14#5"):
        "Get_Source_Info gets Not_Supported, as SRC3.14#2",
    (
        ("ALL3.2/src", "ALL3.2/snk"),
        "TEST.PD.PROT.ALL3.2#2",
    ):
        "Get_Manufacturer_Info gets Not_Supported; the VIF has Manufacturer_Info_Supported_Port",
    (
        ("ALL3.8/src", "ALL3.8/snk"),
        "TEST.PD.PROT.ALL3.8#1",
    ):
        "Get_Revision gets Not_Supported; revision 3.1 requires Revision",
    (
        ("PORT3.1/src", "PORT3.1/snk"),
        "TEST.PD.PROT.PORT3.1#3",
    ):
        "Get_Battery_Status gets Not_Supported though there is a battery (VIF 1 fixed, SCEDB says 1)",
    (
        ("PORT3.2/src", "PORT3.2/snk"),
        "TEST.PD.PROT.PORT3.2#3",
    ):
        "Get_Battery_Status gets Not_Supported, as PORT3.1#3",
    (
        ("PORT3.3/src", "PORT3.3/snk"),
        "TEST.PD.PROT.PORT3.3#2",
    ):
        "Get_Battery_Cap gets Not_Supported though there is a battery",
    ("PORT3.1/snk", "TEST.PD.PROT.PORT3.1#1"):
        "Get_Sink_Cap_Extended gets Not_Supported; a port that can sink must send Sink_Capabilities_Extended",
    ("PORT3.2/snk", "TEST.PD.PROT.PORT3.2#1"):
        "Get_Sink_Cap_Extended gets Not_Supported, as PORT3.1#1",
    ("PORT3.3/snk", "TEST.PD.PROT.PORT3.3#1"):
        "Get_Sink_Cap_Extended gets Not_Supported, as PORT3.1#1",
    ("PORT3.4/snk", "TEST.PD.PROT.PORT3.4#1"):
        "Get_Sink_Cap_Extended gets Not_Supported, as PORT3.1#1",
    ("SRC3.7", "COMMON.PROC.BU.4"):
        "no PPS APDO in Source_Capabilities (pd.c: fixed 5, 9, 12 V), the VIF has PPS 5-11 V: the PPS tests "
        "SRC3.7-3.10 stop at the bring-up",
    ("SRC3.8", "COMMON.PROC.BU.4"):
        "no PPS APDO offered, as SRC3.7",
    ("SRC3.9", "COMMON.PROC.BU.4"):
        "no PPS APDO offered, as SRC3.7",
    ("SRC3.10", "COMMON.PROC.BU.4"):
        "no PPS APDO offered, as SRC3.7",
    (
        ("ALL3.5/src", "ALL3.5/snk"),
        "TEST.PD.PROT.ALL3.5#2",
    ):
        "a chunk of a long extended message gets Not_Supported ~2 ms after it, not after the "
        "ChunkingNotSupportedTimer (tChunkingNotSupported, 40-50 ms)",
    (
        ("ALL3.6/src", "ALL3.6/snk"),
        "TEST.PD.PROT.ALL3.6#2",
    ):
        "Not_Supported to a chunk at once, as ALL3.5#2",
    ("VDM.SRC.1", "TEST.PD.VDM.SRC.1#2"):
        "Discover Identity gets a NAK (every structured VDM does); Responds_To_Discov_SOP_DFP is YES",
    ("VDM.SRC.1", "TEST.PD.VDM.SRC.1#4"):
        "Attention gets a NAK; nothing answers Attention",
    ("VDM.SNK.1", "TEST.PD.VDM.SNK.1#1"):
        "Discover Identity gets a NAK; Responds_To_Discov_SOP_UFP is YES",
    ("VDM.SNK.1", "TEST.PD.VDM.SNK.1#7"):
        "Attention gets a NAK, as VDM.SRC.1#4",
    ("VDM.SNK.7@rev2", "TEST.PD.VDM.SNK.7#1"):
        "an unstructured VDM gets Reject at revision 2.0, where it is ignored",
    ("PS.SRC.5", "TEST.PD.PS.SRC.5#2"):
        "a Hard Reset as the source keeps VBUS on (pe_restart_after_hard_reset sends capabilities again): no vSafe0V, no tSrcRecover",
    ("PS.SRC.5", "TEST.PD.PS.SRC.5#8"):
        "VBUS stays at the contract's voltage after a Hard Reset, as PS.SRC.5#2",
    ("PS.SRC.5", "TEST.PD.PS.SRC.5#9"):
        "no vSafe0V after a Hard Reset, as PS.SRC.5#2",
    ("PS.SRC.5@rev2", "TEST.PD.PS.SRC.5#2"):
        "no VBUS cycle on Hard Reset, as at revision 3",
    ("PS.SRC.5@rev2", "TEST.PD.PS.SRC.5#8"):
        "no VBUS cycle on Hard Reset, as at revision 3",
    ("PS.SRC.5@rev2", "TEST.PD.PS.SRC.5#9"):
        "no VBUS cycle on Hard Reset, as at revision 3",
    ("PS.SRC.2", "TEST.PD.PS.SRC.2#20"):
        "the PDOs are not the VIF's and Get_Source_Info gets Not_Supported: COMMON.PROC.PD.18 Check 1 fails",
    ("PS.SNK.2", "TEST.PD.PS.SNK.2#14"):
        "after PR_Swap as PS.SRC.2#20",
    ("PS.SRC.2@rev2", "TEST.PD.PS.SRC.2#3"):
        "pe_src_handle_request sets the supply with the Accept, not tSrcTransition after it: VBUS moves before "
        "the Accept is on the wire",
    ("PS.SRC.2@rev2", "TEST.PD.PS.SRC.2#6"):
        "stepping down, VBUS is left to decay (VBUS_PD_EN off): 5.3-5.5 V at tSrcReady",
    ("PS.SRC.2@rev2", "TEST.PD.PS.SRC.2#7"):
        "PS_RDY ~2 ms after the Accept, stepping down long before VBUS is in vSrcNew",
    ("PS.SNK.2@rev2", "TEST.PD.PS.SNK.2#6"):
        "after PR_Swap: VBUS left to decay stepping down, as PS.SRC.2#6",
    ("PS.SNK.2@rev2", "TEST.PD.PS.SNK.2#9"):
        "after PR_Swap: as PS.SRC.2#6",
    ("PS.SNK.2@rev2", "TEST.PD.PS.SNK.2#10"):
        "after PR_Swap: PS_RDY before vSrcNew, as PS.SRC.2#7",
    ("PHY.ALL.1", "TEST.PD.PHY.ALL.1#3"):
        "no BIST: BIST Carrier Mode never starts (CONTROL1.BIST_MODE2 unused)",
    ("PHY.PORT.1/src", "TEST.PD.PHY.PORT.1#2"):
        "no BIST: after BIST Test Data the UUT still answers Get_Sink_Cap",
    ("PHY.PORT.1/snk", "TEST.PD.PHY.PORT.1#2"):
        "no BIST, as PHY.PORT.1/src",
    ("SNK.14", "TEST.PD.PROT.SNK.14#1"):
        "the first Source_Capabilities 1 ms after VBUS get a GoodCRC (AUTO_CRC on) long before the policy "
        "engine answers: the Request comes about 760 ms later",
}


T, F, MS = pd.T, pd.Failure, pd.MS


def ms(us):
    return f"{us / 1000:.2f} ms"


def first(frames, sender, name, after=0):
    """The first frame `name` from `sender` that starts at or after `after`."""
    return next((f for f in frames if f.sender == sender and f.name == name and f.t >= after), None)


def goodcrc_to(frames, f):
    """The GoodCRC the other side sent to frame f (the next one after it)."""
    other = "partner" if f.sender == "uut" else "uut"
    return next((g for g in frames if g.sender == other and g.name == "GoodCRC" and g.t >= f.end), None)


def sends_of(frames, f):
    """f and its retransmissions: the UUT's frames of the same name and
    MessageID that follow, up to its first other message."""
    out = [f]
    for g in frames:
        if g.t <= f.t or g.sender != f.sender or g.name == "GoodCRC":
            continue
        if g.name != f.name or g.msg_id != f.msg_id:
            break
        out.append(g)
    return out


def retry_problems(sends, check, want):
    """`want` transmissions in all, each retry within tReceive max + tRetry of
    the previous one's end."""
    out = []
    if len(sends) != want:
        out.append(F(check, sends[0].t, f"{sends[0].name} sent {len(sends)} times, not {want}"))
    for a, b in zip(sends, sends[1:]):
        if b.t - a.end > T["tReceive"][1] + T["tRetry"]:
            out.append(F(check, b.t, f"{b.name} again {ms(b.t - a.end)} after the last"))
    return out


def full_only(test):
    return unittest.skipUnless(FULL, "full CTS set only (F1EMU_CTS=full)")(test)




@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class CtsCase(unittest.TestCase):
    """One emulator per class, the firmware booted, the trace on. A
    subclass sets ROLE (the UUT's power role) and SCENARIOS (name -> method
    name returning a list of pd.Failure)."""

    ROLE = None
    SCENARIOS = {}
    REV = 3     # the test condition: Rev3Chkd or Rev2
    TAG = ""    # GAPS keys of this condition: scenario + TAG

    @property
    def n_retry(self):
        """Transmissions of a message in all: 1 + nRetryCount."""
        return 1 + pd.N["nRetryCount" if self.REV == 3 else "nRetryCountRev2"]

    @property
    def t_cts_snk_request(self):
        return T["tCtsSnkRequest"] if self.REV == 3 else 22260

    @property
    def t_cts_src_accept(self):
        return T["tCtsSrcAccept"] if self.REV == 3 else 22760

    @property
    def not_supported(self):
        """The answer to a message the UUT does not support at this revision."""
        return "Not_Supported" if self.REV == 3 else "Reject"

    def sink_tx_ng(self):
        """The tester as a source presents SinkTxNG (Rp 1.5 A) at revision 3."""
        if self.REV == 3:
            self.tester.set("rp", "1.5")

    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_PD_TRACE": "pd.trace", "M33MU_FUSB302_LOG": "fusb302.log"}).start()
        Device(cls.emu).boot()
        cls.tester = pd.Tester(cls.emu)
        cls.vif = cls.tester.vif
        cls.results = {}

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def scenario(self, name):
        """The failures of scenario `name`, run once per class."""
        if name not in self.SCENARIOS:
            raise unittest.SkipTest(f"{name} is not run at revision {self.REV}")
        if name in FULL_SET and not FULL:
            raise unittest.SkipTest("full CTS set only (F1EMU_CTS=full)")
        if name not in self.results:
            self.tester.reset(self.REV)
            how = self.SCENARIOS[name]
            self.results[name] = self.after_bring_up(how) if callable(how) else getattr(self, how)()
        return self.results[name]

    def after_bring_up(self, fn):
        """The bring-up of the class's role, then fn(case, source), then the
        common checks."""
        source = self.ROLE == "source"
        out, mark = (self.tester.bring_up_source_uut if source else self.tester.bring_up_sink_uut)(self.REV)
        self.bring_up_mark = mark
        if not self.tester.contract:
            return out + self.checks(mark)  # the test steps need the contract
        out += fn(self, source)
        self.emu.run(0.1)
        return out + self.checks(mark)

    def until(self, mark, sender, name, timeout, after=0):
        """Runs until `sender` sends `name` (after mark); the frames since mark."""
        self.tester.wait(mark, lambda ev: first(self.frames_of(ev), sender, name, after) is not None, timeout)
        return self.tester.trace.frames(mark)

    @staticmethod
    def frames_of(events):
        return [e for e in events if isinstance(e, pd.Frame) and (e.sop == "SOP" or e.signal)]

    def vbus_up(self, mark, after=0):
        """When VBUS reached vSafe5V (after `after`), or None."""
        return next((e["t"] for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "vbus"
                     and e["t"] >= after and e["mv"] >= pd.V_SAFE5V_MIN), None)

    def first_caps(self, mark, check):
        """CTS "the first bit of Source_Capabilities within tFirstSourceCap
        max after VBUS present": the failures and the caps frame."""
        fr = self.tester.trace.frames(mark)
        caps = first(fr, "uut", "Source_Capabilities")
        up = self.vbus_up(mark)
        if caps is None or up is None or caps.t - up > T["tFirstSourceCap"]:
            return [F(check, caps.t if caps else 0, "no Source_Capabilities within tFirstSourceCap of vSafe5V")], caps
        return [], caps

    def attach_sink(self, until=("uut", "Source_Capabilities"), timeout=1.0, **settings):
        """The tester attaches as a sink (Rd) with `settings`; runs until the
        UUT sends `until`. Returns the mark."""
        for name, value in settings.items():
            self.tester.set(name, value)
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.until(mark, *until, timeout)
        return mark

    def answer(self, fr, msg):
        """The UUT's first message (not GoodCRC) after msg."""
        return next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC" and f.t > msg.end), None)

    def error_recovery(self, mark, after):
        """When the UUT opened both CC pins (Error Recovery) at or after
        `after`, or None."""
        return next((e["t"] for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "cc"
                     and e["t"] >= after and e["ours"] == ["open", "open"]), None)

    def ours_at(self, mark, t):
        """The UUT's CC terminations at t."""
        cc = [e for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "cc" and e["t"] <= t]
        return cc[-1]["ours"] if cc else None

    def vbus_events(self, mark, after=0):
        return [e for e in self.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "vbus"
                and e["t"] >= after]

    def _hard_reset_after(self, fr, msg, check, extra):
        """The UUT's Hard Reset ends within [tSenderResponse min, max + extra]
        of the end of the tester's GoodCRC to msg."""
        g = goodcrc_to(fr, msg)
        hr = first(fr, "uut", "Hard_Reset", msg.end)
        if g is None or hr is None:
            return [F(check, msg.end, "no Hard Reset")]
        dt = hr.end - g.end
        if not T["tSenderResponse"][0] <= dt <= T["tSenderResponse"][1] + extra:
            return [F(check, hr.t, f"Hard Reset {ms(dt)} after the GoodCRC to {msg.name}")]
        return []

    def checks(self, mark, allow=()):
        return pd.Checker(self.vif, self.ROLE, self.REV, allow).run(self.tester.trace.events(mark))

    def verify(self, name):
        """Scenario `name` passes but for its own known gaps: GAPS entries
        keyed with it (every test condition) or with it and the class's
        condition tag (@rev2), each naming the check and, where one check
        covers different faults, the cause. A gap the firmware shows in
        several scenarios is listed for each."""
        gaps = [check for (key, check, _) in gap_entries() if key == name or (self.TAG and key == name + self.TAG)]
        bad = [f for f in self.scenario(name) if not pd.allowed(f, gaps)]
        self.assertFalse(bad, "\n".join(map(repr, bad)))


def gap_entries():
    """GAPS flat: (scenario, check, reason); a key lists one scenario or a
    tuple of the scenarios showing that same fault."""
    for (keys, check), reason in GAPS.items():
        for key in (keys,) if isinstance(keys, str) else keys:
            yield key, check, reason


def _gap_test(name, check, reason):
    @unittest.expectedFailure
    def test(self):
        hit = [f for f in self.scenario(name) if pd.allows(check, f)]
        self.assertFalse(hit, f"{reason}:\n" + "\n".join(map(repr, hit)))
    return test


def with_gaps(cls):
    """Adds a test_gap_* per GAPS entry of the class's scenarios (keyed
    scenario + the class's TAG); gap tests of a parent class do not apply."""
    for attr in dir(cls):
        if attr.startswith("test_gap_") and attr not in cls.__dict__:
            setattr(cls, attr, unittest.skip("a gap of another test condition")(lambda self: None))
    for key, check, reason in gap_entries():
        name = key[:len(key) - len(cls.TAG)] if cls.TAG and key.endswith(cls.TAG) else (None if cls.TAG else key)
        if name in cls.SCENARIOS:
            slug = (key + "_" + check.replace("COMMON.CHECK.", "").replace("TEST.PD.PROT.", "").replace("TEST.PD.", "")
                    .replace("COMMON.PROC.", "proc_")).replace(".", "_").replace("#", "_").replace("/", "_").replace("@", "_").replace(":", "_")
            setattr(cls, "test_gap_" + slug.lower(), _gap_test(name, check, reason))
    return cls


@with_gaps
class UutSourceTest(CtsCase):
    """The UUT as the source."""

    ROLE = "source"
    SCENARIOS = {"BU.1": "bu1", "SRC.2": "src2", "SRC.3": "src3", "SRC.4": "src4", "SRC.5": "src5",
                 "SRC.6": "src6", "SRC.9": "src9", "SRC.10": "src10", "SRC.11": "src11", "SRC.13": "src13",
                 "SRC.1": "src1", "SRC.7": "src7", "SRC.8": "src8", "SRC.12": "src12",
                 "SRC3.1": "src3_1", "SRC3.2": "src3_2", "SRC3.6": "src3_6",
                 "ALL.1/src": "all1", "ALL.2/src": "all2", "ALL.3/src": "all3", "ALL.4/src": "all4",
                 "ALL.5/src": "all5", "ALL3.1/src": "all3_1"}

    def bu1(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        out += self.checks(mark)
        caps = self.tester.trace.frames(mark, "uut", "Source_Capabilities")
        if caps and caps[0].objects != self.vif.src_caps:
            out.append(F("VIF.SrcPDOs", caps[0].t, " ".join(f"{w:08x}" for w in caps[0].objects)
                         + " instead of " + " ".join(f"{w:08x}" for w in self.vif.src_caps)))
        return out

    def src2(self):
        """Get_Source_Cap, then no Request: the UUT's Hard Reset."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        m = self.tester.trace.mark()
        self.tester.fault("rx:Source_Capabilities:ignore:1")
        self.tester.send("Get_Source_Cap")
        fr = self.until(m, "uut", "Hard_Reset", 0.3)
        caps = first(fr, "uut", "Source_Capabilities")
        if caps is None:
            return out + [F("TEST.PD.PROT.SRC.2#1", 0, "no Source_Capabilities to Get_Source_Cap")]
        out += self._hard_reset_after(fr, caps, "TEST.PD.PROT.SRC.2#2", T["tHardResetComplete"][1])
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def src3_2(self):
        """No Request after attach: the UUT's Hard Reset."""
        self.tester.fault("rx:Source_Capabilities:ignore:1")
        mark = self.attach_sink(("uut", "Hard_Reset"))
        out, caps = self.first_caps(mark, "TEST.PD.PROT.SRC3.2#1")
        if caps is not None:
            out += self._hard_reset_after(self.tester.trace.frames(mark), caps, "TEST.PD.PROT.SRC3.2#2",
                                          T["tSendHardReset"])
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def src3_1(self):
        """No GoodCRC to any Source_Capabilities: retries and the
        SourceCapabilityTimer between the bursts."""
        self.tester.fault("rx:Source_Capabilities:no_goodcrc")
        mark = self.tester.trace.mark()
        self.tester.set("partner", "snk")
        self.tester.wait(mark, lambda ev: len([f for f in self.frames_of(ev) if f.name == "Source_Capabilities"]) >= 5,
                         1.5)
        out, _ = self.first_caps(mark, "TEST.PD.PROT.SRC3.1#1")
        caps = self.tester.trace.frames(mark, "uut", "Source_Capabilities")
        if len(caps) < 5:
            return out + [F("TEST.PD.PROT.SRC3.1#2", 0, f"{len(caps)} Source_Capabilities, not 5")]
        for k, (a, b) in enumerate(zip(caps, caps[1:4 + 1])):
            dt = b.t - a.end
            if k == 2:
                lo = T["tTypeCSendSourceCap"][0] + T["tReceive"][0]
                hi = T["tTypeCSendSourceCap"][1] + T["tReceive"][1]
                ok = lo <= dt <= hi
            else:
                ok = dt <= T["tReceive"][1] + T["tRetry"]
            if not ok:
                out.append(F("TEST.PD.PROT.SRC3.1#2", b.t, f"Source_Capabilities {k + 2} {ms(dt)} after {k + 1}"))
        return out + self.checks(mark)

    def src3_6(self):
        """Get_Source_Cap, no GoodCRC to the caps: Soft_Reset."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        m = self.tester.trace.mark()
        self.tester.fault(f"rx:Source_Capabilities:no_goodcrc:{self.n_retry}")
        self.tester.send("Get_Source_Cap")
        fr = self.until(m, "uut", "Soft_Reset", 0.3)
        caps = first(fr, "uut", "Source_Capabilities")
        soft = first(fr, "uut", "Soft_Reset")
        if caps is None or soft is None:
            return out + [F("TEST.PD.PROT.SRC3.6#1", 0, "no Source_Capabilities, or no Soft_Reset after them")]
        last = sends_of(fr, caps)[-1]
        if soft.end - last.end > T["tReceive"][1] + T["tSoftReset"]:
            out.append(F("TEST.PD.PROT.SRC3.6#1", soft.t, f"Soft_Reset {ms(soft.end - last.end)} after the last "
                         "Source_Capabilities"))
        self.emu.run(0.3)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#1",))

    def _caps_not_the_vifs(self, caps):
        """COMMON.PROC.PD.18 is due when the PDOs are not the VIF's; the
        tester does not run it yet."""
        if not self.vif.get("Has_Invariant_PDOs") and caps.objects != self.vif.src_caps:
            return [F("COMMON.PROC.PD.18", caps.t, "the Source_Capabilities are not the VIF's, so the full "
                      "capability procedure is due; the tester does not run it")]
        return []

    def src4(self):
        """A Request for 200 % of each PDO: Reject, a new attach for each."""
        out, caps = [], None
        pos, n = 1, 1
        while pos <= n:
            self.tester.reset(self.REV)
            probe = self.attach_sink(rdo=0)
            fr = self.tester.trace.frames(probe)
            caps = first(fr, "uut", "Source_Capabilities")
            if caps is None:
                return out + [F("TEST.PD.PROT.SRC.4#1", 0, "no Source_Capabilities")]
            n = len(caps.objects)
            if pos == 1:
                out += self._caps_not_the_vifs(caps)
            p = pd.pdo(caps.objects[pos - 1])
            if p["kind"] == "pps":
                rdo = pd.rdo_pps(pos, max(p["min_mv"], 5000), min(2 * p["ma"], 127 * 50))
            elif p["kind"] in ("fixed", "variable"):
                rdo = pd.rdo_fixed(pos, min(2 * p["ma"], 10230))
            else:
                out.append(F("TEST.PD.PROT.SRC.4#2", caps.t, f"PDO {pos} is {p['kind']}, not covered yet"))
                pos += 1
                continue
            self.tester.reset(self.REV)
            mark = self.attach_sink(("uut", "Reject"), 1.0, rdo=hex(rdo))
            fails, _ = self.first_caps(mark, "TEST.PD.PROT.SRC.4#1")
            out += fails
            fr = self.tester.trace.frames(mark)
            req = first(fr, "partner", "Request")
            ans = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC" and req and f.t > req.end), None)
            if ans is None or ans.name != "Reject":
                out.append(F("TEST.PD.PROT.SRC.4#2", ans.t if ans else 0,
                             f"PDO {pos} at 200 %: {ans.name if ans else 'no answer'}, not Reject"))
            out += self.checks(mark)
            pos += 1
        return out

    def src5(self):
        """A Request for object position Num_Src_PDOs + 1 (0 with 7): Reject."""
        n = self.vif.get("Num_Src_PDOs", len(self.vif.src_pdos))
        mark = self.attach_sink(("uut", "Reject"), 1.0, rdo=hex(pd.rdo_fixed(0 if n == 7 else n + 1, 100)))
        out, _ = self.first_caps(mark, "TEST.PD.PROT.SRC.5#1")
        fr = self.tester.trace.frames(mark)
        req = first(fr, "partner", "Request")
        ans = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC" and req and f.t > req.end), None)
        if ans is None or ans.name != "Reject":
            out.append(F("TEST.PD.PROT.SRC.5#2", ans.t if ans else 0,
                         f"{ans.name if ans else 'no answer'} to an invalid object position, not Reject"))
        return out + self.checks(mark)

    def src3(self):
        """The Request tCtsSnkRequest after its GoodCRC to the capabilities:
        Accept, Reject or Wait, no Hard Reset."""
        self.tester.fault(f"rx:Source_Capabilities:send=answer@{self.t_cts_snk_request}:1")
        mark = self.attach_sink(("partner", "Request"), 1.0)
        out, caps = self.first_caps(mark, "TEST.PD.PROT.SRC.3#1")
        self.emu.run(0.1)
        fr = self.tester.trace.frames(mark)
        req = first(fr, "partner", "Request")
        ans = self.answer(fr, req) if req else None
        if ans is None or ans.name not in ("Accept", "Reject", "Wait"):
            out.append(F("TEST.PD.PROT.SRC.3#2", ans.t if ans else 0,
                         f"{ans.name if ans else 'no answer'} to a Request at tCtsSnkRequest"))
        return out + self.checks(mark)

    def src6(self):
        """Get_Sink_Cap instead of the Request: Soft_Reset, then the
        capabilities with MessageID 1."""
        self.tester.fault("rx:Source_Capabilities:send=Get_Sink_Cap@1000:1")
        mark = self.attach_sink(("uut", "Soft_Reset"), 1.0)
        out, _ = self.first_caps(mark, "TEST.PD.PROT.SRC.6#1")
        self.until(mark, "uut", "Source_Capabilities", 0.7, after=self.tester.trace.frames(mark)[-1].t)
        fr = self.tester.trace.frames(mark)
        gsc = first(fr, "partner", "Get_Sink_Cap")
        g = goodcrc_to(fr, gsc) if gsc else None
        soft = first(fr, "uut", "Soft_Reset")
        if g is None or soft is None or soft.end - g.end > T["tProtErrSoftReset"]:
            return out + [F("TEST.PD.PROT.SRC.6#2", soft.t if soft else 0, "no Soft_Reset within "
                            "tProtErrSoftReset of Get_Sink_Cap" + (f" ({ms(soft.end - g.end)})" if soft and g else ""))]
        acc = first(fr, "partner", "Accept", soft.end)
        ga = goodcrc_to(fr, acc) if acc else None
        caps = first(fr, "uut", "Source_Capabilities", soft.end)
        if ga is None or caps is None or caps.msg_id != 1 or caps.t - ga.end > T["tTypeCSinkWaitCap"][1]:
            out.append(F("TEST.PD.PROT.SRC.6#3", caps.t if caps else soft.end,
                         "no Source_Capabilities with MessageID 1 within tTypeCSinkWaitCap of the Accept"
                         + (f" (MessageID {caps.msg_id})" if caps else "")))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#1",))

    def _swap_to_sink(self, *rules):
        """BU.1, then the tester (a DRP sink, Sink_Capabilities with
        Unconstrained Power) sends PR_Swap. Returns (failures, mark, m)."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        self.tester.set("snk_pdos", hex(pd.fixed_snk_pdo(5000, 3000, drp=True, unconstrained=True)))
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500, drp=True)))
        for r in rules:
            self.tester.fault(r)
        m = self.tester.trace.mark()
        self.tester.send("PR_Swap")
        return out, mark, m

    def _uut_ps_rdy_off(self, m, fr, prefix):
        """The UUT's answer to PR_Swap (#1) and its PS_RDY once VBUS is at
        vSafe0V (#2, and for SRC.9 #3 within tPSSourceOff)."""
        out = []
        prs = first(fr, "partner", "PR_Swap")
        ans = self.answer(fr, prs) if prs else None
        if ans is None or ans.name != "Accept":
            return [F(prefix + "#1", ans.t if ans else 0, f"{ans.name if ans else 'no answer'} to PR_Swap, "
                      "Accepts_PR_Swap_As_Src is YES")], None, None
        ga = goodcrc_to(fr, ans)
        ps = first(fr, "uut", "PS_RDY", ans.end)
        off = next((e["t"] for e in self.vbus_events(m, ans.end) if e["mv"] <= pd.V_SAFE0V_MAX), None)
        if ps is None or off is None or ps.t < off or ga is None \
                or ps.t - ga.end > T["tSrcTransition"][1] + T["tSrcSwapStdby"]:
            out.append(F(prefix + "#2", ps.t if ps else ans.end, "no PS_RDY after vSafe0V within tSrcTransition "
                         "+ tSrcSwapStdby of the Accept" + (f" (VBUS 0 at {off}, PS_RDY at {ps.t})" if ps else "")))
        elif self.ours_at(m, ps.t) not in (["Rd", "open"], ["open", "Rd"], ["Rd", "Rd"]):
            out.append(F(prefix + "#2", ps.t, f"PS_RDY while the UUT presents {self.ours_at(m, ps.t)}, not Rd"))
        return out, ga, ps

    def src9(self):
        """PR_Swap both ways: the UUT a source, then a sink, timing of each
        step."""
        out, mark, m = self._swap_to_sink()
        fr = self.until(m, "uut", "Request", 1.5)
        fails, ga, ps = self._uut_ps_rdy_off(m, fr, "TEST.PD.PROT.SRC.9")
        out += fails
        if ps is None:
            return out + self.checks(mark)
        if ps.t - ga.end > T["tPSSourceOff"][0]:
            out.append(F("TEST.PD.PROT.SRC.9#3", ps.t, f"PS_RDY {ms(ps.t - ga.end)} after the Accept"))
        if first(fr, "uut", "Request", ps.end) is None:
            return out + [F("TEST.PD.PROT.SRC.9#4", ps.end, "no Request to the new source")] + self.checks(mark)
        self.tester.wait(m, lambda ev: contract_after(ev, ps.end), 1.0)
        # the tester, now the source, swaps back
        self.tester.set("t_prs_vbus_off_us", T["tSrcTransition"][1])
        self.tester.set("t_prs_ps_rdy_us", T["tPSSourceOff"][0])
        m2 = self.tester.trace.mark()
        self.tester.send("PR_Swap")
        fr = self.until(m2, "uut", "Source_Capabilities", 2.0)
        prs = first(fr, "partner", "PR_Swap")
        ans = self.answer(fr, prs) if prs else None
        if ans is None or ans.name != "Accept":
            return out + [F("TEST.PD.PROT.SRC.9#5", ans.t if ans else 0,
                            f"{ans.name if ans else 'no answer'} to PR_Swap as a sink")] + self.checks(mark)
        tps = first(fr, "partner", "PS_RDY", ans.end)
        g = goodcrc_to(fr, tps) if tps else None
        ups = first(fr, "uut", "PS_RDY", tps.end) if tps else None
        on = next((e["t"] for e in self.vbus_events(m2, tps.end if tps else 0) if e["mv"] >= pd.V_SAFE5V_MIN), None)
        rp = next((e["t"] for e in self.tester.trace.events(m2) if isinstance(e, dict) and e["ev"] == "cc"
                   and tps and e["t"] >= tps.t and any(x.startswith("Rp") for x in e["ours"])), None)
        if rp is None or on is None or rp > on:
            out.append(F("TEST.PD.PROT.SRC.9#6", on or 0, f"Rp at {rp}, vSafe5V at {on}"))
        if ups is None or on is None or ups.t < on:
            out.append(F("TEST.PD.PROT.SRC.9#7", ups.t if ups else 0, "no PS_RDY after vSafe5V"))
        elif g is None or ups.t - g.end > T["tPSSourceOn"][0]:
            out.append(F("TEST.PD.PROT.SRC.9#8", ups.t, f"PS_RDY {ms(ups.t - g.end) if g else '?'} after the "
                         "tester's PS_RDY"))
        caps = first(fr, "uut", "Source_Capabilities", ups.end) if ups else None
        gu = goodcrc_to(fr, ups) if ups else None
        if caps is None or gu is None or not T["tSwapSourceStart"] <= caps.t - gu.end <= T["tFirstSourceCap"]:
            out.append(F("TEST.PD.PROT.SRC.9#9", caps.t if caps else 0, "no Source_Capabilities between "
                         "tSwapSourceStart and tFirstSourceCap" + (f" ({ms(caps.t - gu.end)})" if caps and gu else "")))
        self.tester.wait(m2, lambda ev: contract_after(ev, ups.end if ups else 0), 1.0)
        return out + self.checks(mark)

    def src10(self):
        """PR_Swap, the tester puts VBUS up but sends no PS_RDY: Error
        Recovery within tPSSourceOn."""
        out, mark, m = self._swap_to_sink("tx:PS_RDY:skip:1")
        self.tester.wait(m, lambda ev: False, 1.5)
        fr = self.tester.trace.frames(m)
        fails, ga, ps = self._uut_ps_rdy_off(m, fr, "TEST.PD.PROT.SRC.10")
        out += fails
        if ps is not None:
            g = goodcrc_to(fr, ps)
            er = self.error_recovery(m, ps.end)
            if g is None or er is None or not T["tPSSourceOn"][0] <= er - g.end <= T["tPSSourceOn"][1]:
                out.append(F("TEST.PD.PROT.SRC.10#3", er or ps.end, "no Error Recovery within tPSSourceOn of "
                             "the UUT's PS_RDY" + (f" ({ms(er - g.end)})" if er and g else "")))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))

    def src11(self):
        """An Accept out of the blue in Ready: Soft_Reset."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        m = self.tester.trace.mark()
        self.tester.send("Accept")
        fr = self.until(m, "uut", "Soft_Reset", 0.1)
        acc = first(fr, "partner", "Accept")
        g = goodcrc_to(fr, acc) if acc else None
        soft = first(fr, "uut", "Soft_Reset")
        if g is None or soft is None or soft.end - g.end > T["tProtErrSoftReset"]:
            out.append(F("TEST.PD.PROT.SRC.11#1", soft.t if soft else 0, "no Soft_Reset within tProtErrSoftReset "
                         "of an unexpected Accept" + (f" ({ms(soft.end - g.end)})" if soft and g else "")))
        self.emu.run(0.2)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#1",))

    def src13(self):
        """PR_Swap, no GoodCRC to the UUT's PS_RDY, Rp on: Error Recovery
        within tCtsErrorRecovery of the last PS_RDY."""
        out, mark, m = self._swap_to_sink(f"rx:PS_RDY:silent:{self.n_retry}", "tx:PS_RDY:skip:1")
        self.tester.wait(m, lambda ev: False, 1.2)
        fr = self.tester.trace.frames(m)
        fails, ga, ps = self._uut_ps_rdy_off(m, fr, "TEST.PD.PROT.SRC.13")
        out += fails
        if ps is not None:
            last = sends_of(fr, ps)[-1]
            er = self.error_recovery(m, ps.t)
            if er is None or er - last.end > T["tCtsErrorRecovery"]:
                out.append(F("TEST.PD.PROT.SRC.13#3", er or last.end, "no Error Recovery within "
                             "tCtsErrorRecovery of the last PS_RDY" + (f" ({ms(er - last.end)})" if er else "")))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))

    def src1(self):
        """Get_Source_Cap: Source_Capabilities, then a contract."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        caps = first(self.tester.trace.frames(mark), "uut", "Source_Capabilities")
        if caps is not None:
            out += self._caps_not_the_vifs(caps)
        m = self.tester.trace.mark()
        ans, fr = ask_sink_caps(self, m, 0.06, "Get_Source_Cap")
        if ans is None or ans.name != "Source_Capabilities":
            return out + [F("TEST.PD.PROT.SRC.1#1", ans.t if ans else 0, f"{ans.name if ans else 'nothing'} to "
                            "Get_Source_Cap")] + self.checks(mark)
        self.tester.wait(m, lambda ev: contract_after(ev, ans.end), 1.0)
        return out + self.checks(mark)

    def src7(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        out += dr_swaps(self, source=True)
        self.emu.run(0.2)
        return out + self.checks(mark)

    def src8(self):
        """VCONN_Swap three times with Ra on the non-CC line: to the tester,
        back to the UUT, to the tester with no PS_RDY (the UUT's Hard
        Reset)."""
        P = "TEST.PD.PROT.SRC.8"
        self.tester.set("cable_ma", 5000)
        out, mark = self.tester.bring_up_source_uut(self.REV)  # Ra on the non-CC line
        self.tester.fault("rx:VCONN_Swap:reject")
        wait_ok = self.REV == 2

        def ever_on():
            return any(isinstance(e, dict) and e["ev"] == "cc" and e["vconn"] for e in self.tester.trace.events(mark))

        def to_tester(check):
            ans, fr, fails = swap_request(self, "VCONN_Swap", check, T["tVCONNSwapWait"], wait_ok)
            if fails:
                return fails, None, fr
            fails, go = vconn_answer(self, ans, check, False, ever_on())
            return fails, (ans if go else None), fr

        def done(fails):
            self.emu.run(0.3)
            return out + fails + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

        m = self.tester.trace.mark()
        fails, acc, _ = to_tester(P + "#1")
        if acc is None:
            return done(fails)
        fr = self.until(m, "partner", "PS_RDY", 0.1, after=acc.end)
        ps = first(fr, "partner", "PS_RDY", acc.end)
        g = goodcrc_to(fr, ps) if ps else None
        if g is None:
            return done(fails + [F(P + "#2", 0, "no PS_RDY of the tester's through")])
        self.emu.run(T["tVCONNSourceOff"] / 1e6 + 0.01)
        ours, _, non_cc = vconn_at(self, mark, g.end + T["tVCONNSourceOff"])
        if ours:
            fails.append(F(P + "#2", g.end, f"the UUT's VCONN still on (pins {ours}) tVCONNSourceOff after PS_RDY"))
        # back to the UUT
        ans, fr, f3 = swap_request(self, "VCONN_Swap", P + "#3", T["tVCONNSwapWait"])
        fails += f3
        if f3:
            return done(fails)
        f3, go = vconn_answer(self, ans, P + "#3", True, False)
        fails += f3
        if not go:
            return done(fails)
        ga = goodcrc_to(fr, ans)
        self.tester.wait(m, lambda ev: first(self.frames_of(ev), "uut", "PS_RDY", ans.end) is not None, 0.1)
        fr = self.tester.trace.frames(m)
        ups = first(fr, "uut", "PS_RDY", ans.end)
        if ga is None or ups is None or ups.t - ga.end > T["tVCONNSourceOn"]:
            return done(fails + [F(P + "#4", ups.t if ups else ans.end, "no PS_RDY within tVCONNSourceOn of the "
                                   "Accept" + (f" ({ms(ups.t - ga.end)})" if ups and ga else ""))])
        self.emu.run(0.05)
        # to the tester again, its PS_RDY held off
        self.tester.fault("tx:PS_RDY:skip:1")
        f6, acc, fr = to_tester(P + "#6")
        fails += f6
        if acc is None:
            return done(fails)
        ga = goodcrc_to(fr, acc)
        self.tester.wait(m, lambda ev: first(self.frames_of(ev), "uut", "Hard_Reset", acc.end) is not None, 0.3)
        hr = first(self.tester.trace.frames(m), "uut", "Hard_Reset", acc.end)
        lo, hi = T["tVCONNSourceTimeout"] if self.REV == 3 else (T["tVCONNSourceOn"], 10 ** 9)
        if ga is None or hr is None or not lo <= hr.t - ga.end <= hi:
            fails.append(F(P + "#7", hr.t if hr else acc.end, "no Hard Reset " + (
                "within tVCONNSourceTimeout" if self.REV == 3 else "after tVCONNSourceOn") + " of the Accept with "
                "no PS_RDY" + (f" ({ms(hr.t - ga.end)})" if hr and ga else "")))
        return done(fails)

    def src12(self):
        """Get_Sink_Cap: a DRP answers Sink_Capabilities."""
        out, mark = self.tester.bring_up_source_uut(self.REV)
        ans, _ = ask_sink_caps(self)
        if ans is None or ans.name != "Sink_Capabilities":
            out.append(F("TEST.PD.PROT.SRC.12#1", ans.t if ans else 0, f"{ans.name if ans else 'nothing'} to "
                         "Get_Sink_Cap, PD_Port_Type is DRP"))
        self.emu.run(0.1)
        return out + self.checks(mark)

    def all1(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all1_after_bring_up(self, mark, source=True)

    def all3(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all34_after_bring_up(self, mark, source=True, reset="Soft_Reset")

    def all4(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all34_after_bring_up(self, mark, source=True, reset="Hard_Reset")

    def all5(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all5_after_bring_up(self, mark, source=True)

    def all2(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all2_after_bring_up(self, mark, source=True)

    def all3_1(self):
        out, mark = self.tester.bring_up_source_uut(self.REV)
        return out + all3_1_after_bring_up(self, mark, source=True)


def all2_after_bring_up(case, mark, source):
    """TEST.PD.PROT.ALL.2 from a contract: no GoodCRC to the answer to
    Get_Sink_Cap, Soft_Reset; again, and no GoodCRC to the Soft_Reset
    either: Hard Reset."""
    tst, out = case.tester, []
    retries = case.n_retry
    answers = ("Sink_Capabilities",) if not source else ("Sink_Capabilities", "Not_Supported", "Reject")
    for half in (1, 2):
        tst.fault("clear")
        for name in answers:
            tst.fault(f"rx:{name}:no_goodcrc:{retries}")
        if half == 2:
            tst.fault(f"rx:Soft_Reset:no_goodcrc:{retries}")
        m = tst.trace.mark()
        tst.send("Get_Sink_Cap")
        fr = case.until(m, "uut", "Soft_Reset" if half == 1 else "Hard_Reset", 0.5)
        req = first(fr, "partner", "Get_Sink_Cap")
        ans = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC" and req and f.t > req.end), None)
        if half == 1:
            c_ans, c_retry, c_soft = ("#3", "#5", "#9") if source else ("#2", "#5", "#7")
        else:
            c_ans, c_retry, c_soft = ("#13" if source else "#12"), "#15", "#17"
        if ans is None or ans.name not in answers:
            out.append(F("TEST.PD.PROT.ALL.2" + c_ans, ans.t if ans else 0,
                         f"{ans.name if ans else 'no answer'} to Get_Sink_Cap"))
            return out
        sends = sends_of(fr, ans)
        out += retry_problems(sends, "TEST.PD.PROT.ALL.2" + c_retry, retries)
        soft = first(fr, "uut", "Soft_Reset", sends[-1].end)
        if soft is None or not (T["tReceive"][0] <= soft.t - sends[-1].end
                                and soft.end - sends[-1].end <= T["tReceive"][1] + T["tSoftReset"]):
            out.append(F("TEST.PD.PROT.ALL.2" + c_soft, soft.t if soft else sends[-1].end,
                         "no Soft_Reset in [tReceive min, tReceive max + tSoftReset max] after the last "
                         + ans.name + (f" ({ms(soft.end - sends[-1].end)})" if soft else "")))
            return out
        if half == 1:
            tst.wait(m, lambda ev: contract_after(ev, soft.end), 1.0)
            want, check = ("Source_Capabilities", "#10") if source else ("Request", "#8")
            if first(tst.trace.frames(m), "uut", want, soft.end) is None:
                out.append(F("TEST.PD.PROT.ALL.2" + check, soft.end, f"no {want} after the Soft_Reset"))
            case.emu.run(0.1)
        else:
            softs = sends_of(fr, soft)
            out += retry_problems(softs, "TEST.PD.PROT.ALL.2#18", retries)
            hr = first(fr, "uut", "Hard_Reset", softs[-1].end)
            if hr is None or hr.t - softs[-1].end > T["tHardReset"] + T["tReceive"][1]:
                out.append(F("TEST.PD.PROT.ALL.2#19", hr.t if hr else softs[-1].end,
                             "no Hard Reset within tHardReset + tReceive max of the last Soft_Reset"
                             + (f" ({ms(hr.t - softs[-1].end)})" if hr else "")))
    tst.fault("clear")
    return out + case.checks(mark, allow=("COMMON.CHECK.PD.5",))


def answers_to_get_sink_cap(source):
    return ("Sink_Capabilities", "Not_Supported", "Reject") if source else ("Sink_Capabilities",)


def ask_sink_caps(case, m=None, timeout=0.05, msg="Get_Sink_Cap"):
    """`msg` (Get_Sink_Cap) from the tester; the UUT's answer (or None) and
    the frames."""
    m = case.tester.trace.mark() if m is None else m
    case.tester.send(msg)
    case.tester.wait(m, lambda ev: any(f.sender == "uut" and f.name not in ("GoodCRC",)
                                       for f in case.frames_of(ev)), timeout)
    fr = case.tester.trace.frames(m)
    req = first(fr, "partner", msg)
    return (case.answer(fr, req) if req else None), fr


def swap_request(case, msg, check, wait_us, wait_ok=True):
    """The tester sends `msg`; to a Wait it sends it again every wait_us +
    tCtsWait, nCtsWaitCount times. Returns (the UUT's last answer or None,
    the frames since the first send, failures)."""
    m = case.tester.trace.mark()
    for _ in range(1 + pd.N["nCtsWaitCount"]):
        ans, _ = ask_sink_caps(case, None, 0.06, msg)
        if ans is None or ans.name != "Wait":
            return ans, case.tester.trace.frames(m), []
        if not wait_ok:
            return ans, case.tester.trace.frames(m), [F(check, ans.t, f"Wait to {msg}")]
        case.emu.run((wait_us + T["tCtsWait"]) / 1e6)
    return ans, case.tester.trace.frames(m), [F(check, ans.t, f"Wait to {msg} {pd.N['nCtsWaitCount']} times")]


def dr_swaps(case, source):
    """TEST.PD.PROT.SRC.7 / SNK.10 from a contract: DR_Swap from the tester
    (which rejects the UUT's), the UUT's answer against the VIF; then back."""
    test = "TEST.PD.PROT.SRC.7" if source else "TEST.PD.PROT.SNK.10"
    tst, vif, out = case.tester, case.vif, []
    tst.fault("rx:DR_Swap:reject")
    either = vif.get("DR_Swap_To_UFP_Supported") or vif.get("DR_Swap_To_DFP_Supported")
    for i, to in enumerate(("UFP", "DFP") if source else ("DFP", "UFP")):
        check = f"{test}#{i + 1}"
        ok = vif.get(f"DR_Swap_To_{to}_Supported")
        ans, fr, fails = swap_request(case, "DR_Swap", check, T["tDRSwapWait"])
        if fails:
            return out + fails
        name = ans.name if ans else "no answer"
        if (name == "Accept") != bool(ok) or (name == "Not_Supported" and (case.REV == 2 or either)) \
                or name not in ("Accept", "Reject", "Not_Supported"):
            return out + [F(check, ans.t if ans else 0, f"{name} to DR_Swap to {to}, DR_Swap_To_{to}_Supported "
                            f"is {'YES' if ok else 'NO'}")]
        if name != "Accept":
            return out
        case.emu.run(0.05)
    return out


def vconn_at(case, mark, t):
    """(the UUT's VCONN pins as a mask, the tester's VCONN, the UUT's
    non-CC pin as a mask) at t."""
    cc = [e for e in case.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "cc" and e["t"] <= t]
    if not cc:
        return 0, False, 0
    e = cc[-1]
    on_cc = [i for i in (0, 1) if e["theirs"][i] not in ("open", "Ra")]
    return e["vconn"], e["partner_vconn"], (2 >> on_cc[0]) if len(on_cc) == 1 else 0


def vconn_answer(case, ans, check, to_on, ever_on):
    """The UUT's answer to VCONN_Swap against the VIF: to turn VCONN on
    (to_on) or off. Failures, and whether the swap goes on."""
    ok = case.vif.get("VCONN_Swap_To_On_Supported" if to_on else "VCONN_Swap_To_Off_Supported")
    field = "VCONN_Swap_To_On_Supported" if to_on else "VCONN_Swap_To_Off_Supported"
    name = ans.name if ans else "no answer"
    t = ans.t if ans else 0
    if name == "Accept":
        return ([] if ok else [F(check, t, f"Accept to VCONN_Swap, {field} is NO")]), True
    if name not in ("Reject", "Not_Supported", "Wait"):
        return [F(check, t, f"{name} to VCONN_Swap")], False
    why = f"{name} to VCONN_Swap, {field} is {'YES' if ok else 'NO'}"
    if to_on:
        bad = ok or name == "Not_Supported"
    elif name == "Reject":
        bad = case.REV == 3 or ok
    else:  # Not_Supported
        bad = case.REV == 2 or ok or ever_on
    return ([F(check, t, why)] if bad else []), False


def all1_after_bring_up(case, mark, source):
    """TEST.PD.PROT.ALL.1 from a contract: GoodCRC with a bad CRC, then
    with a wrong MessageID, then a new AMS 35 us after a bad GoodCRC."""
    tst, out = case.tester, []
    answers = answers_to_get_sink_cap(source)
    retries = case.n_retry
    c1, c2 = ("#3", "#8") if source else ("#2", "#7")
    # a GoodCRC with a bad CRC: one retry, then a good GoodCRC
    for a in answers:
        tst.fault(f"rx:{a}:goodcrc_bad_crc:1")
    m = tst.trace.mark()
    ans, fr = ask_sink_caps(case, m)
    case.emu.run(0.02)
    fr = tst.trace.frames(m)
    if ans is None or ans.name not in answers:
        return out + [F("TEST.PD.PROT.ALL.1" + c1, ans.t if ans else 0,
                        f"{ans.name if ans else 'no answer'} to Get_Sink_Cap")]
    out += retry_problems(sends_of(fr, ans), "TEST.PD.PROT.ALL.1#5", 2)
    # GoodCRCs with the next MessageID: nRetryCount retries
    tst.fault("clear")
    for a in answers:
        tst.fault(f"rx:{a}:goodcrc_bad_id:{retries}")
    m = tst.trace.mark()
    ans, fr = ask_sink_caps(case, m)
    case.until(m, "uut", "Soft_Reset", 0.05)
    fr = tst.trace.frames(m)
    if ans is None or ans.name not in answers:
        return out + [F("TEST.PD.PROT.ALL.1" + c2, ans.t if ans else 0,
                        f"{ans.name if ans else 'no answer'} to Get_Sink_Cap")]
    out += retry_problems(sends_of(fr, ans), "TEST.PD.PROT.ALL.1#10", retries)
    tst.fault("clear")
    tst.wait(m, lambda ev: contract_after(ev, ans.end), 1.0)
    case.emu.run(0.05)
    # Get_Source_Cap 35 us after a bad GoodCRC: no retry, Soft_Reset
    for a in answers:
        tst.fault(f"rx:{a}:goodcrc_bad_crc:1")
        tst.fault(f"rx:{a}:send=Get_Source_Cap@35:1")
    m = tst.trace.mark()
    ans, fr = ask_sink_caps(case, m)
    case.until(m, "uut", "Soft_Reset", 0.05)
    case.emu.run(0.025)
    fr = tst.trace.frames(m)
    gsc = first(fr, "partner", "Get_Source_Cap")
    if ans is not None and gsc is not None and any(f.t > gsc.end for f in sends_of(fr, ans)):
        out.append(F("TEST.PD.PROT.ALL.1#11", gsc.end, f"{ans.name} retried after Get_Source_Cap"))
    if first(fr, "uut", "Soft_Reset") is None:
        out.append(F("TEST.PD.PROT.ALL.1#12", gsc.end if gsc else 0, "no Soft_Reset after the AMS was interrupted"))
    tst.fault("clear")
    tst.wait(m, lambda ev: contract_after(ev, gsc.end if gsc else 0), 1.0)
    return out + case.checks(mark, allow=("COMMON.CHECK.PD.5#1",))


def all34_after_bring_up(case, mark, source, reset):
    """TEST.PD.PROT.ALL.3 (reset Soft_Reset) and ALL.4 (Hard_Reset) from a
    contract: Get_Sink_Cap until the UUT's answer has MessageID 0, the reset
    tInterFrameGap after its GoodCRC, then the contract again and the
    MessageIDs (ALL.4: a repeated one is ignored)."""
    tst, out = case.tester, []
    answers = answers_to_get_sink_cap(source)
    test = "TEST.PD.PROT.ALL.3" if reset == "Soft_Reset" else "TEST.PD.PROT.ALL.4"
    c_ans = ("#3" if source else "#2")
    for _ in range(9):
        ans, fr = ask_sink_caps(case)
        if ans is None or ans.name not in answers:
            return out + [F(test + c_ans, ans.t if ans else 0, f"{ans.name if ans else 'no answer'} to Get_Sink_Cap")]
        if ans.msg_id == 7:
            break
        case.emu.run(0.005)
    for a in answers:
        tst.fault(f"rx:{a}:send={reset}@{T['tInterFrameGap']}:1")
    m = tst.trace.mark()
    ans, _ = ask_sink_caps(case, m)
    if reset == "Soft_Reset":
        fr = case.until(m, "uut", "Accept", 0.05)
        acc = first(fr, "uut", "Accept")
        if ans is None or ans.msg_id != 0 or acc is None or acc.msg_id != 0:
            out.append(F(test + "#4", acc.t if acc else 0, f"answer MessageID {ans.msg_id if ans else None}, "
                         f"Accept to Soft_Reset {acc.msg_id if acc else 'none'}"))
        after = acc.end if acc else 0
    else:
        hr = case.until(m, "partner", "Hard_Reset", 0.05)
        after = first(hr, "partner", "Hard_Reset").end if first(hr, "partner", "Hard_Reset") else 0
    tst.fault("clear")
    if source:
        fr = case.until(m, "uut", "Source_Capabilities", 1.5, after=after)
        caps = first(fr, "uut", "Source_Capabilities", after)
        if reset == "Soft_Reset":
            g = goodcrc_to(fr, acc) if acc else None
            if caps is None or g is None or caps.t - g.end > T["tFirstSourceCap"]:
                out.append(F(test + "#6", caps.t if caps else after, "no Source_Capabilities within tFirstSourceCap "
                             "of the Accept"))
        else:
            vb = case.vbus_events(m, after)
            low = next((e["t"] for e in vb if e["mv"] <= pd.V_SAFE0V_MAX), None)
            up = next((e["t"] for e in vb if low is not None and e["t"] > low and e["mv"] >= pd.V_SAFE5V_MIN), None)
            if low is None or up is None:
                out.append(F(test + "#5", after, f"VBUS to vSafe0V at {low}, back to vSafe5V at {up}"))
            elif caps is None or caps.t - up > T["tFirstSourceCap"]:
                out.append(F(test + "#6", caps.t if caps else up, "no Source_Capabilities within tFirstSourceCap"))
    else:
        fr = case.until(m, "uut", "Request", 1.5, after=after)
        if first(fr, "uut", "Request", after) is None:
            out.append(F(test + ("#5" if reset == "Soft_Reset" else "#4"), after, "no Request after the reset"))
    tst.wait(m, lambda ev: contract_after(ev, after), 1.0)
    case.emu.run(0.05)
    if reset == "Soft_Reset":
        ans, _ = ask_sink_caps(case)
        if ans is None or ans.name not in answers:
            out.append(F(test + ("#9" if source else "#8"), ans.t if ans else 0,
                         f"{ans.name if ans else 'no answer'} to Get_Sink_Cap after the reset"))
        return out + case.checks(mark, allow=("COMMON.CHECK.PD.5#1",))
    ans, _ = ask_sink_caps(case)
    if ans is None or ans.name not in answers:
        out.append(F(test + ("#10" if source else "#9"), ans.t if ans else 0,
                     f"{ans.name if ans else 'no answer'} to Get_Sink_Cap after the Hard Reset"))
    case.emu.run(0.005)
    tst.fault("tx:Get_Sink_Cap:bad_id:1")
    m = tst.trace.mark()
    tst.send("Get_Sink_Cap")
    case.emu.run(0.03)
    rep = [f for f in tst.trace.frames(m) if f.sender == "uut" and f.name != "GoodCRC"]
    if rep:
        out.append(F(test + "#11", rep[0].t, f"{rep[0].name} to a repeated MessageID"))
    ans, _ = ask_sink_caps(case)
    if ans is None or ans.name not in answers:
        out.append(F(test + ("#14" if source else "#13"), ans.t if ans else 0,
                     f"{ans.name if ans else 'no answer'} to Get_Sink_Cap with the next MessageID"))
    return out + case.checks(mark)


def all5_after_bring_up(case, mark, source):
    """TEST.PD.PROT.ALL.5: a control message of reserved type 0x1F gets
    Not_Supported (Reject at revision 2.0)."""
    tst = case.tester
    m = tst.trace.mark()
    rev = pd.REV3 if case.REV == 3 else pd.REV2
    hdr = (0x1F if case.REV == 3 else 0x0E) | (rev << 6) | ((0 if source else 1) << 5) | ((0 if source else 1) << 8)
    tst.send(hex(hdr))
    case.emu.run(0.03)
    fr = tst.trace.frames(m)
    ans = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC"), None)
    out = []
    if ans is None or ans.name != case.not_supported:
        out.append(F("TEST.PD.PROT.ALL.5#2", ans.t if ans else 0,
                     f"{ans.name if ans else 'no answer'} to a reserved control message"))
    return out + case.checks(mark)


def contract_after(events, t):
    return pd.Tester._contract([e for e in events if isinstance(e, pd.Frame) and e.t >= t])


def all3_1_after_bring_up(case, mark, source):
    """TEST.PD.PROT.ALL3.1 from a contract: Get_Status."""
    tst, out = case.tester, []
    m = tst.trace.mark()
    tst.send("Get_Status")
    tst.wait(m, lambda ev: any(f.sender == "uut" and f.name in ("Status", "Not_Supported")
                               for f in case.frames_of(ev)), 0.1)
    fr = tst.trace.frames(m)
    ans = next((f for f in fr if f.sender == "uut" and f.name != "GoodCRC"), None)
    if ans is None or ans.name not in ("Status", "Not_Supported"):
        return out + [F("TEST.PD.PROT.ALL3.1#3", ans.t if ans else 0,
                        f"{ans.name if ans else 'no answer'} to Get_Status")]
    if ans.name == "Status":
        bad = pd.sdb_problems(ans.data_block, source, case.vif.src_pdos, cable_5a=False)
        if bad:
            out.append(F("TEST.PD.PROT.ALL3.1#4", ans.t, "; ".join(bad)))
    return out + case.checks(mark)


# --- PD3 requests and answers (CTS 5.1.2, 5.2.2, 5.3.2, 5.4.2) --------------

def ask(case, source, msg, objs=None, ext=False, timeout=0.06):
    """The tester (the UUT is the source when `source`) sends `msg`, by
    name if objs is None, else raw with these objects; the UUT's answer
    (or None) and the frames."""
    if objs is None:
        return ask_sink_caps(case, None, timeout, msg)
    m = case.tester.trace.mark()
    case.tester.send_msg(msg, objs, ext, source=not source, dfp=not source)
    case.tester.wait(m, lambda ev: any(f.sender == "uut" and f.name != "GoodCRC" for f in case.frames_of(ev)),
                     timeout)
    fr = case.tester.trace.frames(m)
    req = first(fr, "partner", msg)
    return (case.answer(fr, req) if req else None), fr


def is_(ans, *names):
    return ans is not None and ans.name in names


def named(ans):
    return ans.name if ans is not None else "nothing"


def apdo_in_vif(case, source):
    return any(pd.pdo(w, source)["kind"] == "pps" for w in (case.vif.src_pdos if source else case.vif.snk_pdos))


def src_caps_ext(case, source, check):
    """Get_Source_Cap_Extended: the answer against the VIF's port type and
    Port_Battery_Powered (PORT3.x step 3)."""
    ans, _ = ask(case, source, "Get_Source_Cap_Extended")
    if case.vif.get("PD_Port_Type") == 0:  # consumer only
        want = ("Not_Supported",)
    elif case.vif.get("Port_Battery_Powered"):
        want = ("Source_Capabilities_Extended",)
    else:
        want = ("Source_Capabilities_Extended", "Not_Supported")
    return ans, ([] if is_(ans, *want) else [F(check, ans.t if ans else 0, f"{named(ans)} to "
                                                "Get_Source_Cap_Extended, want " + " or ".join(want))])


def caps_ext(case, source, check):
    """PORT3.x steps 2-5: Get_Source_Cap_Extended to a source, Get_Sink_Cap_
    Extended to a sink; the batteries byte it gives (or None)."""
    if source:
        ans, out = src_caps_ext(case, source, check)
        n = pd.scedb(ans.data_block)["batteries"] if is_(ans, "Source_Capabilities_Extended") else None
        return n, out
    ans, _ = ask(case, source, "Get_Sink_Cap_Extended")
    if case.vif.get("PD_Port_Type") == 1:  # provider only
        return None, ([] if is_(ans, "Not_Supported") else [F(check, ans.t if ans else 0, f"{named(ans)} to "
                                                               "Get_Sink_Cap_Extended")])
    if not is_(ans, "Sink_Capabilities_Extended"):
        return None, [F(check, ans.t if ans else 0, f"{named(ans)} to Get_Sink_Cap_Extended")]
    return pd.skedb(ans.data_block)["battery_info"], []


def battery_valid(case, n, ref):
    """Battery ref names a battery: by the batteries byte the UUT gave
    (fixed in bits 3..0, swappable in 7..4), else the VIF."""
    if n is None:
        n = case.vif.get("Num_Fixed_Batteries", 0) | case.vif.get("Num_Swappable_Battery_Slots", 0) << 4
    return ref < (n & 15) if ref < 4 else ref - 4 < (n >> 4 & 15)


def vif_batteries(case):
    return case.vif.get("Num_Fixed_Batteries", 0) or case.vif.get("Num_Swappable_Battery_Slots", 0)


def port3_1(case, source, refs=range(8), test="PORT3.1"):
    """Get_Battery_Status, Battery Status Ref 0..7 (PORT3.1) or 8 (PORT3.2)."""
    P = "TEST.PD.PROT." + test
    n, out = caps_ext(case, source, P + "#1")
    for ref in refs:
        ans, _ = ask(case, source, "Get_Battery_Status", pd.ext_objects([ref]), ext=True)
        if not is_(ans, "Not_Supported", "Battery_Status"):
            out.append(F(P + "#2", ans.t if ans else 0, f"{named(ans)} to Get_Battery_Status {ref}"))
            continue
        if ans.name == "Not_Supported":
            if n or vif_batteries(case):
                out.append(F(P + "#3", ans.t, f"Not_Supported to Get_Battery_Status {ref} with batteries "
                             f"(capabilities {n}, VIF {vif_batteries(case)})"))
            continue
        w = ans.objects[0] if ans.objects else 0
        info, bad = (w >> 8) & 0xFF, []
        if w & 0xFF:
            bad.append("bits 7..0 set")
        if test == "PORT3.2":
            if info != 1:
                bad.append(f"Battery Info 0x{info:02x}, want the invalid reference bit alone")
        else:
            valid = battery_valid(case, n, ref)
            if info & 0xF0:
                bad.append("Battery Info reserved bits")
            if bool(info & 1) == valid:
                bad.append(f"Invalid Battery Reference {info & 1}")
            if not info & 1 and ref < 4 and not info & 2:
                bad.append("a valid battery not present")
            if info & 1 and info & 2:
                bad.append("an invalid reference with a battery present")
            if info & 2 and (info >> 2) & 3 == 3:
                bad.append("Battery Charging Status 11b")
            if not info & 2 and (info >> 2) & 3:
                bad.append("Battery Charging Status with no battery")
        if bad:
            out.append(F(P + "#4", ans.t, f"Battery_Status {ref} 0x{w:08x}: " + ", ".join(bad)))
    return out


def port3_2(case, source):
    return port3_1(case, source, (8,), "PORT3.2")


def port3_3(case, source, refs=range(8), test="PORT3.3"):
    """Get_Battery_Cap, Battery Cap Ref 0..7 (PORT3.3) or 8 (PORT3.4)."""
    P = "TEST.PD.PROT." + test
    n, out = caps_ext(case, source, P + "#1")
    for ref in refs:
        ans, _ = ask(case, source, "Get_Battery_Cap", pd.ext_objects([ref]), ext=True)
        if test == "PORT3.3" and vif_batteries(case) and not is_(ans, "Battery_Capabilities"):
            out.append(F(P + "#2", ans.t if ans else 0, f"{named(ans)} to Get_Battery_Cap {ref}, the VIF has "
                         "batteries"))
            continue
        if not is_(ans, "Not_Supported", "Battery_Capabilities"):
            out.append(F(P + "#2", ans.t if ans else 0, f"{named(ans)} to Get_Battery_Cap {ref}"))
            continue
        if ans.name != "Battery_Capabilities":
            continue
        d, bad = pd.bcdb(ans.data_block), []
        invalid = test == "PORT3.4" or not battery_valid(case, n, ref)
        if bool(d["type"] & 1) != invalid:
            bad.append(f"Invalid Battery Reference {d['type'] & 1}")
        if d["type"] & 0xFE:
            bad.append("Battery Type reserved bits")
        if invalid and (d["vid"], d["pid"]) != (0xFFFF, 0):
            bad.append(f"VID 0x{d['vid']:04x} PID 0x{d['pid']:04x} for an invalid reference")
        if bad:
            out.append(F(P + "#3", ans.t, f"Battery_Capabilities {ref}: " + ", ".join(bad)))
    return out


def port3_4(case, source):
    return port3_3(case, source, (8,), "PORT3.4")


def port3_5(case, source):
    ans, _ = ask(case, source, "Get_Country_Codes")
    if not is_(ans, "Not_Supported", "Country_Codes"):
        return [F("TEST.PD.PROT.PORT3.5#1", ans.t if ans else 0, f"{named(ans)} to Get_Country_Codes")]
    if ans.name == "Country_Codes":
        b, size = ans.data_block, ans.ext_header & 0x1FF
        if not b or b[0] != size // 2 - 1 or any(not 65 <= c <= 90 for c in b[2:]):
            return [F("TEST.PD.PROT.PORT3.5#2", ans.t, f"CCDB {b.hex()} (Data Size {size})")]
    return []


def port3_6(case, source):
    ans, _ = ask(case, source, "Get_Country_Codes")
    if not is_(ans, "Not_Supported", "Country_Codes"):
        return [F("TEST.PD.PROT.PORT3.6#1", ans.t if ans else 0, f"{named(ans)} to Get_Country_Codes")]
    out = []
    if ans.name == "Country_Codes":
        b = ans.data_block
        for i in range(2, len(b) - 1, 2):
            code = b[i] << 8 | b[i + 1]
            info, _ = ask(case, source, "Get_Country_Info", [code << 16])
            if not is_(info, "Country_Info"):
                out.append(F("TEST.PD.PROT.PORT3.6#2", info.t if info else 0, f"{named(info)} to Get_Country_Info"))
            elif (info.data_block[0] << 8 | info.data_block[1]) != code or any(info.data_block[2:4]):
                out.append(F("TEST.PD.PROT.PORT3.6#3", info.t, f"CIDB {info.data_block.hex()}"))
    return out


def mfr_info_check(case, source, target, ref, test):
    """Get_Manufacturer_Info: ALL3.2 (the port), ALL3.3/3.4 (an invalid
    target or reference)."""
    P = "TEST.PD.PROT." + test
    ans, _ = ask(case, source, "Get_Manufacturer_Info", pd.ext_objects([target, ref]), ext=True)
    if test == "ALL3.2":
        want = "Manufacturer_Info" if case.vif.get("Manufacturer_Info_Supported_Port") else "Not_Supported"
        if not is_(ans, want):
            return [F(P + "#2", ans.t if ans else 0, f"{named(ans)} to Get_Manufacturer_Info, want {want}")]
        if ans.name == "Manufacturer_Info":
            d = pd.mfr_info(ans.data_block)
            vid, pid = case.vif.get("Manufacturer_Info_VID_Port"), case.vif.get("Manufacturer_Info_PID_Port")
            if (d["vid"], d["pid"]) != (vid, pid):
                return [F(P + "#3", ans.t, f"VID {d['vid']} PID {d['pid']}, the VIF says {vid:#06x} {pid:#06x}")]
        return []
    if not is_(ans, "Not_Supported", "Manufacturer_Info"):
        return [F(P + "#2", ans.t if ans else 0, f"{named(ans)} to Get_Manufacturer_Info {target}/{ref}")]
    if ans.name == "Manufacturer_Info":
        d = pd.mfr_info(ans.data_block)
        if d["string"] != "Not Supported" or not d["nul"] or (d["vid"], d["pid"]) != (0xFFFF, 0):
            return [F(P + "#3", ans.t, f"Manufacturer_Info {ans.data_block!r}")]
    return []


def all3_2(case, source):
    return mfr_info_check(case, source, 0, 0, "ALL3.2")


def all3_3(case, source):
    return mfr_info_check(case, source, 2, 0, "ALL3.3")


def all3_4(case, source):
    return mfr_info_check(case, source, 1, 8, "ALL3.4")


def all3_7(case, source):
    ans, _ = ask(case, source, "Security_Request", pd.ext_objects([0x01, 0x81, 0x00, 0x00]), ext=True)
    if case.vif.get("Security_Msgs_Supported_SOP"):
        return [] if is_(ans, "Security_Response") else [
            F("TEST.PD.PROT.ALL3.7#2", ans.t if ans else 0, f"{named(ans)} to Security_Request")]
    return [] if is_(ans, "Not_Supported") else [
        F("TEST.PD.PROT.ALL3.7#1", ans.t if ans else 0, f"{named(ans)} to Security_Request, the VIF has none")]


def all3_8(case, source):
    ans, _ = ask(case, source, "Get_Revision")
    if not is_(ans, "Revision"):
        return [F("TEST.PD.PROT.ALL3.8#1", ans.t if ans else 0, f"{named(ans)} to Get_Revision")]
    v = case.vif.get
    want = (v("PD_Spec_Revision_Major") << 28 | v("PD_Spec_Revision_Minor") << 24 | v("PD_Spec_Version_Major") << 20
            | v("PD_Spec_Version_Minor") << 16)
    got = ans.objects[0] if ans.objects else None
    if ans.ndo != 1 or got != want:
        return [F("TEST.PD.PROT.ALL3.8#2", ans.t, f"RMDO {got}, {ans.ndo} objects; want {want:#010x}")]
    return []


def alert(case, source, word, ok_names, window, check):
    """An Alert; the UUT may answer with one of ok_names within `window` us,
    or with nothing; Not_Supported only without a PPS APDO in the VIF."""
    if not source:
        case.sink_tx_ng()
    ans, fr = ask(case, source, "Alert", [word], timeout=window / 1e6 + 0.01)
    if not source:
        case.tester.set("rp", "3.0")  # SinkTxOK
    al = first(fr, "partner", "Alert")
    case.emu.run(0.2)
    if ans is None or al is None or ans.t - al.end > window or ans.name in ok_names:
        return []
    if ans.name == "Not_Supported" and not apdo_in_vif(case, source):
        return []
    return [F(check, ans.t, f"{ans.name} to Alert 0x{word:08x}" + (", a PPS APDO in the VIF"
                                                                  if ans.name == "Not_Supported" else ""))]


def ext_alert(case, source, ext_type, check):
    """SRC3.15/SNK3.9: Alert with an Extended Alert Event; Not_Supported or
    Get_Status ends it, else the UUT must take a new negotiation."""
    if not source:
        case.sink_tx_ng()
    ans, fr = ask(case, source, "Alert", [1 << 31 | ext_type], timeout=T["tSenderResponse"][1] / 1e6)
    if not source:
        case.emu.run(T["tSrcHoldsBus"] / 1e6)
        case.tester.set("rp", "3.0")
    if is_(ans, "Not_Supported", "Get_Status"):
        case.emu.run(0.2)
        return []
    case.emu.run(0.05)
    m = case.tester.trace.mark()
    if source:
        case.tester.set("rdo", hex(pd.rdo_fixed(1, 100, no_suspend=True)))
        case.tester.send("Request")
        fr = case.until(m, "uut", "PS_RDY", 0.6)
        req = first(fr, "partner", "Request")
        a = case.answer(fr, req) if req else None
        ok, what = is_(a, "Accept", "Wait"), f"{named(a)} to the Request after the Alert"
    else:
        case.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500, drp=True, unconstrained=True)))
        case.tester.send("Source_Capabilities")
        fr = case.until(m, "uut", "Request", 0.2)
        a = first(fr, "uut", "Request")
        ok, what = a is not None, "no Request to Source_Capabilities after the Alert"
    case.emu.run(0.5)
    return [] if ok else [F(check, a.t if a else 0, what)]


def sido_problems(vif, objs, caps):
    """TEST.PD.PROT.SRC3.14 #1/#4/#6 (the rules for non-EPR ports) on the
    Source_Info objects; caps: the contract's Source_Capabilities (words)."""
    if len(objs) != 2:
        return [f"{len(objs)} data objects"]
    s1, s2 = objs
    typ, bad = vif.get("Port_Managed_Guaranteed_Type", 0), []
    if s1 >> 31 != typ or s2 >> 31 != typ:
        bad.append(f"Port Type {s1 >> 31}/{s2 >> 31}, the VIF says {typ}")
    dps = s2 >> 30 & 1
    if dps and s2 >> 31:
        bad.append("DPS Port with Port Type 1")
    if dps != bool(vif.get("DPS_Supported")):
        bad.append(f"DPS Port {dps}")
    if s1 >> 24 & 0x7F or s2 >> 18 & 0xFFF:
        bad.append("reserved bits")
    mx, present, reported = s1 >> 16 & 0xFF, s1 >> 8 & 0xFF, s1 & 0xFF
    if mx != vif.get("PD_Power_As_Source", 0) // 1000:
        bad.append(f"Port Maximum PDP {mx} W, the VIF says {vif.get('PD_Power_As_Source', 0) // 1000}")
    if present > mx:
        bad.append(f"Port Present PDP {present} W above the maximum")
    fixed = [pd.pdo(w) for w in caps if pd.pdo(w)["kind"] == "fixed"]
    top = max(fixed, key=lambda p: p["mv"]) if fixed else None
    pdp = top["mv"] * top["ma"] // 1000000 if top else None
    if reported > mx or reported != pdp:
        bad.append(f"Port Reported PDP {reported} W, the contract's capabilities give {pdp}")
    guaranteed = s2 & 0x1FF
    if guaranteed != vif.get("PD_Power_As_Source_Guaranteed", 0) // 1000:
        bad.append(f"Port Guaranteed PDP {guaranteed} W, the VIF says "
                   f"{vif.get('PD_Power_As_Source_Guaranteed', 0) // 1000}")
    if typ == 1 and (mx != present or (s2 >> 9 & 0x1FF) != guaranteed or (pdp or 0) < guaranteed):
        bad.append("a guaranteed port's PDPs differ")
    return bad



def _src3_3(case, source):
    ans, _ = ask(case, source, "Get_Source_Cap_Extended")
    return [] if is_(ans, "Not_Supported", "Source_Capabilities_Extended") else [
        F("TEST.PD.PROT.SRC3.3#1", ans.t if ans else 0, f"{named(ans)} to Get_Source_Cap_Extended")]


def _snk3_1(case, source):
    case.sink_tx_ng()
    ans, _ = ask(case, source, "Get_Source_Cap_Extended")
    return [] if is_(ans, "Not_Supported", "Source_Capabilities_Extended") else [
        F("TEST.PD.PROT.SNK3.1#1", ans.t if ans else 0, f"{named(ans)} to Get_Source_Cap_Extended")]


def _src3_12(case, source):
    ans, fr = ask(case, source, "FR_Swap")
    if case.vif.get("FR_Swap_Reqd_Type_C_Current_As_Initial_Source", 0) == 0:
        return [] if is_(ans, "Not_Supported") else [
            F("TEST.PD.PROT.SRC3.12#1", ans.t if ans else 0, f"{named(ans)} to FR_Swap, the port has no FR_Swap")]
    hr = first(fr, "uut", "Hard_Reset")
    return [] if hr else [F("TEST.PD.PROT.SRC3.12#1", 0, "no Hard Reset to FR_Swap without signalling")]


# PD3 tests that run in both roles: name -> fn(case, source)
PD3_BOTH = {"ALL3.2": all3_2, "ALL3.3": all3_3, "ALL3.4": all3_4, "ALL3.7": all3_7, "ALL3.8": all3_8,
            "PORT3.1": port3_1, "PORT3.2": port3_2, "PORT3.3": port3_3, "PORT3.4": port3_4,
            "PORT3.5": port3_5, "PORT3.6": port3_6}
PD3_SRC = {"SRC3.3": _src3_3, "SRC3.12": _src3_12, "SRC3.14": "src3_14",
           "SRC3.4": lambda c, s: alert(c, s, 1 << 29, ("Get_Status",), T["tSenderResponse"][0],
                                        "TEST.PD.PROT.SRC3.4#1"),
           "SRC3.5": lambda c, s: alert(c, s, 1 << 25 | 1 << 20, ("Get_Status", "Get_Battery_Status"),
                                        T["tCtsAfterLastPoint"], "TEST.PD.PROT.SRC3.5#2"),
           "SRC3.15": lambda c, s: ext_alert(c, s, 4, "TEST.PD.PROT.SRC3.15#1"),
           **{k + "/src": v for k, v in PD3_BOTH.items()}}
PD3_SNK = {"SNK3.1": _snk3_1, "SNK3.6": "snk3_6",
           "SNK3.2": lambda c, s: alert(c, s, 1 << 27, ("Get_Status",), T["tReceiverResponse"],
                                        "TEST.PD.PROT.SNK3.2#1"),
           "SNK3.3": lambda c, s: alert(c, s, 1 << 25 | 1 << 20, ("Get_Battery_Status",), T["tReceiverResponse"],
                                        "TEST.PD.PROT.SNK3.3#1"),
           "SNK3.9": lambda c, s: ext_alert(c, s, 1, "TEST.PD.PROT.SNK3.9#1"),
           **{k + "/snk": v for k, v in PD3_BOTH.items()}}
FULL_SET.update(PD3_SRC, PD3_SNK)


def _src3_14(self):
    """Get_Source_Info after three bring-ups: Ra, a 5 A cable, a cable that
    does not answer (all three alike here: the UUT never powers the cable)."""
    out = []
    for i, (fmt, info) in enumerate((("#2", "#1"), ("#3", "#4"), ("#5", "#6"))):
        if i:
            self.tester.set("partner", "none")
            self.emu.run(0.7)
        self.tester.set("cable_ma", 5000 if i == 1 else 3000)
        fails, mark = self.tester.bring_up_source_uut(self.REV)
        out += fails
        caps = self.tester.trace.frames(mark, "uut", "Source_Capabilities")
        ans, _ = ask(self, True, "Get_Source_Info")
        P = "TEST.PD.PROT.SRC3.14"
        if not is_(ans, "Source_Info"):
            out.append(F(P + fmt, ans.t if ans else 0, f"{named(ans)} to Get_Source_Info (Has_Invariant_PDOs "
                         f"{self.vif.get('Has_Invariant_PDOs')})"))
        else:
            bad = sido_problems(self.vif, ans.objects, caps[-1].objects if caps else [])
            if bad:
                out.append(F(P + info, ans.t, "Source_Info " + " ".join(f"{w:08x}" for w in ans.objects) + ": "
                             + ", ".join(bad)))
        self.emu.run(0.1)
        out += self.checks(mark)
    return out


UutSourceTest.src3_14 = _src3_14


@with_gaps
class UutSinkTest(CtsCase):
    """The UUT as the sink."""

    ROLE = "sink"
    SCENARIOS = {"BU.2": "bu2", "SNK.3": "snk3", "SNK.4": "snk4", "SNK.5": "snk5", "SNK.6": "snk6",
                 "SNK.7": "snk7", "SNK.8": "snk8", "SNK.9": "snk9", "SNK.12": "snk12", "SNK.13": "snk13",
                 "SNK.14": "snk14", "SNK3.4": "snk3_4",
                 "SNK.1": "snk1", "SNK.2": "snk2", "SNK.10": "snk10", "SNK.11": "snk11",
                 "ALL.1/snk": "all1", "ALL.2/snk": "all2", "ALL.3/snk": "all3", "ALL.4/snk": "all4",
                 "ALL.5/snk": "all5", "ALL3.1/snk": "all3_1"}

    def bu2(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        return out + self.checks(mark)

    def _ask(self, msg, want, check):
        """BU.2, SinkTxNG, `msg` from the tester: `want` back."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        ans, _ = ask_sink_caps(self, None, 0.06, msg)
        if ans is None or ans.name != want:
            out.append(F(check, ans.t if ans else 0, f"{ans.name if ans else 'nothing'} to {msg}, PD_Port_Type "
                         "is DRP"))
        self.emu.run(0.1)
        return out + self.checks(mark)

    def snk1(self):
        return self._ask("Get_Sink_Cap", "Sink_Capabilities", "TEST.PD.PROT.SNK.1#1")

    def snk2(self):
        return self._ask("Get_Source_Cap", "Source_Capabilities", "TEST.PD.PROT.SNK.2#1")

    def snk10(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        out += dr_swaps(self, source=False)
        self.emu.run(0.2)
        return out + self.checks(mark)

    def snk11(self):
        """The tester (the VCONN source) sends VCONN_Swap with Ra on the
        UUT's non-CC line: the UUT takes VCONN; then gives it back."""
        P = "TEST.PD.PROT.SNK.11"
        self.tester.set("emarker", 1)
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()

        def done(fails):
            self.emu.run(0.2)
            return out + fails + self.checks(mark)

        ours, _, non_cc = vconn_at(self, mark, 10 ** 12)
        fails = [F(P + "#1", 0, f"the UUT's VCONN on (pins {ours}) before any swap")] if ours else []
        m = self.tester.trace.mark()
        ans, fr, f2 = swap_request(self, "VCONN_Swap", P + "#2", T["tVCONNSwapWait"])
        if f2:
            return done(fails + f2)
        f2, go = vconn_answer(self, ans, P + "#2", True, False)
        fails += f2
        if not go:
            return done(fails)
        self.tester.wait(m, lambda ev: first(self.frames_of(ev), "uut", "PS_RDY", ans.end) is not None, 0.25)
        ups = first(self.tester.trace.frames(m), "uut", "PS_RDY", ans.end)
        if ups is None:
            return done(fails + [F(P + "#3", ans.end, "no PS_RDY after the Accept")])
        ours, _, non_cc = vconn_at(self, mark, ups.t)
        if not ours & non_cc:
            fails.append(F(P + "#4", ups.t, f"PS_RDY, the UUT's VCONN on pins {ours}, not the non-CC one"))
        self.emu.run(0.05)
        ans, fr, f5 = swap_request(self, "VCONN_Swap", P + "#5", T["tVCONNSwapWait"])
        if f5:
            return done(fails + f5)
        if ans is None or ans.name != "Accept":
            off = self.vif.get("VCONN_Swap_To_Off_Supported")
            if self.REV == 3 or off:
                fails.append(F(P + "#5", ans.t if ans else 0, f"{ans.name if ans else 'nothing'} to VCONN_Swap, "
                               f"VCONN_Swap_To_Off_Supported is {'YES' if off else 'NO'}"))
            return done(fails)
        fr = self.until(m, "partner", "PS_RDY", 0.1, after=ans.end)
        ps = first(fr, "partner", "PS_RDY", ans.end)
        g = goodcrc_to(fr, ps) if ps else None
        if g is None:
            return done(fails + [F(P + "#6", ans.end, "no PS_RDY of the tester's through")])
        self.emu.run(T["tVCONNSourceOff"] / 1e6 + 0.01)
        ours, _, _ = vconn_at(self, mark, g.end + T["tVCONNSourceOff"])
        if ours:
            fails.append(F(P + "#6", g.end, f"the UUT's VCONN still on (pins {ours}) tVCONNSourceOff after PS_RDY"))
        return done(fails)

    def snk4(self):
        """Hard Reset, VBUS cycled, no capabilities: the UUT's Hard Reset
        within tTypeCSinkWaitCap of vSafe5V (a warning in the CTS)."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        m = self.tester.trace.mark()
        self.tester.fault("tx:Source_Capabilities:skip")
        self.tester.send("Hard_Reset")
        fr = self.until(m, "uut", "Hard_Reset", 2.0)
        ours = first(fr, "partner", "Hard_Reset")
        hr = first(fr, "uut", "Hard_Reset")
        low = next((e["t"] for e in self.tester.trace.events(m) if isinstance(e, dict) and e["ev"] == "vbus"
                    and e["mv"] <= pd.V_SAFE0V_MAX), None)
        up = self.vbus_up(m, low) if low is not None else None
        if ours is None or up is None or hr is None:
            out.append(F("TEST.PD.PROT.SNK.4#1", 0, f"Hard Reset sent {ours is not None}, VBUS back {up}, "
                         f"the UUT's Hard Reset {hr.t if hr else None}"))
        elif not T["tTypeCSinkWaitCap"][0] <= hr.t - up <= T["tTypeCSinkWaitCap"][1]:
            out.append(F("TEST.PD.PROT.SNK.4#1", hr.t, f"Hard Reset {ms(hr.t - up)} after vSafe5V"))
        self.tester.fault("clear")
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def _new_caps(self, *rules):
        """From a contract: SinkTxNG, one PDO 5 V 500 mA source only, the
        rules; the partner sends its capabilities again."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500)))
        for r in rules:
            self.tester.fault(r)
        m = self.tester.trace.mark()
        self.tester.send("Source_Capabilities")
        return out, mark, m

    def snk6(self):
        """No answer to the Request: the UUT's Hard Reset."""
        out, mark, m = self._new_caps("rx:Request:ignore:1")
        fr = self.until(m, "uut", "Hard_Reset", 0.3)
        req = first(fr, "uut", "Request")
        if req is None:
            return out + [F("TEST.PD.PROT.SNK.6#1", 0, "no Request")]
        g = goodcrc_to(fr, req)
        hr = first(fr, "uut", "Hard_Reset", req.end)
        if g is None or hr is None:
            out.append(F("TEST.PD.PROT.SNK.6#1", req.end, "no Hard Reset"))
        elif not T["tSenderResponse"][0] <= hr.end - g.end <= T["tSenderResponse"][1] + T["tSendHardReset"]:
            out.append(F("TEST.PD.PROT.SNK.6#1", hr.t, f"Hard Reset {ms(hr.end - g.end)} after the GoodCRC "
                         "to the Request"))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def snk7(self):
        """Accept, no PS_RDY: the UUT's Hard Reset after tPSTransition."""
        out, mark, m = self._new_caps("tx:PS_RDY:skip:1")
        fr = self.until(m, "uut", "Hard_Reset", 0.8)
        req = first(fr, "uut", "Request")
        if req is None:
            return out + [F("TEST.PD.PROT.SNK.7#1", 0, "no Request")]
        acc = first(fr, "partner", "Accept", req.end)
        g = goodcrc_to(fr, acc) if acc else None
        hr = first(fr, "uut", "Hard_Reset", req.end)
        if g is None or hr is None:
            out.append(F("TEST.PD.PROT.SNK.7#2", req.end, "no Hard Reset"))
        elif not T["tPSTransition"][0] <= hr.t - g.end <= T["tPSTransition"][1]:
            out.append(F("TEST.PD.PROT.SNK.7#2", hr.t, f"Hard Reset {ms(hr.t - g.end)} after the GoodCRC to the "
                         "Accept"))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def snk3_4(self):
        """SinkTxNG, Get_Sink_Cap, no GoodCRC to the Sink_Capabilities:
        Soft_Reset all the same."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        self.tester.fault(f"rx:Sink_Capabilities:no_goodcrc:{self.n_retry}")
        m = self.tester.trace.mark()
        self.tester.send("Get_Sink_Cap")
        fr = self.until(m, "uut", "Soft_Reset", 0.3)
        caps = first(fr, "uut", "Sink_Capabilities")
        soft = first(fr, "uut", "Soft_Reset")
        if caps is None or soft is None:
            return out + [F("TEST.PD.PROT.SNK3.4#1", 0, "no Sink_Capabilities, or no Soft_Reset after them")]
        last = sends_of(fr, caps)[-1]
        if soft.end - last.end > T["tReceive"][1] + T["tSoftReset"]:
            out.append(F("TEST.PD.PROT.SNK3.4#1", soft.t, f"Soft_Reset {ms(soft.end - last.end)} after the last "
                         "Sink_Capabilities"))
        self.emu.run(0.3)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#1",))

    def _hard_reset_late_caps(self, *rules, **settings):
        """BU.2, then a Hard Reset; Rp default, one PDO 5 V 500 mA source
        only, the capabilities just before tTypeCSinkWaitCap min after
        vSafe5V. Returns (failures, mark, m)."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.tester.set("rp", "default")
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500)))
        self.tester.set("t_first_caps_us", T["tTypeCSinkWaitCap"][0] - 10 * pd.MS)
        for name, value in settings.items():
            self.tester.set(name, value)
        for r in rules:
            self.tester.fault(r)
        m = self.tester.trace.mark()
        self.tester.send("Hard_Reset")
        return out, mark, m

    def snk3(self):
        """Capabilities just before tTypeCSinkWaitCap min after a Hard
        Reset: no Hard Reset from the UUT, a Request."""
        out, mark, m = self._hard_reset_late_caps(t_caps_retry_us=T["tTypeCSendSourceCap"][0])
        fr = self.until(m, "uut", "Request", 2.0)
        hr = first(fr, "uut", "Hard_Reset")
        if hr is not None:
            out.append(F("TEST.PD.PROT.SNK.3#1", hr.t, "the UUT sent Hard Reset"))
        if first(fr, "uut", "Request") is None:
            out.append(F("TEST.PD.PROT.SNK.3#2", 0, "no Request"))
        self.tester.wait(m, lambda ev: pd.Tester._contract(self.frames_of(ev)), 1.0)
        return out + self.checks(mark)

    def snk5(self):
        """Accept at tCtsSrcAccept after the GoodCRC to the Request: no Hard
        Reset within tCtsSenderResponse."""
        out, mark, m = self._new_caps(f"rx:Request:send=answer@{self.t_cts_src_accept - 1100}:1")
        fr = self.until(m, "uut", "Hard_Reset", 0.2)
        req = first(fr, "uut", "Request")
        if req is None:
            return out + [F("TEST.PD.PROT.SNK.5#1", 0, "no Request")]
        g = goodcrc_to(fr, req)
        hr = first(fr, "uut", "Hard_Reset", req.end)
        if hr is not None and g is not None and hr.t - g.end <= T["tCtsSenderResponse"]:
            out.append(F("TEST.PD.PROT.SNK.5#1", hr.t, f"Hard Reset {ms(hr.t - g.end)} after the GoodCRC to "
                         "the Request"))
        self.tester.wait(m, lambda ev: contract_after(ev, req.end), 1.0)
        return out + self.checks(mark)

    def snk8(self):
        """Get_Sink_Cap at tReceiverResponse instead of Accept: Soft_Reset,
        then a Request again."""
        out, mark, m = self._hard_reset_late_caps(f"rx:Request:send=Get_Sink_Cap@{T['tReceiverResponse']}:1")
        fr = self.until(m, "uut", "Soft_Reset", 2.0)
        req = first(fr, "uut", "Request")
        if req is None:
            return out + [F("TEST.PD.PROT.SNK.8#1", 0, "no Request")] + self.checks(mark, allow=("COMMON.CHECK.PD.5",))
        gsc = first(fr, "partner", "Get_Sink_Cap", req.end)
        g = goodcrc_to(fr, gsc) if gsc else None
        soft = first(fr, "uut", "Soft_Reset", req.end)
        if g is None or soft is None or soft.end - g.end > T["tProtErrSoftReset"]:
            out.append(F("TEST.PD.PROT.SNK.8#2", soft.t if soft else req.end, "no Soft_Reset within "
                         "tProtErrSoftReset of Get_Sink_Cap" + (f" ({ms(soft.end - g.end)})" if soft and g else "")))
            return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))
        fr = self.until(m, "uut", "Request", 1.0, after=soft.end)
        if first(fr, "uut", "Request", soft.end) is None:
            out.append(F("TEST.PD.PROT.SNK.8#3", soft.end, "no Request after the Soft_Reset"))
        self.tester.wait(m, lambda ev: contract_after(ev, soft.end), 1.0)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#1",))

    def snk9(self):
        """Get_Sink_Cap at tSrcTransReq after the Accept instead of PS_RDY:
        Hard Reset within tCtsHardReset."""
        out, mark, m = self._hard_reset_late_caps("tx:PS_RDY:replace=Get_Sink_Cap:1", t_ps_rdy_us=T["tSrcTransReq"])
        fr = self.until(m, "uut", "Hard_Reset", 2.5, after=self.tester.trace.frames(m)[0].end
                        if self.tester.trace.frames(m) else 0)
        req = first(fr, "uut", "Request")
        if req is None:
            return out + [F("TEST.PD.PROT.SNK.9#1", 0, "no Request")] + self.checks(mark, allow=("COMMON.CHECK.PD.5",))
        gsc = first(fr, "partner", "Get_Sink_Cap", req.end)
        g = goodcrc_to(fr, gsc) if gsc else None
        hr = first(fr, "uut", "Hard_Reset", req.end)
        if g is None or hr is None or hr.end - g.end > T["tCtsHardReset"]:
            out.append(F("TEST.PD.PROT.SNK.9#2", hr.t if hr else req.end, "no Hard Reset within tCtsHardReset of "
                         "Get_Sink_Cap in the transition" + (f" ({ms(hr.end - g.end)})" if hr and g else "")))
        self.emu.run(1.0)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))

    def _uut_accepts_pr_swap(self, fr, prefix):
        prs = first(fr, "partner", "PR_Swap")
        ans = self.answer(fr, prs) if prs else None
        if ans is None or ans.name != "Accept":
            return [F(prefix + "#1", ans.t if ans else 0, f"{ans.name if ans else 'no answer'} to PR_Swap, "
                      "Accepts_PR_Swap_As_Snk is YES")], None
        return [], ans

    def snk12(self):
        """PR_Swap, VBUS off, the tester keeps Rp and sends no PS_RDY:
        Error Recovery between tPSSourceOff min and max."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        self.tester.set("t_prs_vbus_off_us", T["tSrcTransition"][1])
        self.tester.fault("tx:PS_RDY:skip:1")
        m = self.tester.trace.mark()
        self.tester.send("PR_Swap")
        self.tester.wait(m, lambda ev: False, 1.2)
        fr = self.tester.trace.frames(m)
        fails, acc = self._uut_accepts_pr_swap(fr, "TEST.PD.PROT.SNK.12")
        out += fails
        if acc is not None:
            g = goodcrc_to(fr, acc)
            er = self.error_recovery(m, acc.end)
            if g is None or er is None or not T["tPSSourceOff"][0] <= er - g.end <= T["tPSSourceOff"][1]:
                out.append(F("TEST.PD.PROT.SNK.12#2", er or acc.end, "no Error Recovery within tPSSourceOff of "
                             "the Accept" + (f" ({ms(er - g.end)})" if er and g else "")))
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))

    def snk13(self):
        """PR_Swap with the tester's PS_RDY at tPSSourceOff min: the UUT a
        source in time; then no Request to its capabilities: Hard Reset."""
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.sink_tx_ng()
        self.tester.set("t_prs_vbus_off_us", T["tSrcTransition"][1])
        self.tester.set("t_prs_ps_rdy_us", T["tPSSourceOff"][0])
        m = self.tester.trace.mark()
        self.tester.send("PR_Swap")
        fr = self.until(m, "partner", "Request", 2.0)
        fails, acc = self._uut_accepts_pr_swap(fr, "TEST.PD.PROT.SNK.13")
        out += fails
        if acc is None:
            return out + self.checks(mark)
        tps = first(fr, "partner", "PS_RDY", acc.end)
        g = goodcrc_to(fr, tps) if tps else None
        ups = first(fr, "uut", "PS_RDY", tps.end) if tps else None
        on = next((e["t"] for e in self.vbus_events(m, tps.end if tps else 0) if e["mv"] >= pd.V_SAFE5V_MIN), None)
        if ups is None or on is None or ups.t < on:
            out.append(F("TEST.PD.PROT.SNK.13#2", ups.t if ups else 0, "no PS_RDY after vSafe5V"))
        elif g is None or ups.t - g.end > T["tPSSourceOn"][0]:
            out.append(F("TEST.PD.PROT.SNK.13#3", ups.t, f"PS_RDY {ms(ups.t - g.end) if g else '?'} after the "
                         "tester's PS_RDY"))
        caps = first(fr, "uut", "Source_Capabilities", ups.end) if ups else None
        gu = goodcrc_to(fr, ups) if ups else None
        if caps is None or gu is None or caps.t - gu.end < T["tSwapSourceStart"]:
            out.append(F("TEST.PD.PROT.SNK.13#4", caps.t if caps else 0, "no Source_Capabilities after "
                         "tSwapSourceStart"))
            return out + self.checks(mark)
        self.tester.wait(m, lambda ev: contract_after(ev, caps.end), 1.0)
        self.emu.run(0.2)
        self.tester.fault("rx:Source_Capabilities:ignore:1")
        m2 = self.tester.trace.mark()
        self.tester.send("Get_Source_Cap")
        fr = self.until(m2, "uut", "Hard_Reset", 0.3)
        caps = first(fr, "uut", "Source_Capabilities")
        if caps is None:
            out.append(F("TEST.PD.PROT.SNK.13#5", 0, "no Source_Capabilities to Get_Source_Cap"))
        else:
            out += self._hard_reset_after(fr, caps, "TEST.PD.PROT.SNK.13#6", T["tSendHardReset"])
        self.tester.fault("clear")
        self.emu.run(1.0)
        return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))

    def snk14(self):
        """Attach, VBUS, capabilities 1 ms later and every 150 ms: the UUT
        answers its first GoodCRC with a Request within tReceiverResponse."""
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500, unconstrained=True)))
        self.tester.set("t_first_caps_us", 1000)
        self.tester.set("t_ps_rdy_us", T["tSrcTransReq"])
        mark = self.tester.trace.mark()
        self.tester.set("partner", "src")
        self.tester.wait(mark, lambda ev: pd.Tester._contract(self.frames_of(ev)), 2.0)
        fr = self.tester.trace.frames(mark)
        out = []
        caps = next((f for f in fr if f.sender == "partner" and f.name == "Source_Capabilities"
                     and goodcrc_to(fr, f) is not None and goodcrc_to(fr, f).t - f.end < T["tCtsGoodCRC"]), None)
        g = goodcrc_to(fr, caps) if caps else None
        req = first(fr, "uut", "Request")
        if g is None or req is None or req.t - g.end > T["tReceiverResponse"]:
            out.append(F("TEST.PD.PROT.SNK.14#1", req.t if req else 0, "no Request within tReceiverResponse of "
                         "the UUT's first GoodCRC" + (f" ({ms(req.t - g.end)})" if req and g else "")))
        return out + self.checks(mark)

    def all1(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        return out + all1_after_bring_up(self, mark, source=False)

    def all3(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500)))
        return out + all34_after_bring_up(self, mark, source=False, reset="Soft_Reset")

    def all4(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500)))
        return out + all34_after_bring_up(self, mark, source=False, reset="Hard_Reset")

    def all5(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        return out + all5_after_bring_up(self, mark, source=False)

    def all2(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500)))  # source only, for the caps after Soft_Reset
        return out + all2_after_bring_up(self, mark, source=False)

    def all3_1(self):
        out, mark = self.tester.bring_up_sink_uut(self.REV)
        return out + all3_1_after_bring_up(self, mark, source=False)


def _scenario_test(name):
    def test(self):
        self.verify(name)
    return test


def _add_scenario_tests(cls):
    for name in cls.SCENARIOS:
        setattr(cls, "test_" + name.lower().replace(".", "_").replace("/", "_"), _scenario_test(name))


def _snk3_6(self):
    """Source_Capabilities with Specification Revision 11b from the start:
    the UUT's Request all the same (at its own revision)."""
    self.tester.set("rev", 4)
    self.tester.set("pdos", hex(pd.fixed_src_pdo(5000, 500, unconstrained=True)))
    mark = self.tester.trace.mark()
    self.tester.set("partner", "src")
    fr = self.until(mark, "uut", "Request", 2.0)
    out = [] if first(fr, "uut", "Request") else [F("TEST.PD.PROT.SNK3.6#1", 0, "no Request to Source_Capabilities "
                                                    "of revision 11b")]
    self.emu.run(0.3)
    return out + self.checks(mark)


UutSinkTest.snk3_6 = _snk3_6

# --- PPS (SRC3.7-3.10 after BU.4, SNK3.5 after BU.5) --------------------------

def run_to(case, t_us):
    """Runs until trace time t_us (no further if it has passed)."""
    case.emu.run(max(0.001, t_us / 1e6 - case.emu.now()))


def pps_bring_up(case):
    """COMMON.PROC.BU.4: BU.1 with a Request for the PPS APDO, 5 V 1 A.
    Returns (failures, mark, the APDO's position or None: no PPS, the test
    stops)."""
    vpos = next((i + 1 for i, w in enumerate(case.vif.src_caps) if pd.pdo(w)["kind"] == "pps"), 1)
    out, mark = case.tester.bring_up_source_uut(case.REV, pd.rdo_pps(vpos, 5000, 1000, no_suspend=True), "BU.4")
    caps = first(case.tester.trace.frames(mark), "uut", "Source_Capabilities")
    pos = next((i + 1 for i, w in enumerate(caps.objects) if pd.pdo(w)["kind"] == "pps"), None) if caps else None
    if pos is None:
        out.append(F("COMMON.PROC.BU.4", caps.t if caps else 0, "no PPS APDO in Source_Capabilities, the VIF has "
                     "one: the PPS test stops here"))
    return out, mark, pos


def pps_request(case, mark, rdo, test, n_txok, n_answer, n_ps_rdy):
    """The tester's Request (rdo) now: sent at SinkTxOK (n_txok), answered
    Accept, Reject (a warning: stop) or Wait (again every tSinkRequest),
    PS_RDY within tSrcTransReq (n_ps_rdy). Returns (failures, the UUT's
    GoodCRC to the last Request or None)."""
    P = "TEST.PD.PROT." + test
    out = []
    for _ in range(1 + pd.N["nCtsWaitCount"]):
        case.tester.set("rdo", hex(rdo))
        m = case.tester.trace.mark()
        case.tester.send("Request")
        fr = case.until(m, "uut", "PS_RDY", 0.6)
        req = first(fr, "partner", "Request")
        if req is None:
            return out + [F(P + n_txok, 0, "the tester could not send its Request")], None
        if "Rp-3.0A" not in (case.ours_at(mark, req.t) or []):
            out.append(F(P + n_txok, req.t, f"the UUT presents {case.ours_at(mark, req.t)}, not SinkTxOK"))
        ans = case.answer(fr, req)
        if not is_(ans, "Accept", "Reject", "Wait"):
            return out + [F(P + n_answer, ans.t if ans else req.end, f"{named(ans)} to the Request")], None
        if ans.name == "Reject":
            return out, None  # a warning in the CTS
        if ans.name == "Accept":
            g = goodcrc_to(fr, ans)
            ps = first(fr, "uut", "PS_RDY", ans.end)
            if g is None or ps is None or ps.t - g.end > T["tSrcTransReq"]:
                out.append(F(P + n_ps_rdy, ps.t if ps else ans.end, "no PS_RDY within tSrcTransReq of the Accept"))
            return out, goodcrc_to(fr, req)
        case.emu.run(T["tSinkRequest"] / 1e6)
    return out + [F(P + n_answer, 0, f"Wait {pd.N['nCtsWaitCount']} times")], None


def no_hard_reset(case, mark, after, until, check):
    hr = [f for f in case.tester.trace.frames(mark) if f.sender == "uut" and f.name == "Hard_Reset"
          and after <= f.t <= until]
    return [F(check, hr[0].t, f"Hard Reset {ms(hr[0].t - after)} after the GoodCRC to the Request")] if hr else []


def last_request_goodcrc(case, mark):
    fr = case.tester.trace.frames(mark)
    reqs = [f for f in fr if f.sender == "partner" and f.name == "Request"]
    return goodcrc_to(fr, reqs[-1]) if reqs else None


def _src3_7(self):
    out, mark, pos = pps_bring_up(self)
    if pos is None:
        return out + self.checks(mark)
    ans, _ = ask(self, True, "Get_PPS_Status")
    if not is_(ans, "PPS_Status"):
        return out + [F("TEST.PD.PROT.SRC3.7#1", ans.t if ans else 0, f"{named(ans)} to Get_PPS_Status")] \
            + self.checks(mark)
    b = bytes(ans.data_block) + bytes(4)
    mv, cur, flags = (b[0] | b[1] << 8), b[2], b[3]
    vbus = self.vbus_events(mark)
    actual = vbus[-1]["mv"] if vbus else 0
    bad = []
    if mv != 0xFFFF and abs(mv * 20 - actual) > actual * 3 // 100 + 20:
        bad.append(f"Output Voltage {mv * 20} mV, VBUS {actual} mV")
    if cur > 3 and cur != 0xFF:
        bad.append(f"Output Current 0x{cur:02x}")
    if flags & 1 or (flags >> 1) & 3 > 1 or flags & 0xF8:
        bad.append(f"Real Time Flags 0x{flags:02x}")
    if bad:
        out.append(F("TEST.PD.PROT.SRC3.7#2", ans.t, "PPSSDB: " + ", ".join(bad)))
    return out + self.checks(mark)


def _src3_8(self, fixed_after=False):
    """SRC3.8 (a second PPS Request at tPPSRequest) or SRC3.10 (a fixed one:
    the SourcePPSCommTimer stops)."""
    test = "SRC3.10" if fixed_after else "SRC3.8"
    P = "TEST.PD.PROT." + test
    out, mark, pos = pps_bring_up(self)
    if pos is None:
        return out + self.checks(mark)
    g = last_request_goodcrc(self, mark)
    run_to(self, g.end + T["tPPSRequest"])
    out += no_hard_reset(self, mark, g.end, g.end + T["tPPSRequest"], P + "#1")
    rdo = pd.rdo_fixed(1, 100, no_suspend=True) if fixed_after else pd.rdo_pps(pos, 5500, 1000, no_suspend=True)
    fails, g2 = (pps_request(self, mark, rdo, test, "#2", "#3", "#6") if fixed_after
                 else pps_request(self, mark, rdo, test, "#2", "#5", "#3"))
    out += fails
    if g2 is not None:
        span = T["tPPSTimeout"][1] + T["tCtsHardReset"] if fixed_after else T["tPPSRequest"]
        run_to(self, g2.end + span)
        out += no_hard_reset(self, mark, g2.end, g2.end + span, P + "#4")
    return out + self.checks(mark)


def _src3_9(self):
    """Three PPS Requests at tPPSRequest, then none: the UUT's Hard Reset
    within tPPSTimeout."""
    out, mark, pos = pps_bring_up(self)
    if pos is None:
        return out + self.checks(mark)
    for _ in range(3):
        g = last_request_goodcrc(self, mark)
        run_to(self, g.end + T["tPPSRequest"])
        fails, _ = pps_request(self, mark, pd.rdo_pps(pos, 5500, 1000, no_suspend=True), "SRC3.9", "#1", "#1", "#1")
        out += fails
    g = last_request_goodcrc(self, mark)
    run_to(self, g.end + T["tPPSTimeout"][1] + 0.01e6)
    hr = first(self.tester.trace.frames(mark), "uut", "Hard_Reset", g.end)
    lo, hi = T["tPPSTimeout"]
    if hr is None or not lo <= hr.t - g.end <= hi:
        out.append(F("TEST.PD.PROT.SRC3.9#2", hr.t if hr else g.end, "no Hard Reset within tPPSTimeout of the last "
                     "Request" + (f" ({ms(hr.t - g.end)})" if hr else "")))
    self.emu.run(1.5)
    return out + self.checks(mark, allow=("COMMON.CHECK.PD.5#2",))


def _snk3_5(self):
    """BU.5 (five PDOs, the last a PPS APDO 5-21 V 3 A); if the UUT asks for
    PPS within 5 s, its Requests keep coming within tPPSRequest, also
    through Waits."""
    P = "TEST.PD.PROT.SNK3.5"
    tst = self.tester
    pdos = [pd.fixed_src_pdo(5000, 3000, drp=True, unconstrained=True)] + [pd.fixed_src_pdo(v, 3000) for v in
                                                                           (9000, 15000, 20000)]
    pdos.append(pd.pps_apdo(5000, 21000, 3000))
    tst.set("rp", "3.0")
    tst.set("pdos", ",".join(hex(w) for w in pdos))
    mark = tst.trace.mark()
    tst.set("partner", "src")
    fr = self.until(mark, "uut", "Request", 2.0)
    out = [] if first(fr, "uut", "Request") else [F("COMMON.PROC.BU.5#1", 0, "no Request")]
    tst.wait(mark, lambda ev: any(f.sender == "uut" and f.name == "Request" and f.objects and f.objects[0] >> 28 == 5
                                  for f in self.frames_of(ev)), 5.5)
    fr = tst.trace.frames(mark)
    pps = [f for f in fr if f.sender == "uut" and f.name == "Request" and f.objects and f.objects[0] >> 28 == 5]
    if not pps:
        self.emu.run(0.5)
        return out + self.checks(mark)  # the sink does not ask for PPS: the test stops (CTS BU.5 step 11)
    run_to(self, pps[0].end + T["tSrcTransReq"] + T["tCtsAfterLastPoint"])

    def next_request(after_us):
        g = goodcrc_to(tst.trace.frames(mark), after_us)
        tst.wait(mark, lambda ev: first(self.frames_of(ev), "uut", "Request", after_us.end) is not None,
                 (g.end + T["tPPSRequest"]) / 1e6 - self.emu.now() + 0.02 if g else 0.1)
        nxt = first(tst.trace.frames(mark), "uut", "Request", after_us.end)
        ok = g is not None and nxt is not None and nxt.t - g.end <= T["tPPSRequest"]
        return nxt, ok, g

    nxt, ok, _ = next_request(pps[-1])
    if not ok:
        return out + [F(P + "#1", nxt.t if nxt else 0, "no Request within tPPSRequest")] + self.checks(mark)
    if nxt.objects[0] >> 28 != 5:
        out.append(F(P + "#2", nxt.t, f"Request for object {nxt.objects[0] >> 28}, the PPS APDO is 5"))
    # Waits for tPPSTimeout: no detach, Requests at least tSinkRequest apart after a Wait
    tst.fault("rx:Request:wait")
    t0 = nxt.end
    run_to(self, t0 + T["tPPSTimeout"][1])
    tst.fault("clear")
    fr = tst.trace.frames(mark)
    waits = [f for f in fr if f.sender == "partner" and f.name == "Wait" and f.t >= t0]
    for w in waits:
        again = first(fr, "uut", "Request", w.end)
        if again is not None and again.t - w.end < T["tSinkRequest"]:
            out.append(F(P + "#3", again.t, f"Request {ms(again.t - w.end)} after a Wait"))
            break
    if self.error_recovery(mark, t0) or any(e["ours"] == ["open", "open"] for e in tst.trace.events(mark)
                                            if isinstance(e, dict) and e["ev"] == "cc" and e["t"] >= t0):
        out.append(F(P + "#4", t0, "the UUT let go of Rd while its Requests got Wait"))
    last = [f for f in fr if f.sender == "uut" and f.name == "Request"][-1]
    nxt, ok, _ = next_request(last)
    if not ok:
        out.append(F(P + "#5", nxt.t if nxt else 0, "no Request within tPPSRequest after the Waits"))
    self.emu.run(0.3)
    return out + self.checks(mark)


UutSourceTest.src3_7 = _src3_7
UutSourceTest.src3_8 = _src3_8
UutSourceTest.src3_9 = _src3_9
UutSourceTest.src3_10 = lambda self: _src3_8(self, fixed_after=True)
UutSinkTest.snk3_5 = _snk3_5
PD3_SRC.update({"SRC3.7": "src3_7", "SRC3.8": "src3_8", "SRC3.9": "src3_9", "SRC3.10": "src3_10"})
PD3_SNK.update({"SNK3.5": "snk3_5"})
FULL_SET.update(PD3_SRC, PD3_SNK)


# --- chunking (ALL3.5, ALL3.6) -------------------------------------------------

def first_chunk(case, source):
    """The first chunk of a 260-byte extended message of type 11111b, bytes
    counting up; the UUT's answer (or None), the frames and the chunk."""
    objs = pd.ext_objects(bytes(range(26)), size=260)
    h = (0x1F | (not source) << 5 | pd.REV3 << 6 | (not source) << 8 | len(objs) << 12 | 1 << 15)
    m = case.tester.trace.mark()
    case.tester.send(",".join(hex(w) for w in [h, *objs]))
    case.tester.wait(m, lambda ev: any(f.sender == "uut" and f.name != "GoodCRC" for f in case.frames_of(ev)), 0.08)
    fr = case.tester.trace.frames(m)
    chunk = first(fr, "partner", "Extended_0x1F")
    return (case.answer(fr, chunk) if chunk else None), fr, chunk


def chunking(case, source, test):
    """ALL3.5 #2 / ALL3.6 #2: Not_Supported within tChunkingNotSupported
    when the port has no chunking, a chunk request within
    tChunkReceiverRequest when it has."""
    P = "TEST.PD.PROT." + test
    ans, fr, chunk = first_chunk(case, source)
    if chunk is None:
        return [F(P + "#2", 0, "the tester could not send the chunk")]
    has = bool(case.vif.get("Chunking_Implemented_SOP"))
    if is_(ans, "Not_Supported"):
        dt = ans.t - chunk.end
        lo, hi = T["tChunkingNotSupported"]
        if has or not lo <= dt <= hi:
            return [F(P + "#2", ans.t, f"Not_Supported {ms(dt)} after the chunk"
                      + (", the VIF has chunking" if has else ", tChunkingNotSupported is 40-50 ms"))]
        return []
    if ans is not None and ans.name == "Extended_0x1F" and ans.ext_header and ans.ext_header >> 10 & 1:
        if not has or ans.t - chunk.end > T["tChunkReceiverRequest"]:
            return [F(P + "#2", ans.t, "a chunk request" + ("" if has else ", the VIF has no chunking"))]
        return [F(P + "#2", ans.t, "a chunk request: the tester does not send further chunks yet")]
    return [F(P + "#2", ans.t if ans else chunk.end, f"{named(ans)} to the first chunk")]


PD3_BOTH_CHUNK = {"ALL3.5": lambda c, s: chunking(c, s, "ALL3.5"), "ALL3.6": lambda c, s: chunking(c, s, "ALL3.6")}
PD3_SRC.update({k + "/src": v for k, v in PD3_BOTH_CHUNK.items()})
PD3_SNK.update({k + "/snk": v for k, v in PD3_BOTH_CHUNK.items()})
FULL_SET.update(PD3_SRC, PD3_SNK)


# --- structured VDMs (CTS 5.5, 5.6) --------------------------------------------

VDM_ACK, VDM_NAK, VDM_BUSY = 1, 2, 3


def svdm(case, cmd, svid=0xFF00, ver=None, minor=0, pos=0):
    """A structured VDM header, a request; SVDM version 2.x at revision 3,
    1.0 at revision 2.0 unless `ver` (major field) is given."""
    ver = (1 if case.REV == 3 else 0) if ver is None else ver
    return svid << 16 | 1 << 15 | ver << 13 | minor << 11 | pos << 8 | cmd


def vdm_ask(case, source, hdr, vdos=(), timeout=0.06):
    """The tester's VDM; the UUT's answer (or None) and, if it is a VDM,
    its command type."""
    ans, fr = ask(case, source, "Vendor_Defined", [hdr, *vdos], timeout=timeout)
    kind = (ans.objects[0] >> 6) & 3 if is_(ans, "Vendor_Defined") and ans.objects else None
    return ans, kind, fr


def svdm_supported(case):
    v = case.vif.get
    return bool(v("Responds_To_Discov_SOP_UFP") or v("Responds_To_Discov_SOP_DFP") or v("Attempts_Discov_SOP"))


def id_problems(case, objs):
    """TEST.PD.VDM.SRC.1#3 / SNK.1#2: a Discover Identity ACK against the VIF."""
    v, bad = case.vif.get, []
    rev3 = case.REV == 3
    if len(objs) < 4:
        return [f"{len(objs)} objects"]
    idh, cert, prod = objs[1], objs[2], objs[3]
    ufp, dfp = v("Product_Type_UFP_SOP", 0), v("Product_Type_DFP_SOP", 0)
    want_n = (7 if ufp in (1, 2) and dfp in (1, 2, 3) else 5 if ufp or dfp else 4) if rev3 else (5 if ufp == 5 else 4)
    if len(objs) != want_n:
        bad.append(f"{len(objs)} objects, {want_n} expected")
    if len(objs) == 7 and objs[5]:
        bad.append("the pad VDO is not 0")
    if idh >> 31 != bool(v("Data_Capable_As_USB_Host_SOP")) or (idh >> 30 & 1) != bool(v("Data_Capable_As_USB_Device_SOP")):
        bad.append("USB host/device bits")
    if (idh >> 27 & 7) != ufp:
        bad.append(f"Product Type (UFP) {idh >> 27 & 7}, the VIF says {ufp}")
    if (idh >> 26 & 1) != bool(v("Modal_Operation_Supported_SOP")):
        bad.append("Modal Operation Supported")
    if rev3:
        if (idh >> 23 & 7) != dfp:
            bad.append(f"Product Type (DFP) {idh >> 23 & 7}, the VIF says {dfp}")
        if (idh >> 21 & 3) != v("ID_Header_Connector_Type_SOP", 0):
            bad.append("Connector Type")
        if idh >> 16 & 0x1F:
            bad.append("reserved bits 20..16")
    elif idh >> 16 & 0x3FF:
        bad.append("reserved bits 25..16")
    if idh & 0xFFFF != v("USB_VID_SOP"):
        bad.append(f"VID 0x{idh & 0xFFFF:04x}")
    if cert != v("XID_SOP", 0):
        bad.append(f"Cert Stat 0x{cert:08x}")
    if prod != (v("PID_SOP", 0) << 16 | v("bcdDevice_SOP", 0)):
        bad.append(f"Product VDO 0x{prod:08x}")
    return bad


def discover_identity(case, source, check_ack, check_fields):
    """Discover Identity (BUSY: again every tVDMBusy, nBusyCount times); the
    answer expected by Responds_To_Discov_SOP_DFP/UFP."""
    for _ in range(pd.N["nBusyCount"]):
        ans, kind, _ = vdm_ask(case, source, svdm(case, 1))
        if kind != VDM_BUSY:
            break
        case.emu.run(0.05)
    dfp = source  # no data role swap in these tests
    if case.REV == 2 and dfp:
        return [] if kind == VDM_NAK else [F(check_ack, ans.t if ans else 0, f"{named(ans)} (VDM {kind}) to "
                                             "Discover Identity, a DFP at revision 2.0 NAKs")]
    responds = case.vif.get("Responds_To_Discov_SOP_DFP" if dfp else "Responds_To_Discov_SOP_UFP")
    if kind == VDM_ACK:
        if not responds:
            return [F(check_ack, ans.t, "ACK to Discover Identity, Responds_To_Discov is NO")]
        bad = id_problems(case, ans.objects)
        return [F(check_fields, ans.t, "Discover Identity ACK: " + ", ".join(bad))] if bad else []
    return [F(check_ack, ans.t if ans else 0, f"{named(ans)} (VDM {kind}) to Discover Identity, "
              f"Responds_To_Discov is {'YES' if responds else 'NO'}")] if responds or kind != VDM_NAK else []


def attention(case, source, check):
    """An Attention: no answer within tCtsSenderResponse."""
    ans, _, fr = vdm_ask(case, source, svdm(case, 6, svid=0xFF01, pos=1), timeout=T["tCtsSenderResponse"] / 1e6)
    att = first(fr, "partner", "Vendor_Defined")
    if ans is not None and att is not None and ans.t - att.end <= T["tCtsSenderResponse"] and svdm_supported(case):
        return [F(check, ans.t, f"{ans.name} to Attention")]
    return []


def version_echo(case, source, test):
    """SRC.3 / SNK.8: Discover Identity at SVDM 1.0 (and 2.0 at revision 3):
    the answer uses the version it got."""
    out = []
    for i, (major, minor) in enumerate(((0, 0), (1, 0)) if case.REV == 3 else ((0, 0),)):
        ans, kind, _ = vdm_ask(case, source, svdm(case, 1, ver=major, minor=minor))
        check = f"TEST.PD.VDM.{test}#{i + 1}"
        if kind is None:
            if svdm_supported(case) or not (ans is None if case.REV == 2 else is_(ans, "Not_Supported")):
                out.append(F(check, ans.t if ans else 0, f"{named(ans)} to Discover Identity at SVDM {major + 1}.{minor}"))
            continue
        got = ans.objects[0] >> 11 & 0xF
        if got != (major << 2 | minor):
            out.append(F(check, ans.t, f"answer at SVDM {(got >> 2) + 1}.{got & 3}, asked at {major + 1}.{minor}"))
    return out


def _vdm_src1(case, source):
    return (discover_identity(case, source, "TEST.PD.VDM.SRC.1#" + ("2" if case.REV == 3 else "1"),
                              "TEST.PD.VDM.SRC.1#3") + attention(case, source, "TEST.PD.VDM.SRC.1#4"))


def _vdm_src2(case, source):
    ans, kind, _ = vdm_ask(case, source, svdm(case, 1, svid=0xEEEE))
    if kind != VDM_NAK or ans.objects[0] >> 16 != 0xEEEE:
        return [F("TEST.PD.VDM.SRC.2#1", ans.t if ans else 0, f"{named(ans)} (VDM {kind}) to Discover Identity "
                  "with SVID 0xEEEE, want a NAK with that SVID")]
    return []


def _discover_svids(case, source, check):
    """Discover SVIDs: NAK with no modal operation, ACK with it. Returns
    (failures, the ACK or None)."""
    for _ in range(pd.N["nBusyCount"]):
        ans, kind, _ = vdm_ask(case, source, svdm(case, 2))
        if kind != VDM_BUSY:
            break
        case.emu.run(0.05)
    modal = bool(case.vif.get("Modal_Operation_Supported_SOP"))
    if kind == VDM_NAK and not modal or kind == VDM_ACK and modal:
        return [], ans if kind == VDM_ACK else None
    return [F(check, ans.t if ans else 0, f"{named(ans)} (VDM {kind}) to Discover SVIDs, "
              f"Modal_Operation_Supported_SOP is {'YES' if modal else 'NO'}")], None


def _vdm_snk1(case, source):
    out = discover_identity(case, source, "TEST.PD.VDM.SNK.1#1", "TEST.PD.VDM.SNK.1#2")
    fails, ack = _discover_svids(case, source, "TEST.PD.VDM.SNK.1#3")
    out += fails
    if ack is not None:
        svids = [s for w in ack.objects[1:] for s in (w >> 16, w & 0xFFFF) if s]
        want = [s for s in (case.vif.get("SVID_SOP"),) if s]
        if not case.vif.get("Num_SVIDs_Min_SOP", 0) <= len(svids) <= case.vif.get("Num_SVIDs_Max_SOP", 0) \
                or svids != want:
            out.append(F("TEST.PD.VDM.SNK.1#4", ack.t, f"SVIDs {[hex(s) for s in svids]}"))
    return out + attention(case, source, "TEST.PD.VDM.SNK.1#7")


def _vdm_snk2(case, source):
    fails, ack = _discover_svids(case, source, "TEST.PD.VDM.SNK.2#1")
    if ack is None:
        return fails
    svid = ack.objects[1] >> 16 if len(ack.objects) > 1 else 0xFF01
    ans, kind, fr = vdm_ask(case, source, svdm(case, 5, svid=svid, pos=1))
    req = first(fr, "partner", "Vendor_Defined")
    g = goodcrc_to(fr, req) if req else None
    if kind != VDM_NAK or g is None or ans.t - g.end > 25 * pd.MS:
        fails.append(F("TEST.PD.VDM.SNK.2#2", ans.t if ans else 0, f"{named(ans)} (VDM {kind}) to Exit Mode "
                       "without entering, want a NAK within tVDMExitMode"))
    return fails


def _vdm_snk5(case, source):
    """DR_Swap in modal operation: runs to Discover SVIDs; the modal part
    needs Modal_Operation_Supported_SOP YES."""
    fails, _ = _discover_svids(case, source, "TEST.PD.VDM.SNK.5#1")
    return fails


def _vdm_snk6(case, source):
    ans, kind, _ = vdm_ask(case, source, svdm(case, 1, ver=3))
    if kind is None and svdm_supported(case):
        return [F("TEST.PD.VDM.SNK.6#1", ans.t if ans else 0, f"{named(ans)} to Discover Identity at SVDM version 3")]
    return []


def _vdm_snk7(case, source):
    ans, _, fr = vdm_ask(case, source, 0x12340000)  # unstructured, the tester's VID
    if case.REV == 3:
        ok = is_(ans, "Not_Supported")
    else:
        ok = ans is None
    return [] if ok else [F("TEST.PD.VDM.SNK.7#1", ans.t if ans else 0, f"{named(ans)} to an unstructured VDM, want "
                            + ("Not_Supported" if case.REV == 3 else "nothing"))]


VDM_SRC = {"VDM.SRC.1": _vdm_src1, "VDM.SRC.2": _vdm_src2,
           "VDM.SRC.3": lambda c, s: version_echo(c, s, "SRC.3")}
VDM_SNK = {"VDM.SNK.1": _vdm_snk1, "VDM.SNK.2": _vdm_snk2, "VDM.SNK.5": _vdm_snk5, "VDM.SNK.6": _vdm_snk6,
           "VDM.SNK.7": _vdm_snk7, "VDM.SNK.8": lambda c, s: version_echo(c, s, "SNK.8")}
PD3_SRC.update(VDM_SRC)
PD3_SNK.update(VDM_SNK)
FULL_SET.update(PD3_SRC, PD3_SNK)



# --- PHY: BIST (PD R3.2 6.4.3) ----------------------------------------------

BIST_CARRIER, BIST_TEST_DATA = 0x5 << 28, 0xA << 28
TEST_DATA = [0xA5A5A5A5 ^ (i * 0x01010101) for i in range(6)]  # BIST Test Data: the BDO and six objects


def send_bist(case, source, mode, objs=()):
    """The tester sends BIST on SOP; the frames from then on (after a few ms)."""
    m = case.tester.trace.mark()
    case.tester.send_msg("BIST", (mode, *objs), source=not source, dfp=not source)
    case.emu.run(0.005)
    return m


def _phy_all7(case, source):
    """TEST.PD.PHY.ALL.7: ten BIST Test Data on each SOP*; GoodCRC on SOP
    only (SOP_Capable), none on SOP'/SOP'' from a port that is not the
    VCONN source, none on the Debug ones."""
    vif, out = case.vif, []
    sop_got = 0
    for _ in range(10):
        m = send_bist(case, source, BIST_TEST_DATA, TEST_DATA)
        fr = case.tester.trace.frames(m)
        b = first(fr, "partner", "BIST")
        sop_got += b is not None and goodcrc_to(fr, b) is not None
    if vif.get("SOP_Capable") and sop_got < 10:
        out.append(F("TEST.PD.PHY.ALL.7#2", 0, f"GoodCRC to {sop_got} of 10 BIST Test Data on SOP"))
    if not vif.get("SOP_Capable") and sop_got:
        out.append(F("TEST.PD.PHY.ALL.7#1", 0, f"GoodCRC to {sop_got} BIST on SOP, SOP_Capable is NO"))
    for sop, field, port_check, cap_check in (("SOP1", "SOP_P_Capable", "#9", "#3"),
                                             ("SOP2", "SOP_PP_Capable", "#10", "#5"),
                                             ("SOP1_DBG", "SOP_P_Debug_Capable", None, "#7"),
                                             ("SOP2_DBG", "SOP_PP_Debug_Capable", None, "#8")):
        got = 0
        for i in range(10):
            h = pd.header("BIST", msg_id=i % 8, ndo=7)
            m = case.tester.trace.mark()
            case.tester.send(f"{sop}:" + ",".join(hex(w) for w in [h, BIST_TEST_DATA, *TEST_DATA]))
            case.emu.run(0.005)
            got += any(f.sender == "uut" and f.name == "GoodCRC" for f in case.tester.trace.frames(m, sop=sop))
        if not got:
            continue
        if not vif.get(field):
            out.append(F("TEST.PD.PHY.ALL.7" + cap_check, 0, f"GoodCRC to {got} BIST on {sop}, {field} is NO"))
        elif port_check and not vconn_at(case, case.bring_up_mark, 1 << 62)[0]:
            out.append(F("TEST.PD.PHY.ALL.7" + port_check, 0, f"GoodCRC to {got} BIST on {sop}: a port that is "
                         "not the VCONN source"))
    return out


def bist_events(case, mark):
    return [e for e in case.tester.trace.events(mark) if isinstance(e, dict) and e["ev"] == "bist"]


def _phy_all1(case, source):
    """TEST.PD.PHY.ALL.1, its BIST part: BIST Carrier Mode starts within
    tBISTCarrierMode of the GoodCRC and lasts tBISTContMode (#3). The bit
    rate (#1, #2) is the chip's."""
    P = "TEST.PD.PHY.ALL.1#3"
    m = send_bist(case, source, BIST_CARRIER)
    case.emu.run((T["tBISTCarrierMode"] + T["tBISTContMode"][1]) / 1e6 + 0.05)
    fr = case.tester.trace.frames(m)
    b = first(fr, "partner", "BIST")
    g = goodcrc_to(fr, b) if b else None
    if g is None:
        return [F(P, b.end if b else 0, "no GoodCRC to BIST Carrier Mode")]
    ev = bist_events(case, m)
    on = next((e["t"] for e in ev if e["on"]), None)
    off = next((e["t"] for e in ev if not e["on"] and on is not None and e["t"] >= on), None)
    if on is None or on - g.end > T["tBISTCarrierMode"]:
        return [F(P, g.end, "no BIST carrier within tBISTCarrierMode of the GoodCRC"
                  + (f" ({ms(on - g.end)})" if on else ""))]
    if off is None or not T["tBISTContMode"][0] <= off - on <= T["tBISTContMode"][1]:
        return [F(P, on, "the carrier lasts " + (ms(off - on) if off else "on") + ", not tBISTContMode")]
    return []


def uut_messages(case, mark):
    return [f for f in case.frames_of(case.tester.trace.events(mark)) if f.sender == "uut" and f.name != "GoodCRC"]


def vbus_removed(case, mark, source):
    """As the source, the UUT took VBUS below vSafe5V (a drop of the
    contract's 5 V) since mark."""
    return source and any(e["mv"] < pd.V_SAFE5V_MIN for e in case.vbus_events(mark))


def _phy_port1(case, source):
    """TEST.PD.PHY.PORT.1, its BIST part: in BIST Test Data mode the UUT
    ignores Cable Reset (#1) and Get_Sink_Cap (#2). The Hard Resets with
    spoilt K-codes are the chip's receiver: not sent."""
    out, P = [], "TEST.PD.PHY.PORT.1"
    send_bist(case, source, BIST_TEST_DATA, TEST_DATA)
    case.emu.run(T["tCtsBIST"] / 1e6)
    m = case.tester.trace.mark()
    case.tester.send("Cable_Reset")
    case.emu.run(1.5)
    msgs = uut_messages(case, m)
    if msgs or vbus_removed(case, m, source):
        out.append(F(P + "#1", msgs[0].t if msgs else 0, "after Cable Reset: "
                     + (f"the UUT sent {msgs[0].name}" if msgs else "VBUS removed")))
    m = case.tester.trace.mark()
    case.tester.send("Get_Sink_Cap")
    case.emu.run((T["tCtsSenderResponse"] + 5 * MS) / 1e6)
    msgs = uut_messages(case, m)
    if msgs:
        out.append(F(P + "#2", msgs[0].t, f"{msgs[0].name} to Get_Sink_Cap in BIST Test Data mode"))
    return out


PHY_SRC = {"PHY.PORT.1/src": _phy_port1}
PHY_SNK = {"PHY.ALL.1": _phy_all1, "PHY.ALL.7": _phy_all7, "PHY.PORT.1/snk": _phy_port1}


# --- power supply: PS.SRC.2, PS.SRC.5, PS.SNK.2 (CTS chapter 6) -------------
# VBUS is no electrical model here (a source steps at once): the slew rate
# checks (PS.SRC.2#4, #8, PS.SNK.2#7) are not made.

def vbus_at(vb, t):
    """VBUS (mV) at t from vbus events."""
    return next((e["mv"] for e in reversed(vb) if e["t"] <= t), 0)


def v_new(mv):
    return mv * 95 // 100, mv * 105 // 100


def v_valid(mv):
    lo, hi = v_new(mv)
    return lo - 500, hi + 500


def pdo_sequence(n):
    """Table 14: the transitions among n PDOs, 1-based (from, to)."""
    if n == 1:
        return [(1, 1)]
    out = []
    for k in range(2, n + 1):
        out.append((1, k))
        for j in range(k - 1, 1, -1):
            out += [(k, j), (j, k)]
        out.append((k, 1))
    return out


def ps_request(case, rdo, acc, ps):
    """The tester's Request (rdo): Wait again every tSinkRequest, then
    Accept (acc) and PS_RDY within tSrcTransReq (ps). (failures, (the
    tester's GoodCRC to the Accept, the PS_RDY) or None)."""
    for _ in range(1 + pd.N["nCtsWaitCount"]):
        case.tester.set("rdo", hex(rdo))
        m = case.tester.trace.mark()
        case.tester.send("Request")
        fr = case.until(m, "uut", "PS_RDY", 0.6)
        req = first(fr, "partner", "Request")
        if req is None:
            return [F(acc, 0, "the tester could not send its Request")], None
        ans = case.answer(fr, req)
        if is_(ans, "Wait"):
            case.emu.run(T["tSinkRequest"] / 1e6)
            continue
        if not is_(ans, "Accept"):
            return [F(acc, ans.t if ans else req.end, f"{named(ans)} to the Request")], None
        g = goodcrc_to(fr, ans)
        p = first(fr, "uut", "PS_RDY", ans.end)
        if g is None or p is None or p.t - g.end > T["tSrcTransReq"]:
            return [F(ps, ans.end, "no PS_RDY within tSrcTransReq of the Accept"
                      + (f" ({ms(p.t - g.end)})" if p and g else ""))], None
        return [], (g, p)
    return [F(acc, 0, f"Wait {1 + pd.N['nCtsWaitCount']} times")], None


def ps_vbus_checks(case, mark, g, p, old_mv, new_mv, ids, fixed=True):
    """The VBUS checks of a transition (d): it holds tSrcTransition min
    (ids["hold"], fixed only), reaches vNew by tSrcTransReq (ids["reach"]),
    stays in vValid once in it until tSrcReady max (ids["valid"]), is in
    vNew from then on for 100 ms (ids["new"]); no PS_RDY before vNew
    (ids["early"])."""
    case.emu.run((T["tSrcReady"] + 100 * MS) / 1e6 + 0.01)  # PS_RDY is after g
    vb = case.vbus_events(mark)
    out, lo, hi = [], *v_new(new_mv)
    vlo, vhi = v_valid(new_mv)
    olo, ohi = v_new(old_mv)
    win = [e for e in vb if g.end <= e["t"]]
    if "hold" in ids and fixed and old_mv != new_mv:
        moved = [e for e in win if e["t"] < g.end + T["tSrcTransition"][0] and not olo <= e["mv"] <= ohi]
        if moved or not olo <= vbus_at(vb, g.end) <= ohi:
            out.append(F(ids["hold"], moved[0]["t"] if moved else g.end, "VBUS left the starting voltage "
                         "before tSrcTransition min"))
    if "reach" in ids and not lo <= vbus_at(vb, g.end + T["tSrcTransReq"]) <= hi:
        out.append(F(ids["reach"], g.end, f"VBUS {vbus_at(vb, g.end + T['tSrcTransReq'])} mV tSrcTransReq after "
                     f"the Accept, want {new_mv}"))
    inside = next((e["t"] for e in win if vlo <= e["mv"] <= vhi), None)
    if inside is not None:
        out_v = [e for e in win if inside <= e["t"] <= g.end + T["tSrcReady"] and not vlo <= e["mv"] <= vhi]
        if out_v:
            out.append(F(ids["valid"], out_v[0]["t"], f"VBUS {out_v[0]['mv']} mV out of vValid of {new_mv} mV"))
    ready = g.end + T["tSrcReady"]
    bad = [e for e in win if ready < e["t"] <= ready + 100 * MS and not lo <= e["mv"] <= hi]
    if bad or not lo <= vbus_at(vb, ready) <= hi:
        out.append(F(ids["new"], ready, f"VBUS {vbus_at(vb, ready)} mV at tSrcReady max, want {new_mv} mV ±5 %"))
    if not lo <= vbus_at(vb, p.t) <= hi:
        out.append(F(ids["early"], p.t, f"PS_RDY at VBUS {vbus_at(vb, p.t)} mV, want {new_mv} mV ±5 %"))
    return out


def last_caps(case, mark):
    caps = [f for f in case.tester.trace.frames(mark) if f.sender == "uut" and f.name == "Source_Capabilities"]
    return caps[-1].objects if caps else []


def matches_vif(case, words):
    def key(w):
        return w & 0xC03FFFFF if w >> 30 == 0 else w
    return [key(w) for w in words] == [key(w) for w in case.vif.src_pdos]


def pd18_check(case, source, words, check):
    """COMMON.PROC.PD.18 Check 1/2 when the VIF's capabilities did not come:
    at revision 2.0 the test goes on; at 3 the PDP of `words` against the
    Source_Info Port Present PDP. Failures."""
    if case.REV == 2:
        return []
    ans, _ = ask(case, source, "Get_Source_Info")
    if not is_(ans, "Source_Info"):
        return [F(check, ans.t if ans else 0, f"{named(ans)} to Get_Source_Info (COMMON.PROC.PD.18 Check 1)")]
    pdp = max((d["mv"] * d["ma"] // 1_000_000 for d in map(pd.pdo, words) if d["kind"] == "fixed"), default=0)
    present = ans.objects[0] >> 8 & 0xFF
    if pdp < present:
        return [F(check, ans.t, f"the offered PDP {pdp} W is below the Port Present PDP {present} W")]
    return []


def ps_transitions(case, source, mark, ids, max_current):
    """PS.SRC.2 / PS.SNK.2 from a contract on PDO 1: the capability check
    (b or c, once, before the first transition), then the Table 14
    transitions with the checks of (d). ids: the check IDs."""
    out, words = [], last_caps(case, mark)
    if not words:
        return [F(ids["acc"], 0, "no Source_Capabilities")]
    vb = case.vbus_events(mark)
    if not (case.vif.get("Has_Invariant_PDOs") or matches_vif(case, words)):
        fails, done = ps_request(case, pd.rdo_fixed(1, 100, mismatch=True, no_suspend=True), ids["acc"], ids["ps"])
        if not done:
            return fails
        case.tester.set("snk_pdos", ",".join(hex(w) for w in case.vif.src_pdos))
        m = case.tester.trace.mark()
        case.tester.wait(m, lambda ev: any(f.sender == "uut" and f.name == "Source_Capabilities"
                                           and matches_vif(case, f.objects) for f in case.frames_of(ev)),
                         T["tCapabilitiesMismatchResponse"] / 1e6)
        new = last_caps(case, m)
        if new and matches_vif(case, new):
            words = new
            case.tester.wait(m, lambda ev: contract_after(ev, 0), 0.5)
        else:
            fails = pd18_check(case, source, new or words, ids["pd18"])
            if fails:
                return fails
            words = new or words
    pdos = [pd.pdo(w) for w in words]
    at_mv = 5000
    for a, b in pdo_sequence(len(pdos)):
        d = pdos[b - 1]
        if d["kind"] == "fixed":
            steps = [(pd.rdo_fixed(b, d["ma"] if max_current else 100, d["ma"] if max_current else 100,
                                   no_suspend=True), d["mv"], True)]
        elif d["kind"] == "pps":
            vs = [5000, 6000, 10000] if d["max_mv"] <= 11000 else [5000, 6000, 10000,
                                                                     20000 if d["max_mv"] >= 20000 else 15000]
            steps = [(pd.rdo_pps(b, v, 1000, no_suspend=True), v, i == 0)
                     for i, v in enumerate(v for v in vs if d["min_mv"] <= v <= d["max_mv"])]
        else:
            continue  # AVS: none in the VIF
        for rdo, mv, new_pdo in steps:
            m = case.tester.trace.mark()
            fails, done = ps_request(case, rdo, ids["acc2"], ids["ps2"])
            if not done:
                return out + fails
            out += ps_vbus_checks(case, mark, *done, at_mv, mv, ids, fixed=new_pdo)
            at_mv = mv
    return out


PS_SRC2 = {"acc": "TEST.PD.PS.SRC.2#1", "ps": "TEST.PD.PS.SRC.2#2", "acc2": "TEST.PD.PS.SRC.2#1",
           "ps2": "TEST.PD.PS.SRC.2#19", "hold": "TEST.PD.PS.SRC.2#3", "valid": "TEST.PD.PS.SRC.2#5",
           "new": "TEST.PD.PS.SRC.2#6", "early": "TEST.PD.PS.SRC.2#7", "pd18": "TEST.PD.PS.SRC.2#20"}
PS_SNK2 = {"acc": "TEST.PD.PS.SNK.2#11", "ps": "TEST.PD.PS.SNK.2#12", "acc2": "TEST.PD.PS.SNK.2#15",
           "ps2": "TEST.PD.PS.SNK.2#12", "reach": "TEST.PD.PS.SNK.2#6", "valid": "TEST.PD.PS.SNK.2#8",
           "new": "TEST.PD.PS.SNK.2#9", "early": "TEST.PD.PS.SNK.2#10", "pd18": "TEST.PD.PS.SNK.2#14"}


def _ps_src2(case, source):
    """TEST.PD.PS.SRC.2: the PDO transitions of the UUT as the source."""
    return ps_transitions(case, source, case.bring_up_mark, PS_SRC2, max_current=False)


def hard_reset_vbus(case, mv, ids):
    """The tester's Hard Reset from a contract at mv: VBUS valid for
    tPSHardReset min (ids[0]), [vSafe5V within tSafe5V (ids[1]) when mv is
    above 5 V], vSafe0V within tSafe0V of tPSHardReset max, back above
    vSafe0V after tSrcRecover, vSafe5V within tSrcTurnOn, Source_Capabilities
    within tFirstSourceCap."""
    ids = list(ids)
    m = case.tester.trace.mark()
    case.tester.send("Hard_Reset")
    hr_max = T["tPSHardReset"][1]
    case.until(m, "uut", "Source_Capabilities",
               (hr_max + T["tSafe0V"] + T["tSrcRecover"][1] + T["tSrcTurnOn"] + T["tFirstSourceCap"]) / 1e6 + 0.2)
    fr = case.tester.trace.frames(m)
    hr = first(fr, "partner", "Hard_Reset")
    if hr is None:
        return [F(ids[0], 0, "the tester could not send Hard Reset")]
    t0, vb, out = hr.end, case.vbus_events(m), []
    vlo, vhi = v_valid(mv)
    early = [e for e in vb if t0 <= e["t"] < t0 + T["tPSHardReset"][0] and not vlo <= e["mv"] <= vhi]
    if early:
        out.append(F(ids.pop(0), early[0]["t"], f"VBUS {early[0]['mv']} mV {ms(early[0]['t'] - t0)} after Hard "
                     "Reset, before tPSHardReset min"))
    else:
        ids.pop(0)
    if mv > 5000:
        c = ids.pop(0)
        t5 = next((e["t"] for e in vb if e["t"] >= t0 and e["mv"] <= pd.V_SAFE5V_MAX), None)
        if t5 is None or t5 - t0 > hr_max + T["tSafe5V"]:
            out.append(F(c, t5 or t0, "VBUS not at vSafe5V max within tSafe5V of tPSHardReset max"
                         + (f" ({ms(t5 - t0)})" if t5 else "")))
    c0, crec, con, ccaps = ids
    low = next((e["t"] for e in vb if e["t"] >= t0 and e["mv"] <= pd.V_SAFE0V_MAX), None)
    if low is None or low - t0 > hr_max + T["tSafe0V"]:
        return out + [F(c0, low or t0, "VBUS not at vSafe0V within tSafe0V of tPSHardReset max"
                        + (f" ({ms(low - t0)})" if low else ""))]
    rise = next((e["t"] for e in vb if e["t"] > low and e["mv"] > pd.V_SAFE0V_MAX), None)
    if rise is None or not T["tSrcRecover"][0] <= rise - low <= T["tSrcRecover"][1]:
        return out + [F(crec, rise or low, "VBUS back above vSafe0V " + (ms(rise - low) if rise else "never")
                        + " after vSafe0V, not within tSrcRecover")]
    on = next((e["t"] for e in vb if e["t"] >= rise and e["mv"] >= pd.V_SAFE5V_MIN), None)
    if on is None or on - rise > T["tSrcTurnOn"]:
        return out + [F(con, on or rise, "VBUS not at vSafe5V within tSrcTurnOn")]
    caps = first(fr, "uut", "Source_Capabilities", on)
    if caps is None or caps.t - on > T["tFirstSourceCap"]:
        out.append(F(ccaps, caps.t if caps else on, "no Source_Capabilities within tFirstSourceCap of vSafe5V"))
    return out


def ps_src5(self):
    """TEST.PD.PS.SRC.5: Hard Reset at 5 V, then at the highest fixed PDO."""
    P = "TEST.PD.PS.SRC.5"
    out, mark = self.tester.bring_up_source_uut(self.REV)
    words = last_caps(self, mark)
    out += hard_reset_vbus(self, 5000, [f"{P}#{i}" for i in (1, 2, 3, 4, 5)])
    out += self.checks(mark, allow=("COMMON.CHECK.PD.5",))
    fixed = [(i + 1, d) for i, d in enumerate(map(pd.pdo, words)) if d["kind"] == "fixed" and d["mv"] > 5000]
    if not fixed:
        return out
    self.tester.reset(self.REV)
    self.emu.run(0.5)
    pos, d = max(fixed, key=lambda x: x[1]["mv"])
    fails, mark = self.tester.bring_up_source_uut(self.REV, rdo=pd.rdo_fixed(pos, 100, no_suspend=True))
    up = next((e["t"] for e in self.vbus_events(mark) if v_new(d["mv"])[0] <= e["mv"]), None)
    if fails or up is None:
        return out + fails + [F(f"{P}#6", 0, f"no contract at {d['mv']} mV")]
    out += hard_reset_vbus(self, d["mv"], [f"{P}#{i}" for i in (7, 8, 9, 10, 11, 12)])
    return out + self.checks(mark, allow=("COMMON.CHECK.PD.5",))


def _ps_snk2(case, source):
    """TEST.PD.PS.SNK.2: PR_Swap to the UUT as the sink, its PS_RDY after
    vSafe5V and within tNewSrc; a contract; then the transitions."""
    P, tst = "TEST.PD.PS.SNK.2", case.tester
    tst.fault("rx:PR_Swap:reject")
    tst.set("t_prs_vbus_off_us", T["tSrcTransition"][1])
    tst.set("t_prs_ps_rdy_us", T["tPSSourceOff"][0])
    ans = None
    for _ in range(1 + pd.N["nCtsWaitCount"]):
        m = tst.trace.mark()
        tst.send("PR_Swap")
        tst.wait(m, lambda ev: any(f.sender == "uut" and f.name != "GoodCRC" for f in case.frames_of(ev)), 0.1)
        fr = tst.trace.frames(m)
        req = first(fr, "partner", "PR_Swap")
        ans = case.answer(fr, req) if req else None
        if not is_(ans, "Wait"):
            break
        case.emu.run((T["tPRSwapWait"] + T["tCtsWait"]) / 1e6)
    accepts = case.vif.get("Accepts_PR_Swap_As_Snk")
    if not is_(ans, "Accept"):
        return [F(P + "#1", ans.t if ans else 0, f"{named(ans)} to PR_Swap")] if accepts else []
    if not accepts or case.vif.get("PD_Port_Type") not in (2, 4):
        return [F(P + "#1", ans.t, "Accept to PR_Swap; the VIF does not allow it")]
    fr = case.until(m, "uut", "Source_Capabilities", 2.0)
    tps = first(fr, "partner", "PS_RDY", ans.end)
    g = goodcrc_to(fr, tps) if tps else None
    ups = first(fr, "uut", "PS_RDY", tps.end) if tps else None
    on = next((e["t"] for e in case.vbus_events(m, tps.end if tps else 0) if e["mv"] >= pd.V_SAFE5V_MIN), None)
    out = []
    if ups is None or on is None or ups.t < on:
        return [F(P + "#2", ups.t if ups else 0, "no PS_RDY after vSafe5V")]
    if g is None or ups.t - g.end > T["tNewSrc"]:
        out.append(F(P + "#3", ups.t, f"PS_RDY {ms(ups.t - g.end) if g else '?'} after the tester's PS_RDY, "
                     "not within tNewSrc"))
    caps = first(fr, "uut", "Source_Capabilities", ups.end)
    if caps is None or not tst.wait(m, lambda ev: contract_after(ev, caps.end), 1.0):
        return out + [F(P + "#11", caps.t if caps else 0, "no contract after the PR_Swap")]
    case.emu.run(0.1)
    return out + ps_transitions(case, True, m, PS_SNK2, max_current=False)


PS_SRC = {"PS.SRC.2": _ps_src2, "PS.SRC.5": "ps_src5"}
PS_SNK = {"PS.SNK.2": _ps_snk2}


def _add_pd3(cls, more):
    """The PD3 tests of the full set join the class (a function: no test
    class left in a module variable for unittest to find twice)."""
    cls.SCENARIOS.update(more)
    with_gaps(cls)


UutSourceTest.ps_src5 = ps_src5
PD3_SRC.update(PHY_SRC | PS_SRC)
PD3_SNK.update(PHY_SNK | PS_SNK)
FULL_SET.update(PD3_SRC, PD3_SNK)
_add_pd3(UutSourceTest, PD3_SRC)
_add_pd3(UutSinkTest, PD3_SNK)
_add_scenario_tests(UutSourceTest)
_add_scenario_tests(UutSinkTest)

REV3_ONLY = ("SRC3.", "SNK3.", "ALL3.", "PORT3.", "PHY.")


@full_only
@with_gaps
class UutSourceRev2Test(UutSourceTest):
    """The UUT as the source, the tester at PD revision 2.0 (Rev2Src)."""

    REV = 2
    TAG = "@rev2"
    SCENARIOS = {k: v for k, v in UutSourceTest.SCENARIOS.items() if not k.startswith(REV3_ONLY)}


@full_only
@with_gaps
class UutSinkRev2Test(UutSinkTest):
    """The UUT as the sink, the tester at PD revision 2.0 (Rev2Snk)."""

    REV = 2
    TAG = "@rev2"
    SCENARIOS = {k: v for k, v in UutSinkTest.SCENARIOS.items() if not k.startswith(REV3_ONLY)}


if __name__ == "__main__":
    unittest.main()
