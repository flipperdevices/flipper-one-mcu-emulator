# USB PD compliance: firmware gaps

Where the firmware falls short of the target port
([the VIF](../scripts/flipper-one/tests/flipper-one.vif.xml), see
[PD compliance](pd-compliance.md)). This list is kept in the emulator only;
the firmware's own issue lists do not carry it yet.

## Confirmed by the tests

Each line is a `GAPS` entry in `scripts/flipper-one/tests/test_cts.py` and
fails as expected in its `test_gap_*` test; when the test succeeds
unexpectedly, the firmware is fixed and both lines go.

| Gap | Firmware | Check | Test |
|---|---|---|---|
| Dual-Role Power, USB Communications and Dual-Role Data set in every source PDO, not only the first (PD R3.2 6.4.1.2.2) | `applications/services/pd/pd.c:448-449` | COMMON.CHECK.PD.7#5 | `test_gap_bu_1_pd_7_5` |
| Source PDOs 5, 9 and 12 V at 3 A (PDP 36 W) without 15 V, against the Power Rules | `pd.c:447-449` | COMMON.CHECK.PD.7#7 | `test_gap_bu_1_pd_7_7` |
| Source PDOs not the VIF's 5 V 3 A, 9 V 2.22 A, PPS 5-11 V 2.2 A (20 W) | `pd.c:447-449` | VIF.SrcPDOs | `test_gap_bu_1_vif_srcpdos` |

Seen on firmware 38c9afc, 2026-12-14.

## From the code, not yet checked by a test

From zlo/usb-controller, 2026-12-14; a test confirms or corrects each line.

| Gap | CTS it fails |
|---|---|
| Sink PDOs 5-15 V at 3 A exceed Snk_SPR_Maximum_PDP; no 20 V, no PPS APDO | COMMON.CHECK.PD.7 (sink), PROT.SNK.1 |
| PD R3.0 in headers, SCEDB of R3.0; no Get_Revision, no Source_Info | PROT.ALL3.8, PROT.SRC3.14, COMMON.CHECK.PD.11 |
| SCEDB VID/PID are the MCU's (0xF101) | COMMON.CHECK.PD.11 |
| Get_Sink_Cap_Extended, Get_Battery_Cap, Get_Battery_Status, Get_Manufacturer_Info answered Not_Supported | PROT.PORT3.1-3.4, PROT.ALL3.2-3.4 |
| A multi-chunk message gets Not_Supported at once, not after tChunkingNotSupported (to check) | PROT.ALL3.5, 3.6 |
| No PPS, as source or sink | PROT.SRC3.7-3.10, PROT.SNK3.5 |
| No VCONN source: VCONN_Swap rejected, no SOP'/SOP'' | PROT.SRC.8, PROT.SNK.11, PHY.ALL.7, VDM.SRC.1 |
| Structured VDMs NAKed: no identity, no DisplayPort discovery, entry or configuration | VDM.* |
| No BIST | PHY.ALL.1, PHY.PORT.1 |
| No Try.SNK: the role is what the chip's toggle settles on | (Type-C CTS) |
| Alert not handled | PROT.SRC3.4, 3.5, 3.15, PROT.SNK3.2, 3.3, 3.9 |
