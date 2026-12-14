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
| With PDOs not the VIF's the full capability procedure is due; the tester does not run it yet either | `pd.c:447-449` | COMMON.PROC.PD.18 | `test_gap_src_4_proc_pd_18` |
| A Request above the PDO's current gets Accept: the current is not checked | `lib/usb/src/ucsi_ppm_pe.c` `pe_src_handle_request` | TEST.PD.PROT.SRC.4#2 | `test_gap_src_4_src_4_2` |
| Source_Capabilities in answer to Get_Source_Cap start no SenderResponseTimer: no Request, no Hard Reset | `ucsi_ppm_pe.c`, SrcReady | TEST.PD.PROT.SRC.2#2 | `test_gap_src_2_src_2_2` |
| After acknowledged Source_Capabilities with no Request the port advertises again every 150 ms instead of a Hard Reset after tSenderResponse | `ucsi_ppm_pe.c` ~2069, SrcSendCapabilities | TEST.PD.PROT.SRC3.2#2 | `test_gap_src3_2_src3_2_2` |
| Sink PDOs 5, 9, 12, 15 V at 3 A: flags in every PDO, above Snk_SPR_Maximum_PDP, not the VIF's six (20 V and PPS missing) | `pd.c:452-455` | COMMON.CHECK.PD.12#1 | `test_gap_all_2_src_pd_12_1` |
| Status carries the 6-byte data block of PD R3.0, R3.1 has 7 (Power State Change) | `ucsi_ppm_pe.c` `SDB_LEN_R30` | COMMON.CHECK.PD.10#1 | `test_gap_all3_1_src_pd_10_1` |

A gap shows in every test that meets it (the PDO gaps in all source tests);
its own `test_gap_*` looks at the one scenario named.

Seen on firmware 38c9afc, 2026-12-14.

## From the code, not yet checked by a test

From zlo/usb-controller, 2026-12-14; a test confirms or corrects each line.

| Gap | CTS it fails |
|---|---|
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
