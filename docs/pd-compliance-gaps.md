# USB PD compliance: firmware gaps

Where the firmware falls short of the target port
([the VIF](../scripts/flipper-one/tests/flipper-one.vif.xml), see
[PD compliance](pd-compliance.md)). This list is kept in the emulator only;
the firmware's own issue lists do not carry it yet.

## Confirmed by the tests

Each line is a `GAPS` entry in `scripts/flipper-one/tests/test_cts.py`: the
check (with the cause after `:` where one check covers several faults) and
every scenario that shows it. A scenario passes but for the entries that
name it; each named scenario has a `test_gap_*` that fails as expected
(the Test column names the first). When one succeeds unexpectedly, the
firmware no longer shows that fault there: the scenario leaves the entry.

| Gap | Firmware | Check | Test |
|---|---|---|---|
| Source PDOs the VIF's 5 V 3 A and 9 V 2.22 A without its PPS 5-11 V 2.2 A | `pd.c` PDOs | VIF.SrcPDOs | `test_gap_bu_1_vif_srcpdos` |
| With PDOs not the VIF's the full capability procedure is due; the tester does not run it yet either | `pd.c` PDOs | COMMON.PROC.PD.18 | `test_gap_src_4_proc_pd_18`; SRC.1, SRC.1@rev2 |
| Sink PDOs the VIF's fixed five without its PPS APDO | `pd.c` PDOs | COMMON.CHECK.PD.12#1:count | `test_gap_all_2_src_pd_12_1_count` and the like; the revision 3 scenarios that get the UUT's Sink_Capabilities (13) |
| Status carries the 6-byte data block of PD R3.0, R3.1 has 7 (Power State Change) | `ucsi_ppm_pe.c` `SDB_LEN_R30` | COMMON.CHECK.PD.10#1:data_size | `test_gap_all3_1_src_pd_10_1_data_size`; ALL3.1/snk |
| A GoodCRC with the wrong MessageID counts as delivered (the model's I_TXSENT takes any GoodCRC; the chip is not measured; the firmware does not check) | FUSB302 model / PRL | TEST.PD.PROT.ALL.1#10 | `test_gap_all_1_src_all_1_10`; ALL.1/snk, ALL.1/snk@rev2 |
| PR_Swap: PSSourceOffTimer out gives Hard Reset, not Error Recovery | `ucsi_ppm_pe.c`, PrSwapSnkWaitSourceOff | TEST.PD.PROT.SNK.12#2 | `test_gap_snk_12_snk_12_2` |
| VCONN_Swap always gets Reject: not implemented, the port never sources VCONN (full set) | `ucsi_ppm_pe.c` VCONN_Swap, `ucsi_ppm_phy.c` | TEST.PD.PROT.SRC.8#1, SNK.11#2 | `test_gap_src_8_src_8_1`, `test_gap_snk_11_snk_11_2` |
| The chip does not acknowledge Get_Source_Cap_Extended; the software GoodCRC comes ~460 us late (tTransmit 195 us) | FUSB302 (model item 1), `ucsi_ppm_prl.c` | COMMON.CHECK.PD.3#1 | `test_gap_src3_3_pd_3_1`; SNK3.1, PORT3.1-3.4/src |
| Source_Capabilities_Extended has 24 bytes, revision 3.1 has 25 | `ucsi_ppm_pe.c` `SCEDB_LEN_R30` | COMMON.CHECK.PD.10#1:data_size | `test_gap_src3_3_pd_10_1_data_size`; SNK3.1, PORT3.1-3.4/src |
| SCEDB SPR Source PDP 19 W, the VIF's 20 W: 9 V at 2.22 A truncated to whole watts | `ucsi_ppm_pe.c` `scedb_spr_pdp_watts` | COMMON.CHECK.PD.11#1:spr_pdp | `test_gap_src3_3_pd_11_1_spr_pdp`; SNK3.1, PORT3.1-3.4/src |
| Alert gets Not_Supported, though PPS (offered as a source, asked for as a sink) requires Alert | `ucsi_ppm_pe.c` | TEST.PD.PROT.SRC3.4#1, SRC3.5#2, SNK3.2#1, SNK3.3#1 | `test_gap_src3_4_src3_4_1` and the like |
| Get_Source_Info gets Not_Supported; PDOs that change (Has_Invariant_PDOs NO) require Source_Info | `ucsi_ppm_pe.c` | TEST.PD.PROT.SRC3.14#2, #3, #5 | `test_gap_src3_14_*` |
| Get_Manufacturer_Info gets Not_Supported; the VIF supports it | `ucsi_ppm_pe.c` | TEST.PD.PROT.ALL3.2#2 | `test_gap_all3_2_src_all3_2_2`; ALL3.2/snk |
| Get_Revision gets Not_Supported; revision 3.1 requires Revision | `ucsi_ppm_pe.c` | TEST.PD.PROT.ALL3.8#1 | `test_gap_all3_8_src_all3_8_1`; ALL3.8/snk |
| Get_Battery_Status and Get_Battery_Cap get Not_Supported though there is a battery | `ucsi_ppm_pe.c` | TEST.PD.PROT.PORT3.1#3, PORT3.2#3, PORT3.3#2 | `test_gap_port3_1_src_port3_1_3` and the like; the /snk ones too |
| Get_Sink_Cap_Extended gets Not_Supported; a port that can sink must answer it | `ucsi_ppm_pe.c` | TEST.PD.PROT.PORT3.1#1 to 3.4#1 | `test_gap_port3_1_snk_port3_1_1` and the like |
| No PPS APDO offered (the VIF has PPS 5-11 V): the PPS tests stop at the bring-up, unchecked past the UUT's capabilities | `pd.c` PDOs | COMMON.PROC.BU.4 | `test_gap_src3_7_proc_bu_4` and the like |
| Discover Identity gets a NAK (every structured VDM does), the VIF answers it as DFP and UFP | `ucsi_ppm_pe.c` `pe_reply_vdm_nak` | TEST.PD.VDM.SRC.1#2, SNK.1#1 | `test_gap_vdm_src_1_vdm_src_1_2`, `test_gap_vdm_snk_1_vdm_snk_1_1` |
| Attention gets a NAK; nothing answers Attention | `ucsi_ppm_pe.c` `pe_reply_vdm_nak` | TEST.PD.VDM.SRC.1#4, SNK.1#7 | `test_gap_vdm_src_1_vdm_src_1_4`, `test_gap_vdm_snk_1_vdm_snk_1_7` |
| Get_Source_Info gets Not_Supported, so with PDOs that are not the VIF's COMMON.PROC.PD.18 Check 1 fails and the PDO transitions are not reached | `ucsi_ppm_pe.c` | TEST.PD.PS.SRC.2#20, PS.SNK.2#14 | `test_gap_ps_src_2_ps_src_2_20`, `test_gap_ps_snk_2_ps_snk_2_14` |
| No BIST: no Carrier Mode 2, and after BIST Test Data messages are still answered | `ucsi_ppm_pe.c` | TEST.PD.PHY.ALL.1#3, PHY.PORT.1#2 | `test_gap_phy_all_1_phy_all_1_3`, `test_gap_phy_port_1_src_phy_port_1_2`, `_snk_` |

At revision 2.0 (`F1EMU_CTS=full`, scenario keys with `@rev2`):

| Gap | Firmware | Check | Test |
|---|---|---|---|
| Stepping down, VBUS is left to decay (BQ25798 VBUS_PD_EN off) and PS_RDY goes ~2 ms after the Accept: 5.3-5.5 V at tSrcReady | `applications/services/power/power.c` | TEST.PD.PS.SRC.2#6, #7, PS.SNK.2#6, #9, #10 | `test_gap_ps_src_2_rev2_ps_src_2_6` and the like |


Seen on firmware 22e6d4f, 2026-12-17.

## From the code, not yet checked by a test

From zlo/usb-controller, 2026-12-14; a test confirms or corrects each line.

| Gap | CTS it fails |
|---|---|
| PD R3.0 in headers, SCEDB of R3.0; no Get_Revision, no Source_Info | PROT.ALL3.8, PROT.SRC3.14, COMMON.CHECK.PD.11 |
| SCEDB VID/PID are the MCU's (0xF101) | COMMON.CHECK.PD.11 |
| Get_Sink_Cap_Extended, Get_Battery_Cap, Get_Battery_Status, Get_Manufacturer_Info answered Not_Supported | PROT.PORT3.1-3.4, PROT.ALL3.2-3.4 |
| A multi-chunk message gets Not_Supported at once, not after tChunkingNotSupported (to check) | PROT.ALL3.5, 3.6 |
| No PPS, as source or sink | PROT.SRC3.7-3.10, PROT.SNK3.5 |
| No VCONN source: VCONN_Swap rejected, no SOP'/SOP'' | PROT.SRC.8, PROT.SNK.11, VDM.SRC.1 |
| Structured VDMs NAKed: no identity, no DisplayPort discovery, entry or configuration | VDM.* |
| No Try.SNK: the role is what the chip's toggle settles on | (Type-C CTS) |
| Alert not handled | PROT.SRC3.4, 3.5, 3.15, PROT.SNK3.2, 3.3, 3.9 |
