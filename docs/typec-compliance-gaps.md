# USB Type-C functional tests: firmware gaps

What the [Type-C functional tests](typec-compliance.md) find the firmware
doing short of the target port (the VIF). Each line is a `GAPS` entry in
`scripts/flipper-one/tests/test_typec_cts.py` and fails as expected in its
`test_gap_*` test; when the test succeeds unexpectedly, the firmware is
fixed and both lines go.

| Gap | Firmware | Check | Test |
|---|---|---|---|
| Rp default lets the charger draw 500 mA, not the 150 mA of an unconfigured USB 3 device | `lib/usb/src/ucsi_ppm_tc.c:84` | TD.4.10.1.V.2, V.3, V.5, V.6, V.11; TD.4.7.1.V.4, TD.4.7.2.V.4, TD.4.10.2.V.31 | `test_gap_td_4_10_1_4_10_1_v_2` and the like |
| The Rp level applies at once on attach, not after tPDDebounce in PowerDefault.UFP | `ucsi_ppm_tc.c` | TD.4.10.1.V.12, V.16 | `test_gap_td_4_10_1_4_10_1_v_12`, `_16` |
| No Try.SNK: Attached.SRC straight after AttachWait.SRC | `ucsi_ppm_tc.c` | TD.4.7.5.V.4; TD.4.7.2.V.1, V.20, TD.4.7.3.V.4, TD.4.7.4.V.3, TD.4.7.6.V.2, TD.4.8.3.V.2 | `test_gap_td_4_7_5_4_7_5_v_4` and the like |
| No VCONN to the cable as the source | `ucsi_ppm_tc.c` | TD.4.7.5.V.12, TD.4.8.3.V.8, TD.4.9.3.V.6, TD.4.9.4.V.2 | `test_gap_td_4_7_5_4_7_5_v_12` and the like |
| VCONN_Swap gets a Reject | `ucsi_ppm_pe.c` (VCONN_Swap) | TD.4.9.4.V.7, TD.4.10.5.V.3 | `test_gap_td_4_9_4_4_9_4_v_7`, `test_gap_td_4_10_5_4_10_5_v_3` |
| Rp 1.5 A until a contract; the 5 V PDO says 3 A, so Rp 3.0 A from the attach | `ucsi_ppm_phy.c` `rp_current_to_field` callers | TD.4.9.2.V.4, TD.4.8.3.V.6 | `test_gap_td_4_9_2_4_9_2_v_4`, `test_gap_td_4_8_3_4_8_3_v_6` |
| Discover Identity gets a NAK (every structured VDM does) | `ucsi_ppm_pe.c` `pe_reply_vdm_nak` | TD.4.7.1.V.11, TD.4.7.2.V.9 | `test_gap_td_4_7_1_4_7_1_v_11` and the like |
| AttachWait.SRC: Rp on the detected CC only, not on both | `ucsi_ppm_tc.c` `tc_apply_attach_wait_config` | TD.4.7.2.V.16 | `test_gap_td_4_7_2_4_7_2_v_16` |
| Attached.SRC after tCCDebounce with the partner's VBUS still there: our VBUS on, no vSafe0V check | `ucsi_ppm_tc.c` `tc_try_commit_attached` | TD.4.7.2.V.17 | `test_gap_td_4_7_2_4_7_2_v_17` |
| No Discover Identity as the DFP: the firmware never starts one | `ucsi_ppm_pe.c` | TD.4.8.3.V.9 | `test_gap_td_4_8_3_4_8_3_v_9` |
| Rd on both CCs is taken for a sink: VBUS to a Debug Accessory (not a Debug Target in the VIF) | `ucsi_ppm_tc.c` | TD.4.8.2.V.3 | `test_gap_td_4_8_2_4_8_2_v_3` |
| The charger setup clears EN_EXTILIM (the ILIM pin's 440 mA) before it sets IINDPM: 0.1 ms at the POR 3 A, twice at boot | `lib/drivers/bq2579x/bq2579x.c` `bq2579x_load_default_config` | TD.4.11.2.V.5 | `test_gap_td_4_11_2_4_11_2_v_5` |

Seen on firmware 38c9afc, 2026-12-14 and 2026-12-15.
