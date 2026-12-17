# UCSI tests: firmware gaps

What the [UCSI tests](ucsi-compliance.md) find the firmware doing short of
the target. Each line is a `GAPS` entry in
`scripts/flipper-one/tests/ucsi/test_ucsi_cts.py` and fails as expected in its
`test_gap_*` test; when the test succeeds unexpectedly, the firmware is fixed
and both lines go.

| Gap | Firmware | Check |
|---|---|---|
| No Alternate Modes: the VIF's DisplayPort is not claimed, GET_ALTERNATE_MODES and GET_CAM_SUPPORTED are Not Supported, no mode with a DisplayPort monitor | `lib/usb/src/ucsi_ppm_cmd.c`, `ucsi_ppm_pe.c` (VDMs) | CAP.OPT.ALT_MODE_DETAILS, CAP.ALT_MODES, CMD.CONCAP.ALT_MODE, ALT.*, XPORT.CONNECTOR.GET_ALTERNATE_MODES, GET_CAM_SUPPORTED, LINUX.INIT.ALTMODES |
| No PPS: the VIF's source and sink APDOs are missing from our PDO lists | `applications/services/pd/pd.c` | XPORT.MESSAGE_IN.GET_PDOS.SOURCE, .SINK, LINUX.INIT.PDOS |
| The partner's PDOs the firmware never received (its sink PDOs; its source PDOs while we are the source): an Error (CC Communication), no Get_Sink_Cap or Get_Source_Cap | `ucsi_ppm_cmd.c` `handle_get_pdos` | CMD.GET_PDOS.PARTNER_SINK, CMD.GET_PDOS.PARTNER_SOURCE, LINUX.*.GET_PDOS:ECOMM, LINUX.SOURCE.PDOS |
| CCI is served byte by byte from an image the PD worker updates in between: a read can mix two values (Command Completed with the old Data Length) | `applications/services/i2c_intercom/i2c_registers.c` (regions), `lib/usb_v2/src/usb_pd.c` | XPORT.CCI_TEAR |

Seen on firmware 1252798, 2026-12-17.
