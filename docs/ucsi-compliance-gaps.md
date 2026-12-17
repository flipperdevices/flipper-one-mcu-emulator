# UCSI tests: firmware gaps

What the [UCSI tests](ucsi-compliance.md) find the firmware doing short of
the target. Each line is a `GAPS` entry in
`scripts/flipper-one/tests/ucsi/test_ucsi_cts.py` and fails as expected in its
`test_gap_*` test; when the test succeeds unexpectedly, the firmware is fixed
and both lines go.

| Gap | Firmware | Check |
|---|---|---|
| SET_CCOM, GET_PDOS and GET_CABLE_PROPERTY work but are not claimed: Linux never reads a PDO or the cable | `applications/services/pd/pd.c` (the product config) | CAP.OPT.SET_CCOM, PDO_DETAILS, CABLE_DETAILS; LINUX.*.PDOS, LINUX.SINK.CABLE, LINUX.SOURCE.CABLE |
| The partner's sink PDOs: an Error (CC Communication), the firmware never sends Get_Sink_Cap | `ucsi_ppm_cmd.c` `handle_get_pdos` | CMD.GET_PDOS.PARTNER_SINK |
| PD Reset Complete and Negotiated Power Level Change are raised but not claimed; Type-C Current not claimed | `pd.c` | CAP.OPT.PD_RESET_NOTIFICATION, NEGOTIATED_POWER_LEVEL_CHANGE, CAP.ATTR.TYPEC_CURRENT |
| No Alternate Modes: the VIF's DisplayPort is not claimed, GET_ALTERNATE_MODES and GET_CAM_SUPPORTED are Not Supported, no mode with a DisplayPort monitor | `lib/usb/src/ucsi_ppm_cmd.c`, `ucsi_ppm_pe.c` (VDMs) | CAP.OPT.ALT_MODE_DETAILS, CAP.ALT_MODES, CMD.CONCAP.ALT_MODE, ALT.*, LINUX.INIT.ALTMODES, XPORT.CONNECTOR.GET_ALTERNATE_MODES, GET_CAM_SUPPORTED |
| USB3 not claimed in GET_CONNECTOR_CAPABILITY, the port is USB 3.2 Gen 1 | `pd.c` (`connector_usb3_capable`) | CMD.CONCAP.USB3 |
| Partner PD Revision always 0 | `ucsi_ppm_cmd.c` `handle_get_connector_capability` | CMD.CONCAP.PARTNER_PD_REV, LINUX.SINK.PD_REVISION, LINUX.SOURCE.PD_REVISION |
| The connector number is not checked | `ucsi_ppm_cmd.c`: GET_CONNECTOR_CAPABILITY, GET_CONNECTOR_STATUS, GET_PDOS, SET_UOR, SET_PDR, SET_CCOM, SET_POWER_LEVEL | XPORT.CONNECTOR.* |
| GET_PDOS pads with zero PDOs up to the count asked; Linux takes four for "read on" | `ucsi_ppm_cmd.c` `handle_get_pdos` | XPORT.MESSAGE_IN.GET_PDOS.SOURCE, .PARTNER |
| CCI is served byte by byte from an image the PD worker updates in between: a read can mix two values (Command Completed with the old Data Length) | `applications/services/i2c_intercom/i2c_registers.c` (regions), `lib/usb_v2/src/usb_pd.c` | XPORT.CCI_TEAR |
| The Connector Change Indicator goes into CCI with the notification off (after PPM_RESET too) | `ucsi_ppm_cmd.c` `ucsi_ppm_notify_connector_change` | NTFY.*.DISABLED:cci, NTFY.RESET:cci |
| New Source_Capabilities raise no Supported Provider Capabilities Change | `ucsi_ppm_pe.c` | NTFY.PARTNER_CAPS.CHANGE, .ENABLED |
| An Rp change of a Type-C source raises no Power Operation Mode Change (Type-C current is not reported at all, see `test_ucsi.py` `test_type_c_only_source`) | `ucsi_ppm_cmd.c` `handle_get_connector_status`, `ucsi_ppm_tc.c` | NTFY.RP_CHANGE.CHANGE, .ENABLED |

Seen on firmware 01fd7d3, 2026-12-17.
