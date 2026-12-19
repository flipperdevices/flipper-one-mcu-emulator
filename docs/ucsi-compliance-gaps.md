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
| The charger keeps the contract's current under lower Sink Caps until the source Accepts a new Request; Reject or SinkTxNG leave it over the limit | `lib/usb/src/ucsi_ppm_pe.c`, `ucsi_ppm_tc.c` (charger limit) | PWR.SINK_LIMIT.REJECT, .TXNG |
| The same Sink Caps set again while our Request is out: after Wait the Request goes again at once, not after tSinkRequest | `lib/usb/src/ucsi_ppm_pe.c` (SnkReselect) | PWR.SINK_REQUEST.WAIT |

Seen on firmware e480ea6, 2026-12-19.
