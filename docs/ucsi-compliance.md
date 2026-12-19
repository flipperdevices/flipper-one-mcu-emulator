# UCSI tests

`scripts/flipper-one/tests/ucsi/test_ucsi_cts.py` checks the MCU's UCSI 3.0 PPM
from the host's side, over the I2C slave (0x69, the register file at 0x0500,
the interrupt register 0x0102, CPU_INTn on GPIO42), as Linux's `ucsi` driver
uses it (`drivers/usb/typec/ucsi/ucsi.c` with `ucsi_flipper_one.c`).
`test_ucsi.py` keeps the PD behaviour behind single commands; these tests
cover the interface itself. Gaps are listed in
[ucsi-compliance-gaps.md](ucsi-compliance-gaps.md).

Both files sit in `tests/ucsi/`, a run of their own: the main
`discover -s scripts/flipper-one/tests` does not go into it.

```sh
F1EMU_BUILD=<firmware>/build/f2-release \
    python3 -m unittest discover -s scripts/flipper-one/tests/ucsi -v
F1EMU_CTS=full ...    # every notification event, not only the core ones
```

## The target

The port of the [VIF](pd-compliance.md) (a DRP, USB 3.2 Gen 1, DisplayPort as
DFP_D) behind an honest PPM: GET_CAPABILITY and GET_CONNECTOR_CAPABILITY claim
what it does, it does what they claim, and the rest is Not Supported.

- Claimed: SET_CCOM, SET_POWER_LEVEL, Alternate Mode details (one mode,
  DisplayPort, VDO 0x1C46), PDO and cable details, the PD Reset and
  Negotiated Power Level notifications, USB PD, Type-C Current, power from
  VBUS; DRP, USB 2 and 3, Alternate Mode, both swaps.
- Not Supported and not claimed: SET_NEW_CAM (no Alternate Mode override,
  the PPM enters DisplayPort itself), GET_CAM_CS, GET_ATTENTION_VDO,
  GET_PD_MESSAGE, READ_POWER_LEVEL, CHUNKING_SUPPORT, SET_USB,
  GET_LPM_PPM_INFO, SET_RETIMER_MODE, LPM_FW_UPDATE_REQUEST, SECURITY_REQUEST.

## Scenarios

| Scenario | What |
|---|---|
| CMD.GET_CONNECTOR_CAPABILITY | every bit, and the partner's PD revision with a PD 3 source |
| CMD.SET_CCOM | Rd only, Rp only, DRP: what attaches to a source and to a sink |
| CMD.GET_CURRENT_CAM | 0xFF with nothing plugged |
| ALT.MODES | GET_ALTERNATE_MODES of the connector and of a DisplayPort monitor, GET_CAM_SUPPORTED, GET_CURRENT_CAM in the mode |
| CAP.GET_CAPABILITY | the claims above |
| UNSUP | each unsupported command: Not Supported alone, no data, no Error Information, not claimed |
| XPORT.CONNECTOR | connector 0 and 2 to every connector command: Error, Non-existent Connector |
| XPORT.PARAMETERS | parameters out of range, MESSAGE_OUT not whole PDOs or past their count: Error, Invalid Parameters, the PDOs kept |
| XPORT.MESSAGE_IN | Data Length of each command (GET_PDOS: the PDOs there are), one even-length read as Linux does, VERSION, CCI and MESSAGE_IN read only |
| XPORT.CONTROL | PPM_RESET twice, SET_NOTIFICATION_ENABLE over a pending Reset Completed (`ucsi_reset_ppm`), a command before the last one's ACK, CONTROL byte by byte |
| XPORT.BUSY | a command during a PR_Swap completes, or Busy until CANCEL |
| XPORT.INTERRUPT | GPIO42 and status 0x0000 follow 0x0102, read to clear; ACK_CC_CI interrupts; the mask 0x0182 |
| XPORT.CCI_TEAR | CCI read across its update, delay swept: never bytes of two values |
| NTFY.COMMAND, NTFY.RESET | bit 0 gates Command Completed; PPM_RESET turns notifications off |
| CMD.GET_PDOS | the partner's sink PDOs, as Linux asks for them |
| PWR.SINK_LIMIT.\<answer\> | Sink Caps under the contract's current: the charger keeps to them at once, the Request after Accepted, Rejected or held back by SinkTxNG |
| PWR.SINK_REQUEST | Wait to our Request: the same Request again after tSinkRequest, also with the same Sink Caps set again meanwhile |
| CMD.GET_PDOS_AS_SOURCE | the partner's source PDOs while we are the source: a list, empty for a sink-only partner |
| NTFY.\<event\> | attach as sink and source, detach, both swaps either way, renegotiation, Hard Reset, new Source_Capabilities, an Rp change: the change bit in GET_CONNECTOR_STATUS, the notification with that bit alone, nothing with none |

| LINUX.INIT | `ucsi_init` with nothing plugged: every command through, the port's PDOs and DisplayPort mode as the driver keeps them |
| LINUX.INIT_ATTACHED | `ucsi_init` with a source plugged: the partner, its PDOs |
| LINUX.SINK, LINUX.SOURCE | a partner plugged after init: the connector change work and the partner tasks (status, PDOs, cable, PD revision), then the detach |
| LINUX.SWAPS | `ucsi_dr_swap` and `ucsi_pr_swap` both ways, each finished by its notification |
| LINUX.RECOVERY | `ucsi_role_cmd` after a timeout (PPM_RESET, notifications, CONNECTOR_RESET), then the driver reloaded with the partner there |

LINUX scenarios drive `f1emu.ucsi_linux.Linux`: the command sequences of
`ucsi.c` (kernel 7.4) over CPU_INTn, 0x0000, 0x0102 and CCI as
`ucsi_flipper_one.c` reads them, the partner tasks one second after the
attach or after the contract's Power Operation Mode Change (`ucsi_pwr_opmode_change`). It follows the capabilities the PPM claims, so what is not claimed
shows as what Linux does not learn.

The core set runs attach, detach and our own swaps of NTFY; `F1EMU_CTS=full`
adds the rest. The helpers are `f1emu.Ucsi` (`control`, `capability_fields`,
`alternate_modes`, `int_line`, `mask_alert`), `f1emu.ucsi_linux` and `Emulator.pin`.
