# USB PD compliance tests

The USB-IF Power Delivery Compliance Test Specification (CTS, Q4 2026)
checks a port against its Vendor Info File (VIF). Here the tests of the CTS
that make sense in the emulator run against the firmware, with the partner
model (`rp2350_pd_partner.c`) as the tester.

The VIF, [flipper-one.vif.xml](../scripts/flipper-one/tests/flipper-one.vif.xml),
describes the Flipper One the product is to be, not what the firmware does
today. A test that fails for a feature the firmware lacks is listed under
[Gaps](#gaps) and marked as an expected failure, so the suite stays green;
the list is the firmware's backlog. When a gap is closed its test passes
unexpectedly, and the entry goes.

## The target port

DRP with Try.SNK, PD R3.1 v1.8, one fixed battery (2S1P).

- Source, a Managed Capability port of 20 W (less when hot or low): 5 V 3 A,
  9 V 2.22 A, PPS 5-11 V 2.2 A, as the Power Rules require for 20 W. Rp 1.5 A
  before a contract.
- Sink, about 20 W of charging, 12 V preferred: 5 V 3 A, 9 V 2.22 A,
  12 V 1.8 A, 15 V 1.66 A, 20 V 1.25 A, PPS 5-12 V 2 A; PDP 3/10/25 W
  (minimum, operational, maximum); runs from VBUS with an empty battery.
- PR_Swap accepted in both roles, DR_Swap both ways; the port never asks for
  a swap itself, only the OPM (Linux over UCSI) does.
- VCONN source, VCONN_Swap both ways, cable discovery on SOP' and SOP''.
- DisplayPort Alt Mode as DFP_D, pin assignments C, D and E; USB 2.0 and
  USB 3.2 Gen 1 as host and device under Linux.
- One PD identity for the product: VID 0x37C1, PID 0xF12F, the one Linux
  shows on USB (the MCU's own 0xF101 holds the data lines only until Linux
  boots). Manufacturer_Info: "Flipper One"; battery 0: 0/0, "663686-2S1P".
- Not supported: multi-chunk extended messages (Not_Supported after
  tChunkingNotSupported), unchunked extended messages, security messages,
  EPR, FR_Swap, USB4, Data_Reset.

Open: PD_Power_As_Source_Guaranteed is 7.5 W (the Rp level), to be confirmed.

## Which tests

A CTS test is taken when what it checks is a decision of the firmware: PE and
protocol layer timers and states, answers to messages, chip settings the
firmware makes, the order of VBUS actions. What the FUSB302 decides in
hardware (K-codes, CRC, the receiver, analog levels) would only test the chip
model. Tests run per role as the CTS says for a DRP: the tester as a source
(the UUT a sink) and as a sink (the UUT a source).

Core, run on every change (R3, straight cable):

| CTS | What |
|---|---|
| COMMON.PROC.BU.1, BU.2 | bring-up with its timing (tFirstSourceCap, tSrcTransReq, Wait) |
| PROT.ALL.1-5 | retries, a discarded message and Soft_Reset, Soft/Hard Reset, MessageID after resets, unrecognised messages |
| PROT.SRC.2-6, 9-11, 13; SRC3.1, 3.2, 3.6 | source PE: timers, bad Requests, AMS out of order, PR_Swap timers, SinkTxOK |
| PROT.SNK.3-9, 12-14; SNK3.4 | sink PE: SinkWaitCap and SenderResponse limits, PSTransition, AMS out of order, PR_Swap timers, GoodCRC at power-up |
| PROT.ALL3.1 | Get_Status |

Full, run before a pull request is merged (`F1EMU_CTS=full`): the core under
every CTS condition (Rev3, Rev2, flipped cable) and the rest:

| CTS | What |
|---|---|
| PROT.SRC.1, 7, 8, 12; SNK.1, 2, 10, 11 | capabilities, DR_Swap, VCONN_Swap |
| PROT.SRC3.3-3.5, 3.7-3.10, 3.12, 3.14, 3.15; SNK3.1-3.3, 3.5, 3.6, 3.9 | SCEDB, Alert, PPS both ways, FR_Swap without signalling, Source_Info, revision |
| PROT.ALL3.2-3.8, PORT3.1-3.6 | Manufacturer_Info, chunking, security, Get_Revision, battery, country |
| VDM.SRC.1-3, VDM.SNK.1, 2, 5-8 | discovery, DisplayPort entry, DR_Swap in modal operation, SVDM versions |
| PHY.ALL.7 (SOP' and SOP'' only), PHY.ALL.1 and PHY.PORT.1 (BIST only) | SOP* enables, BIST Carrier Mode 2 and Test Data |
| PS.SRC.2, 5; PS.SNK.2 | order and timing of VBUS steps, not levels or slopes |

Not taken:

- PHY.ALL.1, 2, 5, 9 (analog), PHY.ALL.3, 4, 6, 8 and the reset signals of
  PHY.PORT.1: the chip's receiver decides.
- PROT.SRC3.11, SNK3.7 (revision in GoodCRC): the chip takes the GoodCRC.
- PROT.PORT3.7: unchunked extended messages are not supported.
- PROT.SRC3.13: cable detection is needed above 3 A or 20 V only.
- PS.SRC.1, 4, PS.SNK.1, 3 (loads); the Capability Mismatch part of PS.SRC.4
  goes with the PROT tests.
- EPR, FRS, USB4, VDM.CBL (cable plugs).

The USB Type-C CTS (DRP toggling, Try.SNK, attach and detach timing) is a
separate specification and not covered here.

## Gaps

From the firmware's code (zlo/usb-controller, 2026-12-14), before the tests
exist; the tests confirm or correct each entry.

| Gap | CTS it fails |
|---|---|
| Source PDOs 5/9/12 V 3 A (36 W): 12 V is not allowed and 36 W needs 15 V by the Power Rules | COMMON.CHECK.PD.7, PROT.SRC.* |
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
