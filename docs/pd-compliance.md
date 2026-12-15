# USB PD compliance tests

The USB-IF Power Delivery Compliance Test Specification (CTS, Q4 2026)
checks a port against its Vendor Info File (VIF). Here the tests of the CTS
that make sense in the emulator run against the firmware, with the partner
model (`rp2350_pd_partner.c`) as the tester.

The VIF, [flipper-one.vif.xml](../scripts/flipper-one/tests/flipper-one.vif.xml),
describes the Flipper One the product is to be, not what the firmware does
today. A test that fails for a feature the firmware lacks is listed under
[gaps](pd-compliance-gaps.md) and marked as an expected failure, so the suite stays green;
the list is the firmware's backlog. When a gap is closed its test passes
unexpectedly, and the entry goes.

## The target port

DRP with Try.SNK, PD R3.1 v1.8, one fixed battery (2S1P).

- Source, a Managed Capability port of 20 W (less when hot or low): 5 V 3 A,
  9 V 2.22 A, PPS 5-11 V 2.2 A, as the Power Rules require for 20 W. 5 V 3 A
  is guaranteed: Rp 3.0 A from the attach (as the 5 V PDO says), down to
  1.5 A with new capabilities when hot or low.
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

Full, run before a pull request is merged (`F1EMU_CTS=full`): the core again
under Rev2 (flipped cable, CabFlipped, is a condition of the eye diagram only)
and the rest:

| CTS | What |
|---|---|
| PROT.SRC.1, 7, 8, 12; SNK.1, 2, 10, 11 | capabilities, DR_Swap, VCONN_Swap |
| PROT.SRC3.3-3.5, 3.7-3.10, 3.12, 3.14, 3.15; SNK3.1-3.3, 3.5, 3.6, 3.9 | SCEDB, Alert, PPS both ways, FR_Swap without signalling, Source_Info, revision |
| PROT.ALL3.2-3.8, PORT3.1-3.6 | Manufacturer_Info, chunking, security, Get_Revision, battery, country |
| VDM.SRC.1-3, VDM.SNK.1, 2, 5-8 | discovery, DisplayPort entry, DR_Swap in modal operation, SVDM versions |
| PHY.ALL.7, PHY.ALL.1 and PHY.PORT.1 (BIST only) | SOP* enables, BIST Carrier Mode 2 and Test Data |
| PS.SRC.2, 5; PS.SNK.2 | order, timing and target of VBUS steps, not slopes (VBUS is no electrical model) |

Not taken:

- PHY.ALL.1, 2, 5, 9 (analog), PHY.ALL.3, 4, 6, 8 and the reset signals of
  PHY.PORT.1: the chip's receiver decides.
- PROT.SRC3.11, SNK3.7 (revision in GoodCRC): the chip takes the GoodCRC.
- PROT.PORT3.7: unchunked extended messages are not supported.
- PROT.SRC3.13: cable detection is needed above 3 A or 20 V only.
- PS.SRC.1, 4, PS.SNK.1, 3 (loads); the Capability Mismatch part of PS.SRC.4
  goes with the PROT tests.
- EPR, FRS, USB4, VDM.CBL (cable plugs).

The USB Type-C functional tests (attach and detach, Try.SNK, Rp, VBUS and
VCONN timing) are a separate specification: [typec-compliance.md](typec-compliance.md).

Taken, but short of the CTS:

- No slew rate checks (PS.SRC.2#4, #8, PS.SNK.2#7): VBUS is no electrical
  model, a source steps at once.
- COMMON.PROC.PD.18 Check 1 compares the offered PDP with the Source_Info
  Port Guaranteed and Port Present PDP, without the Sink Maximum PDP of
  Sink_Capabilities_Extended; Check 2 is the same check.
- PS.SRC.2 and PS.SNK.2 run the Capability Mismatch exchange once, before
  the first transition, not before each.

Written but not yet run through on the firmware, which stops earlier: the
VCONN_Swap after the Accept, the PPS paths (SRC3.7-3.10, SNK3.5, the PPS
steps of PS.SRC.2), the Discover Identity answer, the transitions over the
VIF's PDOs, the length of the BIST carrier. When the firmware gets the
feature and such a test fails, suspect the test first.

## Running

```sh
F1EMU_BUILD=<fw build> python3 -m unittest discover -s scripts/flipper-one/tests -p 'test_*.py'
F1EMU_CTS=full F1EMU_BUILD=<fw build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_cts.py
```

`SCENARIOS` at the end of `test_cts.py` lists the scenarios, a line each:
the UUT's role (or both), what runs it, whether it is of PD 3 only and of
the full set only. A test class is made of it per role and revision
(`UutSourceTest`, `UutSinkTest`, `Uut*Rev2Test`). A scenario (a bring-up
and what follows) runs once per class; the procedure's checks and the
common checks (`f1emu.pd.Checker`, CTS 3.1) give the failures.
`tests/runner.py` and `tests/gaps.py` run scenarios and gaps for this and
the Type-C tests alike. A gap is a line of `GAPS`
there: (scenario, check) and what the firmware does instead. It covers that
scenario only (with `@rev2`, that condition only); a fault the firmware
shows in several scenarios has a line with a tuple of them, and a
`test_gap_*` for each. Where one check covers
different faults (COMMON.CHECK.PD.2#1: power role, data role, revision,
MessageID, size), the checker gives one failure per cause and the gap names
it: `COMMON.CHECK.PD.2#1:data_role`. The test lets that pass; a `test_gap_*`
test of its own fails as expected, and succeeds unexpectedly once the
firmware is fixed: then the line goes, here and in
[the gap list](pd-compliance-gaps.md).

A bring-up's contract is one Request, the other side's Accept to it and its
PS_RDY, each taken (a GoodCRC right after it); a Reject, Wait, Soft_Reset or
Hard Reset in between starts over. Without it BU.2 fails (#10, its step 10)
and BU.1 fails #3, and a scenario built on the bring-up stops there.
`test_pd_decode.py` checks the decoders and the checker on hand-made traces,
without the emulator.

The whole core runs at revision 3: BU.1, BU.2; PROT.ALL.1-5 and ALL3.1 in
both roles; SRC.2-6, 9-11, 13, SRC3.1, 3.2, 3.6; SNK.3-9, 12-14, SNK3.4.
The full set runs it again with the tester at revision 2.0 (Rev2Src,
Rev2Snk; all but the `*3.x` tests), and adds, at
both revisions, SRC.1, 7, 8, 12 and SNK.1, 2, 10, 11, and at revision 3
SRC3.3-3.5, 3.7-3.10, 3.12, 3.14, 3.15, SNK3.1-3.3, 3.5, 3.6, 3.9 and
ALL3.2-3.8, PORT3.1-3.6 in both roles (ALL3.5 and 3.6 up to
the first chunk's answer, as the VIF has no chunking); VDM.SRC.1-3 and
VDM.SNK.1, 2, 5-8 at both revisions (without modal operation in the VIF,
the Discover SVIDs NAK ends SNK.2 and SNK.5); PS.SRC.2, 5 and PS.SNK.2 at
both revisions, PHY.ALL.1, 7 and PHY.PORT.1 at revision 3. The PPS
timer tests wait out tPPSRequest and tPPSTimeout (10-15 s each) when the
port offers PPS; SNK3.5 stops, as the CTS says, if the sink does not ask
for the PPS APDO within 5 s.
