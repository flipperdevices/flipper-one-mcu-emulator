# FUSB302 model: chip behaviour to reproduce

Groundwork for a behavioural model of the onsemi FUSB302B (USB Type-C/PD PHY,
I2C) on the Flipper One main bus, detailed enough to test the firmware's
Type-C/PD/UCSI stack (`lib/usb` on the firmware branch `zlo/usb-controller`).

Status (`cpu/rp2350/rp2350_fusb302.c`, `rp2350_typec.c`, `rp2350_vbus.c`,
`rp2350_pd_partner.c`, `rp2350_trace.c`; tests in `scripts/flipper-one/tests/test_typec.py`):

- stage 1: registers, interrupts, terminations, BC_LVL/COMP/VBUSOK, the
  TOGGLE state machine, a Type-C partner (source, sink, DRP, e-marked cable,
  audio adapter), the VBUS net shared with the charger;
- stage 2: the FIFOs and PD on the chip (frames timed on the CC wire, AUTO_CRC,
  retries, collisions, Hard Reset both ways) and a PD partner on SOP that
  reaches a contract as a source or a sink and sends what a test asks for;
- stage 3: PR_Swap and DR_Swap with the partner either way, faults the partner
  makes on a test's request (`fault rx:Request:reject:1`, see
  `rp2350_pd_partner.c`) and messages it sends on request (`send`, listed
  in the header of `rp2350_pd_partner.c`), items 5 and 15 as parameters;
- stage 4, ahead of the firmware: the partner as a DisplayPort monitor (UFP_D:
  Discover Identity/SVIDs/Modes, Enter/Exit Mode, DP Status Update and
  Configure, Attention on HPD) and the cable's e-marker on SOP' (passive,
  3 or 5 A, only with VCONN). The firmware sends no VDMs yet, so
  `scripts/flipper-one/tests/test_dp.py` injects them past the chip
  (`inject SOP:<hex>`).

- stage 5: comparator settle time (23), BC_LVL and COMP following BMC while a
  frame is on the wire, with ACTIVITY (25), an active cable with a far plug on
  SOP'', the partner as a DisplayPort source that starts discovery.

Covered: all items. Item 13 (half duplex) is no parameter of its own: it
comes out of the wire model, where a transmission over a frame on the wire is
a collision and overlapping frames reach nobody. Not modelled: cable plugs
that retry or keep more state than MessageIDs, DisplayPort on our side.

`M33MU_PD_TRACE=<file>` writes the wire as JSON lines (`rp2350_trace.c`;
the models report to it): each frame (sender, SOP type, bytes, CRC, start
and end, overlap), each change of the CC terminations or VCONN, VBUS in
50 mV steps, the charger's input limit (`sink`) and own VBUS (`otg`), BIST
Carrier Mode 2 (`bist`: on with TX_START while CONTROL1.BIST_MODE2 is set,
off when it is cleared). The partner model's settings are
listed at the top of `rp2350_pd_partner.c`; `pdos 0x...` and `rdo 0x...` give
whole data objects, and its fault rules and timers make it the compliance
tester: answers withheld, late or replaced, raw messages, GoodCRC faults,
swaps left hanging. It takes VCONN_Swap both ways, VCONN on the trace's
`partner_vconn`. As a source it takes a Request for a PPS APDO and
sends extended and raw messages as the tests build them, raw ones on SOP',
SOP'' and the Debug SOP* as well, and Cable Reset. `partner manual` makes it
the Type-C tester: the test sets its terminations per pin, VBUS and PD role
itself. The trace's `sink` event is the most the charger may draw from VBUS
(BQ25798 IINDPM, and with EN_EXTILIM its ILIM_HIZ pin's 440 mA if lower, `ilim`
in the event; 0 in HIZ or without VBUS), the `otg` event what the charger
puts on VBUS itself. A port that opens both CC pins for 5 ms during a swap is
taken to be in Error Recovery and the swap hold ends.

Parameters for what is not known (`M33MU_FUSB302_*`):

| Variable | Default | Meaning |
|---|---|---|
| `_GCRC_FILTER` | 1 | AUTO_CRC skips control type 0x11 (Get_Source_Cap_Extended) only: 0 never, 1 always, 2 only with SPEC_REV 10b/11b (item 1) |
| `_EXT_ACK` | 1 | AUTO_CRC answers extended messages, measured (item 3) |
| `_COLL_KEEP` | 1 | after I_COLLISION the frame stays in the TX FIFO (item 12) |
| `_HR_HANG` | 1 | a Hard Reset, sent or received, hangs the receiver until SW_RESET (item 14) |
| `_FLIP_NACK_US` | 20000 | FIFOS is refused this long after SWITCHES0 turns from Rd to Rp (item 15; the firmware waits 50 ms) |
| `_TXSENT_DELAY_US` | 0 | I_TXSENT comes this much after the GoodCRC, so a GCRCSENT can come first (item 5) |
| `_SETTLE_US` | 150 | BC_LVL and COMP show the old setting this long after MEASURE or MEAS_CCx change (item 23; the firmware reads COMP 1 to 2 ms after) |
| `_BCLVL_NOISE` | 1 | while a frame is on the wire the measured pin sees the BMC high level, 1.1 V, so BC_LVL and COMP move and I_BC_LVL comes (item 25) |

Measured on the chip (2026-12-10): a frame AUTO_CRC does not answer raises
I_CRC_CHK but no I_GCRCSENT; a GoodCRC written to the TX FIFO by the firmware
goes out once, with no I_TXSENT and no retries. Assumed, not checked: the
chip waits 1 ms for the partner's GoodCRC; a frame written to the TX FIFO
while another goes out spoils both (item 11, from the firmware's comments).

The model reproduces what the real chip does, including what it does wrong:
a test then shows that the firmware's workaround holds, and that the failure
comes back when the workaround is taken out. Where the real behaviour is not
known, the model has a parameter and the tests run with each setting.

## Layers

The FUSB302 may later be replaced by a HUSB311, a TCPCI port controller, so
only the chip layer is FUSB302-specific:

- **Chip:** registers, interrupts, FIFOs, TOGGLE, measurements. FUSB302 first;
  a TCPCI model for the HUSB311 later.
- **Cable and port:** CC terminations on both ends, VBUS, VCONN, frames by SOP
  type (SOP, SOP', SOP''), GoodCRC, retries, collisions, Hard Reset ordered
  sets, all timing in emulated time.
- **Partner:** message-level behaviour: a source with PDOs, a sink, a DRP, a
  Type-C-only device, an e-marked cable on SOP', DisplayPort alternate mode
  (Discover Identity/SVIDs/Modes, Enter Mode, DP Status/Configure, Attention
  with HPD), and faults injected per message type. The layout follows the
  partner emulators in Chromium EC (`zephyr/emul/tcpc/emul_tcpci_partner_*`,
  BSD-3): a common core plus extensions, a transmit call answered with a
  delivery status, control-change and disconnect notifications.

DisplayPort goes straight to the RK3576, whose USB/DP PHY does the lane
switching and orientation, so the MCU side needs no mux model: alternate mode
is PD messaging plus what the firmware reports to Linux over UCSI (checked
through the scripted I2C1 master).

## Chip behaviour

Sources: **FW** firmware branch `zlo/usb-controller` (`lib/usb/src`, mostly
measured on the bench, some with a PD analyser); **L** Linux
`drivers/usb/typec/tcpm/fusb302.c`; **EC** Chromium EC
`driver/tcpm/fusb302.c`; **C** [cynthion-workspace #633](https://github.com/awtoau/cynthion-workspace/issues/633);
**DS** the FUSB302B datasheet.

### GoodCRC and receive

1. AUTO_CRC does not acknowledge Get_Source_Cap_Extended (0x11) and nothing
   else: measured 2026-12-10 with an iPhone, 0x0F, 0x12, 0x16, 0x17, 0x18
   and extended messages acknowledged 80 us after the frame, 0x11 never (6 of
   6). An earlier capture (137 of 137 frames up to 0x0D acknowledged, 0 of 90
   above) was read as a filter on every type above 0x0D; all 90 were 0x11.
   The frame still lands in the RX FIFO, so the firmware sends GoodCRC itself
   within tReceive. (FW `ucsi_ppm_prl.c`; also seen in
   [flipperone-linux-build-scripts #195](https://github.com/flipperdevices/flipperone-linux-build-scripts/issues/195) and C)
   - **Not verified:** whether the filter applies with SWITCHES1.SPEC_REV =
     01b (R2.0); an R2.0 partner never sends these types. Parameter: filter
     always (default) or only with SPEC_REV 10b/11b.
2. SWITCHES1.SPEC_REV 10b/11b ("Do Not Use") breaks acknowledgement of those
   types; the partner retries three times, Soft_Resets, in a loop. (FW
   `ucsi_ppm_phy.c`)
3. AUTO_CRC acknowledges extended messages (Extended = 1): measured
   2026-12-10, Get_Battery_Cap and Get_Manufacturer_Info. Parameter kept:
   acknowledged (default) or not.
4. The partner's GoodCRC to our transmission also goes into the RX FIFO.
   (L, FW)
5. I_GCRCSENT and I_TXSENT sometimes come in the opposite order. (L, fix
   ab69f6132114) I_TXSENT comes with the partner's GoodCRC; a GoodCRC sent
   from the FIFO has none (measured 2026-12-10).
6. Frames received before AUTO_CRC is on stay in the RX FIFO, unacknowledged
   and with no interrupt. (FW)
7. A read of FIFOS while RX is empty returns an undefined byte and shifts the
   message boundaries. (FW) RX_FLUSH while receiving breaks framing; flush
   only with RX off. (EC)
8. A Hard Reset does not empty the FIFOs; frames from before it stay. (FW)

### Transmit

9. Without SWITCHES1.TX_CCx the chip does not transmit and NACKs writes to
   FIFOS on I2C. (FW)
10. TOGGLE on while transmitting: the TX FIFO fills and nothing goes out.
    (C)
11. One TX FIFO: a second frame written while the first is still going out
    corrupts both. (FW)
12. When the partner is already driving CC, the chip does not wait for an
    idle line: it aborts and raises I_COLLISION. **Not known:** whether the
    aborted bytes stay in the TX FIFO. Parameter. (FW)
13. Half duplex: transmitting while frames are still being read out of the
    RX FIFO disturbs reception; a long Source_Capabilities_Extended sent that
    way made partners retransmit and Soft_Reset. (FW)
14. After a Hard Reset the BMC receiver hangs: I_ACTIVITY for a frame that
    never completes, until SW_RESET. (FW)
15. After the sink-to-source switch in a PR_Swap the first source-role
    transmission was refused (NACK); the firmware waits about 50 ms. (FW
    `ucsi_ppm_pe.c`)

### TOGGLE and CC

16. The TOGGLE state machine starts on a 0-to-1 edge of CONTROL2.TOGGLE;
    writing 1 over 1 does not restart it. (FW)
17. After I_TOGDONE the state machine does not keep PU_EN: CC floats and
    BC_LVL reads vNoRd until the firmware sets the termination. (FW)
18. Without TOG_RD_ONLY, Ra from an e-marked cable with nothing on its far
    end stops the toggle as SRC, every 160 ms. (FW)
19. PD receive needs TOGGLE = 0 once TOGSS has settled. (FW)
20. The toggle can settle as SRC on CC glitches (Ra-only adapters, Rd on the
    other pin); Audio Accessory is not supported and needs a restart. (FW, L)
21. VCONN must be off while toggling (DS, L). There is no VCONN enable switch
    of its own: VCONN goes on through VCONN_CCx (EC). The chip cannot present
    Ra; one pull-up is shared by CC1 and CC2 (EC).

### Measurements and interrupts

22. MDAC is one-based: threshold = (code + 1) x 42 mV, x 10 with MEAS_VBUS.
    (FW, EC)
23. The comparator settles in roughly 30 to 350 us after MEASURE or the
    switches change; drivers wait 50 to 350 us (Chromium EC 350 us before a
    VBUS read). On the f2 bench a STATUS0 read ~50 us after a MEASURE write
    still showed the setting before it, the next one ~100 us later did not:
    the default 150 us is that. The firmware reads COMP a tick of 1 to 2 ms
    after the write. Parameter: settle time. (FW, L, EC, bench)
24. At Rp 3.0 A a connected Rd reads as BC_LVL 0b11, so only the comparator
    can tell a detach; the reset MDAC code (2.1 V) trips on a live partner.
    (FW)
25. I_BC_LVL fires only on a change: the first level has to be read. VBUSOK
    already high before init has no edge and no interrupt. BC_LVL moves
    during PD traffic. (FW, EC)
26. SW_RESET restores HOST_CUR and the masks. After the power blocks come on
    the reference needs about 250 us. (FW, EC)

## Checking the unknowns

On the bench, with a CY4500 as the partner:

- send Get_Source_Cap_Extended with SWITCHES1.SPEC_REV = 01b and see whether
  the chip acknowledges it (item 1);
- send any extended message and see whether it is acknowledged (item 3);
- force a collision and read the TX FIFO state afterwards (item 12);
- send a message AUTO_CRC does not answer and read INTERRUPT/INTERRUPTB: is
  anything but I_CRC_CHK raised?

Each answer turns a parameter into fixed behaviour.
