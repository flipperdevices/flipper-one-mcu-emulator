# USB Type-C functional tests

The USB Type-C Functional Test Specification (Rev 0.91, 2024-03-03; its TD
4.x tests) checks a port's connection state machine against its VIF: attach
and detach, Try.SNK, the Rp it advertises, what it draws as a sink, when it
turns VBUS and VCONN on and off. Here the tests that make sense in the
emulator run against the firmware, with the partner model in its manual mode
as the tester (CVS). The VIF and the target port are those of the
[PD compliance tests](pd-compliance.md); gaps are listed in
[typec-compliance-gaps.md](typec-compliance-gaps.md).

Timings are those of the USB Type-C specification R2.5, tables 4-32 to 4-34.

## Which tests

A TD check is taken when it checks a decision of the firmware: the
terminations it sets once the chip's toggle has stopped, its debounce and
Try.SNK, the Rp level, when VBUS and VCONN go on and off, the most it lets the
charger draw from VBUS (BQ25798 IINDPM, the `sink` event of the trace) and
whether it drives VBUS itself (the `otg` event). Our
port is a DRP with Try.SNK, a receptacle (PUT_R) that sources VCONN (PUT_V).

Core, run on every change:

| TD | What |
|---|---|
| 4.1.1 | no VBUS or VCONN with nothing attached, to Rp alone, to Ra alone |
| 4.7.1 | Try.SNK DRP to a source: Rd, attach, current at Rp default, contract, detach |
| 4.7.5 | Try.SNK DRP to a sink through an active 5 A cable: Try.SNK, VBUS, VCONN, contract, detach |
| 4.9.2 | the Rp advertised against the 5 V PDO, with and without a contract |
| 4.10.1 | what the sink draws as the tester's Rp changes |

Full (`F1EMU_CTS=full`):

| TD | What |
|---|---|
| 4.7.2 | to a DRP tester with each tDRP and dcSRC.DRP; then the tester's Rp gone with VBUS falling, its Rd while VBUS is there, VBUS gone |
| 4.7.3 | to a Try.SRC DRP: Try.SNK, then the sink side |
| 4.7.4 | to a Try.SNK DRP: both in Try.SNK, we come back as the source |
| 4.7.6 | to a Sink with Accessory Support, then with a cable's Ra (it takes us for a VCONN-powered accessory) |
| 4.8.1 | Ra on both CCs (Audio Accessory, not supported): no VBUS or VCONN |
| 4.8.2 | Rd on both CCs (Debug Accessory, not a Debug Target): no VBUS |
| 4.8.3 | Rd and Ra (VCONN-powered accessory): Try.SNK, VBUS, Rp level, VCONN, Discover Identity, detach |
| 4.9.3 | PR_Swap as the source, the tester's: Rd, data role and VCONN kept, VBUS off |
| 4.9.4 | VCONN_Swap as the source both ways, passive and active cable |
| 4.9.5 | to a DisplayPort UFP_D as the source: AttachWait.SRC, no VDMs while the contract is made; Enter Mode and on if we send one |
| 4.10.2 | what the sink draws: Rp 3.0 A, a 1.5 A contract over Rp 3.0 A, Rp default after a Hard Reset with no PD |
| 4.10.4 | PR_Swap as the sink: VBUS and Rp, no VCONN, data role kept, detach |
| 4.10.5 | VCONN_Swap as the sink both ways, passive and active cable |
| 4.10.6 | Discover Identity and Discover SVIDs against the VIF (not an Alt Mode adapter: no more) |
| 4.11.1 | DR_Swap both ways, as the sink and as the source: VBUS, VCONN, CC kept, the data role in our headers |
| 4.11.2 | dead battery: the board comes up from VBUS (an empty pack, the gauge at 0 %), Rd on both CCs, never Rp, at most 500 mA |

4.11.2 runs in its own emulator, the tester attached (Rp default, the
cable's Ra, VBUS) before the first instruction: the board powers up from
VBUS. Before that the chip is unpowered (its dead-battery Rd is hardware).
While EN_EXTILIM is on (after a charger reset) the ILIM_HIZ pin limits the
input too: 440 mA on this board (R148 255k / R150 100k from REGN).

4.7.2 starts each condition as the UUT's toggle turns to Rd: a tester Rd
window shorter than the chip's 45 ms meets the UUT through its Rd, a longer
one through its Rp and Try.SNK, the same every run.

Written but not yet run through: without Try.SNK in the firmware, 4.7.3,
4.7.4 and 4.7.6 stop at it, and so do the 4.7.2 conditions that meet through
Try.SNK; their later steps have not run on the firmware yet. Neither have
4.9.4's and 4.10.5's after the VCONN_Swap (we Reject it) nor 4.9.5's after an
Enter Mode (we never send one).

Not taken:

- USB data (D+/D-, SuperSpeed, enumeration, bMaxPower, Billboard, suspend):
  Linux's side, not modelled; TD 4.9.1 and 4.10.3 are all data. Where a TD
  checks that data stopped after a detach, the toggle presenting Rp again
  stands for it; where it checks the host or device link after a DR_Swap
  (4.11.1), the data role in our PD headers does.
- The USB4 re-driver cable of 4.9.4 and 4.10.5 (TBT3 modes): not modelled.
- tDRP, dcSRC.DRP, tDRPTransition: the chip's toggle. A CC state shorter
  than tDRPTransition (1 ms) counts as a transition, not a state.
- Analog: CC voltages, SBU impedance, the 53.2 kOhm VBUS-to-CC step of 4.1.1.
- Not this port: 4.1.2 (battery powered), 4.1.3, 4.2-4.6 (other port types),
  4.11.3 (no captive cable), 4.12 (hub), 4.13 (no USB4, Enter_USB,
  Data_Reset), 4.14 (cables).

## Running

```sh
F1EMU_BUILD=<fw build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_typec_cts.py
F1EMU_CTS=full F1EMU_BUILD=<fw build> python3 -m unittest discover -s scripts/flipper-one/tests -p test_typec_cts.py
```

Each TD runs once per class from a disconnected tester; its failures carry
the TD's verification IDs (TD.4.7.5.V.12). `GAPS` in the test file works as
in `test_cts.py` (`tests/runner.py`, `tests/gaps.py`): an entry covers its own TD only, the check is let pass,
its own `test_gap_*` fails as expected until the firmware is fixed.

The tester: `partner manual`, then `cc1`/`cc2 open|Rd|Ra|default|1.5|3.0`
(the far end on our CC1/CC2), `vbus <mV>`, `role src|snk|none` (the PD
partner), see `rp2350_typec.c`.
