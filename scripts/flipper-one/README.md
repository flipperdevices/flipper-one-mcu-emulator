# Flipper One MCU: test tools

Two sets of tools for the Flipper One MCU firmware in m33mu: `f1emu`, to
drive an image through its CLI, screen and buttons, and the I2C1 scripts
further down. [docs/flipper-one-testing.md](../../docs/flipper-one-testing.md)
is the guide to testing the firmware with them.

## f1emu

`f1emu/` is a Python package (standard library only) and `f1emu.py` its
command line. It starts m33mu with `--gdb --no-realtime` and the board models
of `BOARD_MODELS` in `f1emu/emulator.py`, attaches
UART1, the firmware's CLI, through the GDB monitor commands
([docs/gdb-monitor.md](../../docs/gdb-monitor.md)), and moves virtual time
forward only while it waits for output. Every timeout is virtual time. On
macOS m33mu runs in a container from the Linux build in `build-linux/`
(docker; OrbStack works), elsewhere from `build-linux/m33mu` or `build/m33mu`
(`M33MU` overrides).

The RPC and console codecs in `f1emu/codec.py` are a copy of what the firmware
speaks (`assets/proto/rpc.proto` and `frame.proto` in flipperone-mcu-firmware), so nothing here
depends on that repository. Update the copy when the protocol changes.

```sh
scripts/flipper-one/f1emu.py --build <fw build> --cli device_info --press down --shot screen.png
```

Steps run in the order given, in one emulator: `--cli LINE`, `--press BTN...`
(ok back up down left right key1 key2 key4 key5 power sw ptt),
`--shot PNG` (enlarged `--scale` times), `--run SECONDS`, `--power-cycle`.
`-e M33MU_X=Y` sets emulator variables, `--no-models` drops the board models,
`--otp FILE` starts from an OTP image instead of a blank one, `--docker`
forces the container (the default on macOS), `--keep` keeps the work dir with
`rtt.log` (firmware log) and `m33mu.log`. The exit status is 1, with a
one-line reason, on failure.

From Python:

```python
from f1emu import Device, Emulator

with Emulator("flipperone-mcu-firmware.uf2", "partition_table.uf2") as emu:
    dev = Device(emu)
    dev.boot()                       # until the CLI prompt
    print(dev.cli("uptime"))
    dev.press("down")                # RPC button events
    w, h, pixels = dev.screenshot()  # 258x144, 8-bit grey
    emu.run(1.0)                     # one second of virtual time;
                                     # LockupError if the core locked up
    emu.dev_set("pio", 0x20, "p0_2", 0)  # Main Expander pin low (charger INT)
    emu.gpio(40, 1)                  # drive GPIO40 from outside
    emu.pin(42)                      # GPIO42's level: 0 or 1
    emu.power_cycle()                # the board off and on: flash and OTP stay
```

The host's side of UCSI over I2C1 (start the emulator with
`env={"M33MU_I2C1_MASTER": "live"}`):

```python
from f1emu import Ucsi
opm = Ucsi(emu)
opm.reset()
opm.set_notifications(0xFFFF)
emu.dev_set("pio", 0x22, "partner", "src")   # plug a PD source
emu.run(1.5)
print(opm.connector_status(1))                # GET_CONNECTOR_STATUS, decoded
opm.set_pdr(1, to_source=True)                # PR_Swap started by the firmware
opm.set_power_level(1, sink_ma=1000)          # the firmware Requests its PDO again at 1 A
print(opm.cable_property(1))                  # GET_CABLE_PROPERTY, decoded
opm.set_pdos(1, [fixed_pdo(5000, 3000)], source=True)  # our source PDOs (from f1emu.ucsi)
if opm.set_sink_path(1, enable=False).error:  # our draw from VBUS off
    print(opm.error_status(1))                # GET_ERROR_STATUS of the failed command
opm.cancel()                                  # CANCEL: completes, nothing is ever Busy
print(opm.capability_fields())                # GET_CAPABILITY, decoded
opm.control(U.GET_CAPABILITY)                 # CONTROL only, no wait (U = f1emu.ucsi)
print(opm.int_line())                         # CPU_INTn (GPIO42) low: an interrupt pending
```

`f1emu.ucsi_linux.Linux(opm)` is the OPM as Linux's ucsi driver: `init()`,
`wait_events(seconds)`, `dr_swap(role)`, `pr_swap(role)`; what it sent is in
`steps`, what it learned in `status`, `partner_pdos`, `cable`.

The USB PD wire as a compliance tester sees it (`env={"M33MU_PD_TRACE":
"pd.trace"}`), see [PD compliance](../../docs/pd-compliance.md):

```python
from f1emu import pd
tester = pd.Tester(emu)                       # the partner model, the trace, tests/flipper-one.vif.xml
failures, mark = tester.bring_up_source_uut() # COMMON.PROC.BU.1
failures += pd.Checker(tester.vif, "source").run(tester.trace.events(mark))  # the common checks
print(tester.trace.frames(mark))              # decoded frames
```

`Device(emu, port=USB)` talks to the firmware's USB console instead of
UART1, through the USB host model (`env={"M33MU_USBHOST": "1"}`,
`emu.usb("attach 1")` first). Each other model has its call on `Emulator`:
`host`, `usb`, `jack`, `adc`, `leds`, `power_led`, `backlight`.

Tests: `python3 -m unittest discover -s scripts/flipper-one/tests -v`, the
UCSI ones apart with `-s scripts/flipper-one/tests/ucsi`; with
`F1EMU_BUILD=<fw build>` they boot the image and check the firmware against
every model ([the guide](../../docs/flipper-one-testing.md#run-the-tests)).

With the panel model on, `screenshot()` reads the last frame the firmware
sent to the panel (`M33MU_JD9853_FRAME`): no firmware time, no transfer.
`screenshot_rpc()` asks the firmware's RPC screen stream instead. `Emulator`
sets `M33MU_IDLE_SLEEP`, so the core sleeps instead of spinning on a fixed
point, the idle task between ticks; `idle_skip=False` turns that off.

Speed, measured on dev `ecad3c0` on an Apple Silicon Mac in OrbStack: wall
time per step, and in brackets virtual time over wall time (above 1 is faster
than the chip):

| Step | idle sleep off | on |
|---|---|---|
| boot to the prompt and one second more | 1.1 s (0.9x) | 0.9 s (1.2x) |
| CLI command | 0.1 s | 0.06 s |
| a button and the redraw | 1.7 s (0.13x) | 0.1 s (1.6 to 3x) |
| screenshot (panel frame) | 0 | 0 |
| screenshot over RPC | 3.7 s (0.1x) | 0.5 s (0.8x) |
| three idle seconds | 0.2 s | 0.07 s |

With idle sleep off, the column is the speed of executing code: busy firmware
runs about 8 times slower than the chip at 150 MHz. With it on, as `Emulator`
runs by default, the core only executes what the chip would spend cycles on,
and a test runs at about real time or above.

# I2C1 test scripts

Scripts for the I2C1 scripted master (see
[docs/rp2350-flipper-one.md](../../docs/rp2350-flipper-one.md)), used for
flipperone-mcu-firmware
[#263](https://github.com/flipperdevices/flipperone-mcu-firmware/issues/263),
[#281](https://github.com/flipperdevices/flipperone-mcu-firmware/pull/281) and
[#284](https://github.com/flipperdevices/flipperone-mcu-firmware/pull/284).
They need `python3` and an m33mu build, nothing else.

| File | |
|---|---|
| `run-i2c1.sh` | one script on one image: its RESULT lines, then `uptime` on the CLI |
| `run-suite.sh` | the fuzz suite below, with the totals |
| `hold_fuzz.py` | makes the fuzz scripts and checks a run against their `# expect:` values |
| `classify_reads.py` | looks at the wrong reads one 16-bit register at a time (new, old, mixed) |
| `nvm_flash_delay.py` | test aid for `nvm284*.txt`: adds flash time to the NVM write in the firmware tree |
| `i2c1/` | the scripts |

## Running

The firmware build directory has the image and `partition_table.uf2`. From
the m33mu tree:

```sh
scripts/flipper-one/run-suite.sh <fw build>/flipperone-mcu-firmware.uf2 <fw build>/partition_table.uf2
scripts/flipper-one/run-i2c1.sh <fw build>/flipperone-mcu-firmware.uf2 <fw build>/partition_table.uf2 scripts/flipper-one/i2c1/hold263.txt
```

`M33MU` picks the emulator binary (default `build/m33mu`), `TIMEOUT` the
wall-clock limit of one run (default 300 s). A run takes about 20 s. The logs
go to a new directory under `$TMPDIR`, or to the one given as the last
argument. Other `M33MU_*` variables pass through: with `M33MU_I2C1_TRACE=1` the
script's log also has the firmware's I2C1 register accesses (INTR_STAT,
DATA_CMD, ...).

To check a single run or sort its wrong reads:

```sh
scripts/flipper-one/hold_fuzz.py check scripts/flipper-one/i2c1/fuzz7.txt <out>/fuzz7.i2c1.log
scripts/flipper-one/classify_reads.py scripts/flipper-one/i2c1/fuzz7.txt <out>/fuzz7.i2c1.log
```

## Scripts

- `fuzz1`..`fuzz9`: 80 random transactions each on the LED colour registers
  0x0310..0x0317 and the version register 0x0080, with 18 to 26 IRQ holds of
  100..3000 us. `fuzz7`..`fuzz9` also write and read in one transfer.
  `hold_fuzz.py gen <seed> 80` makes `fuzz1`..`fuzz6`,
  `hold_fuzz.py gen <seed> 80 x` makes `fuzz7`..`fuzz9`.
- `fuzz1nh`, `fuzz2nh`: `fuzz1` and `fuzz2` without the holds
  (`hold_fuzz.py gen <seed> 80 nohold`).
- `hold263`, `hold263b`, `hold263c`: the cases from #263, written by hand,
  with the expected values in the comments.
- `gap0`: a START at the same time as the STOP before it.
- `nvm284`, `nvm284r`: link LED brightness writes, which the firmware saves to
  NVM, with colour writes right after; `nvm284r` also reads back while the NVM
  write is running. m33mu programs flash instantly, so run
  `nvm_flash_delay.py <firmware tree>` and rebuild first, then
  `run-i2c1.sh` with the script and `hold_fuzz.py check` on its log.

`irq_hold_us` holds the I2C1 IRQ line low to the NVIC. It does not depend on
BASEPRI or PRIMASK, so a hold stands for "the I2C IRQ is late", whatever the
reason.

For a write and a read in one transfer, `hold_fuzz.py` expects the bytes after
the written ones (plain auto-increment). Where the firmware answers such a
read from the register pointer instead, the read counts as wrong. Since #284
it always does, as on the chip: `classify_reads.py` lists those reads as
`pointer`.

These are emulator runs. See "Not modelled" in the doc for what the I2C1
model leaves out.
