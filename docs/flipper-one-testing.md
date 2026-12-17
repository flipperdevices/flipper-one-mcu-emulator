# Testing the Flipper One MCU firmware in m33mu

The `rp2350` profile runs a Flipper One MCU firmware image
([flipperone-mcu-firmware](https://github.com/flipperdevices/flipperone-mcu-firmware))
with models of the parts of the board it talks to: expanders, charger, PD
controller, trackpad, LEDs, the host CPU and a PC on the USB port. Tests in
Python drive it through `f1emu` in emulated time, without a device.

Reference, one source each:

- [rp2350-flipper-one.md](rp2350-flipper-one.md#environment): every model's
  variable, its inputs and defaults;
- [gdb-monitor.md](gdb-monitor.md): the monitor commands f1emu sends;
- [scripts/flipper-one/README.md](../scripts/flipper-one/README.md): the
  `f1emu` API and command line;
- [fusb302-model.md](fusb302-model.md): what the USB-C PD model reproduces;
- [pd-compliance.md](pd-compliance.md): the USB PD compliance tests and the
  port's VIF;
- [ucsi-compliance.md](ucsi-compliance.md): the UCSI tests.

## Set up

m33mu builds on Linux. On macOS build and run it in a container; any docker
works (Docker Desktop, OrbStack, colima). Check that `docker info` answers;
some installs leave `docker` off `PATH` (OrbStack: `~/.orbstack/bin`). From
the m33mu tree:

```sh
docker run --rm -v "$PWD":/emu -w /emu ubuntu:24.04 bash -c '
  apt-get update -qq && apt-get install -y -qq cmake ninja-build gcc g++ pkg-config >/dev/null &&
  cmake -S . -B build-linux -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DM33MU_BUILD_TESTS=OFF -DM33MU_ENABLE_WASM=OFF -DM33MU_ENABLE_RUST_PLUGINS=OFF >/dev/null &&
  ninja -C build-linux m33mu'
```

On Linux run the `cmake` and `ninja` lines directly. Rerun the build after
every change to the emulator. f1emu finds the binary as
[its README](../scripts/flipper-one/README.md#f1emu) says.

Build the firmware as its README says (the `f2-release` preset). Its build
directory, with `flipperone-mcu-firmware.uf2` and `partition_table.uf2`, is
what the tests take.

## Run the tests

```sh
F1EMU_BUILD=<firmware>/build/f2-release \
    python3 -m unittest discover -s scripts/flipper-one/tests -v
```

The UCSI tests are a run of their own, `-s scripts/flipper-one/tests/ucsi`
([ucsi-compliance.md](ucsi-compliance.md)).

Without `F1EMU_BUILD` only the tests of the tools themselves run. A test
skips itself when the firmware lacks what it checks (an older branch without
the PD stack or the host service).

A test marked `expectedFailure` shows a known firmware problem; the comment
at the top of the test says which. When the firmware is fixed it starts to pass, and
unittest reports it as an unexpected success: drop the mark then. List them
with `grep -rn -A3 expectedFailure scripts/flipper-one/tests`.

## Write a test

```python
import os, sys
sys.path.insert(0, "scripts/flipper-one")
from f1emu import Device, Emulator

build = os.environ["F1EMU_BUILD"]
with Emulator(f"{build}/flipperone-mcu-firmware.uf2", f"{build}/partition_table.uf2",
              env={"M33MU_HOST": "1", "M33MU_I2C1_MASTER": "live"}) as emu:
    dev = Device(emu)
    dev.boot()                  # the CLI prompt, then one second for the UI
    dev.cli("desktop stop_app") # a boot starts Self Check, which holds the desktop
    emu.run(0.3)
    dev.cli("desktop start_app cpu_app_start")
    emu.run(5.0)                # Linux boots in the host model
    print(emu.host()["cpustate"])  # online
```

- **Time is emulated.** The firmware runs only while f1emu waits, so a test
  gives the same result on any machine. Wait with `emu.run()`, never with
  `time.sleep()`; every timeout in f1emu is emulated time too.
- **Models.** `Emulator` turns on the board models of `BOARD_MODELS` in
  `f1emu/emulator.py`; `env` adds or overrides variables. The host CPU and the
  PC on the USB port are off unless a test asks for them, as above.
- **Inputs during a run** take effect at that point of emulated time:
  `emu.dev_set(bus, addr, name, value)` for a device on an I2C bus,
  `emu.gpio(n, level)` for an MCU pin, and a call per model for the rest
  (`emu.host`, `emu.usb`, `emu.jack`, `emu.adc`).
- **One emulator** has its own work dir, OTP file and port, so tests run side
  by side. A boot takes about a second: reuse an emulator per test class
  where the state allows it, and `power_cycle()` for a clean one.
- **Logs.** `Emulator(..., keep=True)` keeps the work dir, `emu.workdir`: `rtt.log` (the
  firmware log), `m33mu.log` (the emulator) and each model's log when its
  `M33MU_<MODEL>_LOG` variable names a file. `emu.log(name)` reads them.

## The board

| Part | Driven by a test through | Test |
|---|---|---|
| Control and Main Expander (PCAL6416A) | `dev_set("i2c0" or "pio", 0x20, "p0_2", 0)`: a pin from outside | `test_f1emu.py` |
| Charger BQ25798, fuel gauge BQ28Z620 | `dev_set("pio", 0x6b, "vbus", 5000)`, `dev_set("pio", 0x55, "soc", 42)` | `test_f1emu.py` |
| Power monitors INA4230, INA219 | `dev_set("pio", 0x40, "ch1_vshunt", 10000)` | `test_f1emu.py` |
| USB-C port: FUSB302B and what is plugged in | `dev_set("pio", 0x22, "partner", "src")`; see [fusb302-model.md](fusb302-model.md) | `test_typec.py`, `test_dp.py`, `ucsi/test_ucsi.py` |
| Upper USB ports (HD3SS3220, two power switches) | `dev_set("pio", 0x47, "attach", "snk")` | `test_upports.py` |
| Haptics DRV2605L | `dev_set("i2c0", 0x5a, "fail", 1)` | `test_f1emu.py` |
| Trackpad IQS7211E | `dev_set("i2c0", 0x56, "touch", "100,200")`, `"release"` | `test_iqs7211e.py` |
| Status LEDs (three WS2812 chains) | read back: `emu.leds()` | `test_ws2812.py` |
| Power LED, display backlight (PWM) | read back: `emu.power_led()`, `emu.backlight()` | `test_pwm.py` |
| 3.5 mm jack, ADC | `emu.jack("plug", "headset")`, `emu.adc(7, 1200)` | `test_jack.py` |
| Display panel | read back: `dev.screenshot()`, the last frame sent to it | `test_f1emu.py` |
| Host CPU (RK3576 running Linux) | `emu.host("poweroff")`, `emu.host("frame", "index")`, `emu.i2c1(...)` | `test_host.py`, `test_frames.py`, `ucsi/test_ucsi.py` |
| A PC on the USB port | `emu.usb("attach 1")`, `Device(emu, port=USB)` | `test_usb.py` |
| BOOTSEL | `emu.gdb.must("bootsel")`; `emu.gdb.must("reset")` leaves it | `test_bootsel.py` |

The inputs of each model and its log variable are in
[the environment table](rp2350-flipper-one.md#environment) and, for the
models driven by their own command, in [gdb-monitor.md](gdb-monitor.md). Each model's
source, `cpu/rp2350/rp2350_<part>.c`, opens with what it models and what not.

Not modelled; the firmware's errors for these parts are expected:

| Part | Effect on the firmware |
|---|---|
| DisplayPort on our side | the firmware has no VDMs yet |
| the charge cycle in time | the charger and the gauge hold what a test set |
| the host on the shared PIO bus, the boot ADC level, MAIN_BOARD_RESET | the host model talks over I2C1 only |
| the audio codec | MICBIAS for the headset key is a jack model input |
| the bootrom's USB device in BOOTSEL | the core waits in the ROM until a reset |
| dormant and deep sleep | not tried |

## Recipes

Plug a USB-C charger and read what the firmware agreed with it (a firmware
with the UCSI stack; the I2C1 master must be live):

```python
from f1emu import Ucsi
opm = Ucsi(emu)
opm.reset()
opm.set_notifications(0xFFFF)
emu.dev_set("pio", 0x22, "partner", "src")
emu.run(1.5)
print(opm.connector_status(1))
```

Let Linux suspend and wake it with a touch, then shut it down:

```python
emu.host("suspend")
emu.run(0.5)
emu.dev_set("i2c0", 0x56, "touch", "10,10")   # CPU_INTn wakes the host
emu.run(0.3)
emu.host("poweroff")                          # the firmware cuts its power
emu.run(1.5)
```

Send a frame from Linux and check the screen (the panel shows it shifted by
one byte, see `scripts/flipper-one/tests/test_frames.py`):

```python
emu.host("frame", "gradient")
emu.run(0.1)
width, height, pixels = dev.screenshot()
```

The CLI and RPC over USB (the emulator started with `M33MU_USBHOST=1`):

```python
from f1emu import USB
emu.usb("attach 1")
emu.run(0.5)
usb = Device(emu, port=USB)
usb.sync()
print(usb.cli("uptime"))
with usb.rpc() as session:
    width, height, pixels = session.screenshot()
```

A headset with a pressed key (MICBIAS stands in for the host's codec):

```python
emu.jack("micbias", 2970)
emu.jack("mic_ohm", 10000)
emu.jack("plug", "headset")
emu.run(1.5)
emu.jack("key", "b")
emu.run(0.6)
```

## When a test fails

1. Keep the work dir and read `rtt.log` (the firmware log, crash dumps
   included), `m33mu.log` (faults, timeouts, model statistics at exit) and
   the logs of the models involved.
2. `LockupError` from `emu.run()`: the core locked up (a fault it could not
   take) during that run; `emu.lockup()` tells whether it still is and its PC,
   `m33mu.log` has the faults before it. A watchdog or `gdb.must("reset")`
   ends it.
3. Break in the firmware from a test: `emu.gdb.packet("Z0,<addr>,2")`, then
   `emu.run(seconds)`; the core stops with PC at the breakpoint. Take the
   address from the firmware ELF of the same build (`arm-none-eabi-nm`): a
   rebuild moves functions. `scripts/flipper-one/tests/test_gdb_breakpoints.py`
   shows the steps. To debug by hand, start m33mu with `--gdb --port N` and
   connect `arm-none-eabi-gdb` (in the firmware toolchain) with the ELF.
4. Trace a block: `M33MU_USB_TRACE=1` (USB controller), `M33MU_I2C1_TRACE=1`
   (I2C1 slave), `M33MU_PROT_TRACE=1` (memory protection faults),
   `M33MU_PD_TRACE=<file>` (the CC wire: every frame with its bytes and
   times, both ends' terminations, VBUS; read by `f1emu.pd.Trace`).
5. Profile a slow test with `perf record` on the m33mu process, in a container
   started with `--privileged` and Ubuntu's `linux-tools-generic`.

## Change the emulator

- A model of a part lives in `cpu/rp2350/rp2350_<part>.c`. One to start from:
  `rp2350_iqs7211e.c` for an I2C device with an interrupt pin,
  `rp2350_ws2812.c` for a device that decodes a PIO waveform,
  `rp2350_upports.c` for one that follows Main Expander outputs. Add its line
  to the table in `rp2350_models.c`: attach, monitor command, counters at
  exit, and what it does when the board loses power (`power_cycle`).
  Where the part sits (bus, address, MCU lines, expander pins) and the
  resistors on those lines come from `rp2350_board.h` and `rp2350_board.c`,
  named after the schematic nets; the model's variables only override them.
  A line the model drives (an INT, a detect pin) goes through
  `rp2350_pads.h`: a driver, open-drain or strong, and `mm_rp2350_pads_set`;
  SIO, the PIO blocks and the GPIO interrupts all read the level it gives.
  A model that acts on a line the MCU drives (a RESET, an EN) watches it
  with `mm_rp2350_pads_watch`.
- Add its variable to [the environment table](rp2350-flipper-one.md#environment),
  its monitor command to [gdb-monitor.md](gdb-monitor.md), its f1emu call to
  the README, and its row to [the board](#the-board) here; turn it on in
  `BOARD_MODELS` if every test may have it.
- Before the change, run the tests and the I2C1 suite on the firmware builds
  you care about and keep the results; after it, run them again and compare.
  The suite's counts depend on the firmware, so compare runs, not fixed
  numbers. The suite runs the binary directly, so on macOS run it in the
  container (arguments in [its README](../scripts/flipper-one/README.md#running)):

  ```sh
  docker run --rm -v "$PWD/..":/w -w /w/<m33mu dir> ubuntu:24.04 bash -c '
    apt-get update -qq && apt-get install -y -qq python3 >/dev/null &&
    M33MU=build-linux/m33mu scripts/flipper-one/run-suite.sh \
      /w/<firmware dir>/build/f2-release/flipperone-mcu-firmware.uf2 \
      /w/<firmware dir>/build/f2-release/partition_table.uf2'
  ```
