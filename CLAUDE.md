# Instructions for AI agents: running the Flipper One MCU firmware in this emulator

You were given two directories:

- `EMU`: this repository, m33mu with the RP2350 models of the Flipper One;
- `FW`: a checkout of flipperone-mcu-firmware.

They are independent. Nothing here may be added to the firmware repository, and
the firmware is never changed to suit the emulator: when the emulator cannot do
something the firmware does, the emulator or its tools get fixed.

The firmware's own agent tools (`FW/scripts/agent_tools`, f1.py) drive real
hardware over a serial port and a debug probe. They do not work with the
emulator; use `f1emu`, described below.

## 1. Build the emulator

m33mu builds on Linux only. On macOS it does not compile (it needs Linux
headers), so build and run it in a Linux container. Any docker works (Docker
Desktop, OrbStack, colima, ...); check that `docker info` answers. Some
installs leave `docker` off `PATH`: look in the tool's own bin directory (for
OrbStack `~/.orbstack/bin`).

The tools look for the binary at `EMU/build-linux/m33mu`, then
`EMU/build/m33mu` (the `M33MU` variable overrides). Build into `build-linux`:

```sh
# Linux host
cmake -S EMU -B EMU/build-linux -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DM33MU_BUILD_TESTS=OFF -DM33MU_ENABLE_WASM=OFF -DM33MU_ENABLE_RUST_PLUGINS=OFF
ninja -C EMU/build-linux m33mu

# macOS, or any host, in a container (the same image f1emu runs it in)
docker run --rm -v "EMU":/emu -w /emu ubuntu:24.04 bash -c '
  apt-get update -qq && apt-get install -y -qq cmake ninja-build gcc g++ pkg-config >/dev/null &&
  cmake -S . -B build-linux -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DM33MU_BUILD_TESTS=OFF -DM33MU_ENABLE_WASM=OFF -DM33MU_ENABLE_RUST_PLUGINS=OFF >/dev/null &&
  ninja -C build-linux m33mu'
```

Warnings about missing libcapstone, libtpms, libwolfssl, libelf or libdw are
expected. After a change in `EMU`, rerun the `ninja` step.

## 2. Build the firmware

From `FW`, as its README says:

```sh
source scripts/toolchain/fbtenv.sh   # once per shell; downloads the toolchain the first time
cmake --preset f2-release
cmake --build --preset f2-release
```

The build directory `FW/build/f2-release` then has `flipperone-mcu-firmware.uf2`
and `partition_table.uf2`; that directory is what the tools below take as
`--build`.

## 3. Drive the firmware: f1emu

`EMU/scripts/flipper-one/f1emu.py` (standard library Python 3, no packages)
boots an image and runs steps on it in the order given, all in one emulator:

```sh
EMU/scripts/flipper-one/f1emu.py --build FW/build/f2-release \
    --cli device_info --cli "desktop stop_app" --press key4 --shot settings.png --press back --cli uptime
```

| Step | Does |
|---|---|
| `--cli LINE` | run a CLI command, print its output |
| `--press BTN...` | click buttons: ok back up down left right key1 key2 key4 key5 power sw ptt |
| `--shot PNG` | save the screen (258x144, enlarged `--scale` times, default 3) |
| `--run SECONDS` | let the firmware run that much virtual time |
| `--power-cycle` | power off and on (flash and OTP stay), then wait for the CLI |

Other options:
- `--keep` keeps the work dir and prints it; it has `rtt.log` (the firmware
  log) and `m33mu.log` (the emulator's);
- `-e NAME=VALUE` sets any emulator variable;
- `--no-models` boots without the board device models;
- `--otp FILE` starts from an OTP image instead of a blank one;
- `--docker` forces the container; it is the default on macOS.

The exit status is 1, with a one-line reason, on failure.

For tests and anything longer, use the Python API in
`EMU/scripts/flipper-one/f1emu/`:

```python
import sys; sys.path.insert(0, "EMU/scripts/flipper-one")
from f1emu import Emulator, Device, write_png

with Emulator("FW/build/f2-release/flipperone-mcu-firmware.uf2",
              "FW/build/f2-release/partition_table.uf2") as emu:
    dev = Device(emu)
    dev.boot()                          # CLI prompt, then 1 s more for the UI
    print(dev.cli("uptime"))
    dev.cli("desktop stop_app")         # a boot starts the Self Check app
    dev.press("key4")                   # RPC button events: Settings
    w, h, pixels = dev.screenshot()     # last frame sent to the display
    write_png("screen.png", w, h, pixels, 3)
    emu.run(2.0)                        # two seconds of virtual time
    emu.power_cycle(); dev.boot()
```

- **`Emulator`**: `run(s)`, `now()`, `power_cycle()`, `log()`, `panel_frame()`,
  and the raw UART1 `write`/`read`/`read_until`/`read_until_quiet`.
- **`Device`**: `boot`, `cli(line, timeout, answer)`, `press(*buttons, hold,
  repeats)`, `screenshot()`, `screenshot_rpc()`, and `rpc()`, a session with
  `click`, `button` and `touch`.
- **Tests:** `EMU/scripts/flipper-one/tests/test_f1emu.py` is an example and the
  smoke test of the tools; `test_typec.py` runs the PD stack against the
  FUSB302 model, `test_dp.py` the DisplayPort partner and the cable,
  `test_ucsi.py` UCSI from the host's side (these three skip themselves on a
  firmware without the stack), `test_upports.py` the upper USB ports:

  ```sh
  F1EMU_BUILD=FW/build/f2-release python3 -m unittest discover -s EMU/scripts/flipper-one/tests -v
  ```

## 4. Rules

- **Time is virtual.** Every timeout and duration in f1emu is emulated time.
  The firmware runs only while f1emu waits, so a test gives the same result on
  a fast and a slow host. Do not add wall-clock sleeps; use `emu.run()`.
- **Boot.** The CLI prompt comes before the display and the desktop are up, so
  `boot()` runs one more second; a button pressed before that is lost.
  - A boot starts the Self Check app. `dev.cli("desktop get_run_app")` tells
    which app runs; `dev.cli("desktop stop_app")` returns to the desktop.
  - On the desktop `key4` opens Settings, `key2` Help, `power` the power menu.
- **Buttons and touch** go in as RPC events, as on hardware.
- **Physical inputs of the models** change during a run, at a point of virtual
  time: `emu.dev_set(bus, addr, name, value)` (an expander pin: a fault, an
  interrupt line, a button at pin level) and `emu.gpio(n, 0|1|None)` (a pad of
  the MCU). `emu.dev_list()` lists the models. Example: the charger interrupt
  is P0_2 of the Main Expander, `emu.dev_set("pio", 0x20, "p0_2", 0)`.
- **Screens.**
  - `screenshot()` returns the last frame the firmware sent to the display
    panel. It costs no firmware time, but the firmware sends a frame only when
    the screen changes, so read it after the action, not before.
  - `screenshot_rpc()` asks the firmware's RPC screen stream. It is slower and
    makes the firmware redraw, but works without the display model.
  - Both give the same bytes.
- **Speed.**
  - Without `idle_skip=False`, the core sleeps where the firmware only waits
    for an interrupt, so most steps run at about real time or faster.
  - Code that keeps the CPU busy (UI rendering) runs several times slower
    than the chip.
  - Prefer fewer, larger `run()` slices to many small ones.
- **One emulator per process.** Each `Emulator` has its own work dir, OTP file
  and port, so tests can run side by side. A boot takes about a second; reuse
  one emulator per test class and `power_cycle()` between cases when you need
  a clean state.

## 5. What is and is not modelled

Read `EMU/docs/rp2350-flipper-one.md` for every variable and its defaults.

**Modelled:**
- **RP2350 core peripherals:** UART, DMA, timers, GPIO with interrupts, PIO,
  OTP, SHA-256, flash with the partition table, watchdog.
- **Display:** the TE output and frame capture of the JD9853 display.
- **Expanders:** PCAL6416A models with INT, RESET and input latching: the
  Control Expander on I2C0 and the Main Expander at 0x20 on the main bus (PIO
  I2C), through which the charger, PD controller and power-good lines reach
  the MCU.
- **Main bus (PIO I2C):** an INA219 at 0x45, the BQ25798 charger at 0x6B
  (plug a charger: `emu.dev_set("pio", 0x6b, "vbus", 5000)`; its INT goes
  through the Main Expander), the BQ28Z620 fuel gauge at 0x55
  (`emu.dev_set("pio", 0x55, "soc", 42)`) and five INA4230 power monitors at
  0x40, 0x41, 0x43, 0x44, 0x46 for `power consumption` (per channel bus and
  shunt voltage: `emu.dev_set("pio", 0x40, "ch1_vshunt", 10000)` in uV,
  `"ch1_vbus"` in mV; all 0 until set).
- **USB-C port (main bus, 0x22):** the FUSB302B port controller, INT_N on
  GPIO34 and P0_3 of the Main Expander, with a cable and a partner on its far
  end and one VBUS net shared with the charger (its OTG output and pull-down
  included): terminations, BC_LVL/COMP/VBUSOK, the TOGGLE state machine, the
  FIFOs and PD on SOP; the partner reaches a contract as a source or a sink.
  Plug something: `emu.dev_set("pio", 0x22, "partner", "src")` (`snk`, `drp`,
  `ra` for an e-marked cable alone, `audio`, `none`), with `rp 1.5`, `flip 1`,
  `emarker 1`, `pdos 5000:3000,9000:3000`, `req 2`, `pd 0` for a Type-C-only
  device; make it send something: `"send", "Get_Source_Cap_Extended"` (or
  `PR_Swap`, `DR_Swap`, `Hard_Reset`, `Soft_Reset`, ...) or get something
  wrong: `"fault", "rx:Request:reject:1"`, `"tx:PS_RDY:skip:1"`,
  `"rx:Request:delay=40"` (`"fault", "clear"`). As a DisplayPort monitor:
  `dp 1`, `dp_pins CDE`, `hpd 1`; the cable's e-marker answers on SOP' with
  VCONN (`emarker 1`, `cable_ma 5000`, `cable active` for one with a far
  plug on SOP''); as a DisplayPort source it starts discovery itself
  (`dp_source 1`). VDMs our side would send can be
  injected past the chip: `"inject", "SOP:<hex>"` (`tests/test_dp.py`). Frames, interrupts and the partner's
  steps go to `M33MU_FUSB302_LOG` (`EMU/cpu/rp2350/rp2350_typec.c`,
  `rp2350_pd_partner.c`). The chip behaviour it reproduces and what is still
  missing: `EMU/docs/fusb302-model.md`.
- **Upper USB ports (main bus, 0x47):** the HD3SS3220 of the upper Type-C and
  the TPS25210 switches of the upper Type-C and USB-A, on the VCC5V0_DEVICE
  rail. All of it follows the Main Expander's outputs (P1_3 rail, P1_2 USB-A
  enable, P0_7 nMUX_EN; the lines are pulled down): the mux answers on I2C
  only with the rail on, the switches report power good on P0_5/P0_6 (pulled
  up: high without the rail too, low only while a powered switch is off), the
  mux's INT_N goes to P0_4. Plug into the upper Type-C:
  `emu.dev_set("pio", 0x47, "attach", "snk")` (`src`, `audio`, `debug`,
  `none`; `flip`, `current`, `usba_fault`, `typec_fault`;
  `EMU/cpu/rp2350/rp2350_upports.c`).
- **Control bus (I2C0):** the DRV2605L haptic driver at 0x5A with EN on
  GPIO7: auto-calibration (at the first boot, the NVM is blank), effects
  played by GO, logged to `M33MU_DRV2605L_LOG`; `emu.dev_set("i2c0", 0x5a,
  "fail", 1)` makes calibration fail. The IQS7211E trackpad at 0x56 with RDY
  on GPIO9: reset, ATI, event mode, communication windows on RDY; fingers
  and gestures come from a test, `emu.dev_set("i2c0", 0x56, "touch",
  "100,200")` (`touch2`, `release`, `gesture tap`, `reset`), shown by the
  firmware's `input dump` (`EMU/cpu/rp2350/rp2350_iqs7211e.c`,
  `tests/test_iqs7211e.py`).
- **Status LEDs:** the three WS2812 chains on GPIO29-31 (4, 6 and 6 LEDs),
  decoded from the PIO waveform, powered by the LED boost (GPIO11) and their
  load switches (Control Expander P1_7..P1_5); without power they are dark
  and forget their colours. `emu.leds()` gives `[(powered, [0xRRGGBB,
  ...])]`; latched frames and the bit timing against the XL-1010RGBC-WS2812B
  limits go to `M33MU_WS2812_LOG` (`EMU/cpu/rp2350/rp2350_ws2812.c`,
  `tests/test_ws2812.py`).
- **PWM outputs:** the Power LED (red GPIO10 through a MOSFET with a gate
  pull-up, so red while the pin is released; green GPIO24 and blue GPIO35
  lit low) and the display backlight driver (STI9287CA, EN/PWM on GPIO13:
  on after 200 us high, off after 32 ms low, LED current 19.2 mA x the PWM
  share). `emu.power_led()` gives (r, g, b), `emu.backlight()` (on, mA,
  pins); pin changes go to `M33MU_PWM_LOG` (`EMU/cpu/rp2350/rp2350_pwm.c`,
  `tests/test_pwm.py`).
- **3.5 mm jack and ADC:** plug detect on GPIO45 (high with a plug), the
  headset key on GPIO47 / ADC channel 7: MICBIAS (a model input, 0 = host
  off) through 2.2 kohm, the microphone and the keys (A 0, B 240, C 470, D 135
  ohm), filtered with tau 10 ms. `emu.jack("plug", "headset")` (`key`,
  `micbias`, `mic_ohm`), `emu.jack()` for the state; any ADC channel can be
  held with `emu.adc(ch, mV)` (`EMU/cpu/rp2350/rp2350_jack.c`,
  `rp2350_adc.c`, `tests/test_jack.py`).
- **BOOTSEL:** the ROM's `reboot()` into BOOTSEL (`power boot`) leaves the
  flash alone and parks the core in the ROM until a reset (`emu.gdb.must(
  "reset")`); the bootrom's own USB device is not modelled. `monitor
  bootsel` gives its parameters (`tests/test_bootsel.py`).
- **USB device (optional):** with `M33MU_USBHOST=1` a USB host model (a PC
  on the main Type-C) enumerates the firmware's TinyUSB device and talks CDC
  ACM: `emu.usb("attach 1")` plugs the cable (`attach 0`, `dtr 0|1`,
  `reset`), `emu.usb()` gives the state and the descriptors, and
  `Device(emu, port=f1emu.USB)` runs `cli()` and `rpc()` over USB. The device
  is on the bus only while USB2.0_SEL (Main Expander P1_0) gives the pins to
  the MCU (`EMU/cpu/rp2350/rp2350_usbhost.c`, `tests/test_usb.py`).
- **Host CPU side (optional):** a scripted I2C1 master stands in for it, see
  `M33MU_I2C1_MASTER` and `EMU/scripts/flipper-one/i2c1/`. With
  `M33MU_I2C1_MASTER=live` a test drives it: `emu.i2c1("write_read 69 05 04 :
  4")`, and `f1emu.Ucsi(emu)` is an OPM on top of that (UCSI commands, CCI,
  GET_CONNECTOR_STATUS decoded; `tests/test_ucsi.py`). With `M33MU_HOST=1`
  as well, a model of the host plays the Linux flipper-one-mcu driver: powered
  by SYS_S5_EN (maskrom with MASKROM), it probes (interrupt masks, CPUSTATE
  kernel-init), goes online, handles CPU_INTn (GPIO42) like regmap-irq and
  writes its registers back after an MCU reset interrupt; `emu.host("suspend")`
  (`resume`, `reboot`, `poweroff`, `crash`, `hang bootloader|kernel`,
  `handover 1`), `emu.host()` for its state (`EMU/cpu/rp2350/rp2350_host.c`,
  `tests/test_host.py`; the driver: `../flipper-linux-kernel`,
  `drivers/mfd/flipper-one-mcu.c`). It also sends display frames as the
  flipper-one-display driver does (144 rows of 258 bytes, SPI mode 3,
  33 MHz): `emu.host("frame", "index")` (`gradient`, `checker`,
  `fill:<v>`, `file:<pgm>`; `frame_len`, `spi_hz`); CS and the active line
  are pad levels, SCK and MOSI a waveform the PIO samples cycle by cycle
  (`tests/test_frames.py` compares the panel capture).

**Not modelled:**

| Part | Effect on the firmware |
|---|---|
| DisplayPort on our side | the firmware has no VDMs yet |
| the charge cycle in time | the charger and gauge hold what a test set; nothing charges by itself |
| the host on the shared PIO bus (its Main Expander hogs, the FUSB302 TCPM driver), the boot ADC level, MAIN_BOARD_RESET | the host model talks over I2C1 only |
| the audio codec (NAU88C22 on the host's I2C6) | MICBIAS for the headset key is a jack model input |
| dormant and deep sleep power states | not tried |

Init errors for these parts in `rtt.log` are expected; they are not findings.

## 6. When something goes wrong

1. Run with `--keep` and read:
   - `rtt.log`: the firmware log, including crash dumps;
   - `m33mu.log`: emulator messages, the timeout or fault register dump and
     model statistics.
2. Debug with gdb. The emulator runs under `--gdb --no-realtime`, and
   `EMU/docs/gdb-monitor.md` lists the monitor commands the tools use. To debug
   by hand, start m33mu with `--gdb --port N` and connect
   `arm-none-eabi-gdb FW/build/f2-release/flipperone-mcu-firmware.elf` (the
   firmware toolchain has it). Breakpoints in code the firmware runs from RAM
   have not been checked to behave.
3. Profile with `perf record` on the m33mu process. It works in a container
   started with `--privileged` and Ubuntu's `linux-tools-generic`.

## 7. Changing the emulator

1. Before the change, run the same checks on the current build and keep the
   results to compare against.
2. Rebuild (section 1) and run:
   - the f1emu tests (section 3);
   - for anything that touches timing, interrupts, the UART, I2C or PIO, also
     the I2C1 suite:
     `EMU/scripts/flipper-one/run-suite.sh FW/build/f2-release/flipperone-mcu-firmware.uf2 FW/build/f2-release/partition_table.uf2`.
3. The suite's mismatch counts depend on the firmware version, not on the
   emulator alone: compare them with the run from step 1, not with a fixed
   number.
4. Document new variables in `docs/rp2350-flipper-one.md`, and f1emu changes
   in `scripts/flipper-one/README.md`.
