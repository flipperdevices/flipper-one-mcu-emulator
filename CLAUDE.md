# Instructions for AI agents: running the Flipper One MCU firmware in this emulator

You were given two directories:

- `EMU`: this repository, m33mu with the RP2350 models of the Flipper One;
- `FW`: a checkout of flipperone-mcu-firmware.

They are independent. Nothing here may be added to the firmware repository, and
the firmware is never changed to suit the emulator: when the emulator cannot do
something the firmware does, the emulator or its tools get fixed.

The firmware's own agent tools (`FW/scripts/agent_tools`, f1.py) drive real
hardware over a serial port and a debug probe. They do not work with the
emulator; use `f1emu`.

## Read first

- `EMU/docs/flipper-one-testing.md`: building the emulator, running and
  writing tests, what each board model is and how a test drives it, recipes,
  debugging, changing the emulator. It is the guide for people too; follow it.
- `EMU/scripts/flipper-one/README.md`: the `f1emu` command line and Python
  API (`Emulator`, `Device`, `Ucsi`), screenshots and speed.
- `EMU/docs/rp2350-flipper-one.md`: every model variable, its inputs and
  defaults; `EMU/docs/gdb-monitor.md`: the monitor commands.

## Rules

- **Time is virtual.** Wait with `emu.run()`; never add wall-clock sleeps.
- **The `docker` binary** may be off `PATH`: look in the tool's own bin
  directory (for OrbStack `~/.orbstack/bin`). Check that `docker info`
  answers before building.
- **Init errors** in `rtt.log` for the parts the guide lists as not modelled
  are expected; they are not findings.
- **A firmware problem** a model shows gets a test marked `expectedFailure`
  with a comment saying what is wrong, and is reported to the user; the
  firmware is not changed from here.
- **After changing the emulator,** run the checks the guide's "Change the
  emulator" section lists on the current build first and again after the
  change, and compare. Update the documents it names in the same change.
