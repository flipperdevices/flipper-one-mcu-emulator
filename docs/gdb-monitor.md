# GDB Monitor Commands For Test Harnesses

With `--gdb`, `m33mu` accepts `monitor` commands that let a program drive the
emulated device the way a power-loss or update test needs: run for a stretch of
virtual time, talk to the firmware over a UART, watch and cut flash operations,
save and restore the flash, and cycle the power. They work from `gdb` itself
(`monitor flash ops`) and from any client that speaks the GDB remote protocol
(`qRcmd`). `scripts/gdb-harness-test.py` is a complete client in about 100
lines of Python, and the test ctest runs.

Start the emulator with `--no-realtime` for this kind of use, so virtual time is
not paced against the wall clock:

```sh
build/m33mu --cpu stm32h563 --gdb --port 3333 --no-realtime firmware.bin
```

## Replies

Each command answers with zero or more console lines (`O` packets), then `OK`.
A command that fails prints a line starting with `error:` and answers `E01`.
`m33mu` sends one stop reply (`S05`) unasked when a client connects; a client
that does not start with `?` should skip it. A reset while the core runs a
`run-for` (the firmware resetting itself, a watchdog) does not stop it; other
resets of a running core stop it with `S05`, as when debugging.

Under a debugger the core runs on the fast translation-block path as long as no
breakpoint, single step, reverse execution or fault clock is pending, so a
harness that sets none of those runs at full speed.

A software breakpoint (`Z0,<addr>[,<kind>]`) goes exactly at `addr`; `kind` 2
patches a 16-bit instruction, 3 (or 4) a 32-bit one, and without it the
instruction at `addr` is decoded. The core stops with PC at the breakpoint, so
after `z0` it resumes with the instruction the breakpoint replaced.

## Time

| Command | Effect |
|---|---|
| `vtime` | `vtime <cycles> <hz>`: virtual cycles since start, across resets, and the current core clock |
| `run-for <us>` | the next `c` stops (`S05`) after `us` microseconds of virtual time, or earlier at a breakpoint or a power cut. A core asleep in WFI does not sleep past it |
| `run-for off` | drop the deadline |
| `lockup` | `locked 0\|1` (the core is locked up now: a fault it could not take; only a reset ends it), `count` (lockups since the start), `pc` (the core's PC at the last one). A `run-for` goes on through a lockup to its deadline |

## Power

| Command | Effect |
|---|---|
| `reset` | a system reset of the core and the peripherals; the board models and the flash keep their state (an MCU reset with the rest of the board powered) |
| `power-cycle` | off and on again: RAM is cleared, flash keeps what it holds, the core resets. The board's models go back to their power-on state too (rp2350); what a test set from outside (a plugged charger, a finger) stays. The flash operation count starts again at 0. A cut that fired is spent; one still armed waits for this power-up, so arm a cut and then power-cycle into an update that starts at boot |

## Flash

Flash commands need flash boot. Operations are counted, traced and cut by the
layer described with `--flash-trace` in [CLI usage](cli-usage.md); these
commands control it at run time.

| Command | Effect |
|---|---|
| `flash info` | `flash <base> <size>` |
| `flash ops` | `flash ops <n>`: operations since the last power-up |
| `flash ops reset` | count from 0 again |
| `flash cut <n>` | cut the power just before operation `n` |
| `flash cut erase <addr>` | cut the power just before the first erase covering `addr` |
| `flash cut off` | disarm |
| `flash cut status` | `flash cut none`, or `flash cut <n> <program\|erase\|mass-erase\|bulk\|option> <addr> <len>` once a cut fired (`option` with address and length 0) |
| `flash trace <file>` / `flash trace off` | append one line per operation to `file` (format in [CLI usage](cli-usage.md)) |
| `flash timing none\|typical\|max` | as `--flash-timing` |
| `flash latches` | `flash latches refused <n> <first addr> protected <n> <first addr>`: programs the chip's rules refused, and programs or erases of write-protected flash, since the last power-up. Each is also an operation (traced `X` / `W`, counted, cuttable) that changed nothing |
| `flash latches clear` | zero them |
| `flash save <file>` | write the whole flash array to `file` |
| `flash load <file>` | replace the whole flash array with `file` (a shorter file leaves the rest erased); not an operation, nothing is counted or persisted |

A core that locks up (a HardFault it cannot take, an exception return it
cannot unstack) stays locked up, as on silicon: it runs nothing, time and the
peripherals go on (a running watchdog still resets the chip), and only a reset
or `power-cycle` ends it. A `run-for` still ends at its deadline; without one,
a debugger is told with `SIGSEGV`. Without `--gdb`, a lockup ends the run.

When a cut fires the core halts with `S05`. It stays halted, and every later
flash operation is undone, until `power-cycle`: a `c` before that stops again
at once.

## Option bytes

Option bytes live outside the flash array: `flash save` and `flash load` do
not include them. A harness that restores a device saves these alongside.

A change the firmware makes (OPTSTRT on the STM32H5) is a flash operation: it
is counted, a cut can fall just before it (the option bytes then stay as they
were), and the trace has one line for it with every option byte as it is
after the change, `O SWAP_BANK=0x00000000 WRPSG1=0xFFFFFFFE ...`, so a
harness can replay it. A change made with `optbytes set` is not an
operation.

| Command | Effect |
|---|---|
| `optbytes` | one `<NAME> <value>` line per option byte the target models |
| `optbytes get <NAME>` | `<NAME> <value>` |
| `optbytes set <NAME> <value>` | as a completed option-byte change on the chip (`--optbyte` does the same before boot) |

STM32H5 has `SWAP_BANK`, `WRPSG1`, `WRPSG2` (bit N cleared write-protects
sectors 4N..4N+3 of that bank) and `SECWM1`, `SECWM2`.

## UART

| Command | Effect |
|---|---|
| `uart attach <base>` | keep the UART at `<base>` inside the emulator. Attach before the firmware enables it |
| `uart read <base>` | `uart <pending> <hex>`: up to 256 bytes the firmware sent, `-` when none; ask again while `pending` is not 0 |
| `uart write <base> <hex>` | queue up to 128 bytes for the firmware to receive |

Every byte the firmware sends is kept until read, up to 1 MiB.

## Device models

Targets add commands for their device models. The RP2350 profile
(`cpu/rp2350/rp2350_monitor.c`) has:

| Command | Effect |
|---|---|
| `dev list` | one line per I2C device model: `<bus> <addr> <name>` (bus `i2c0`, `i2c1` or `pio`) |
| `dev <bus> <addr> set <name> <value>` | set a physical input of the model at that point of virtual time; a PCAL6416A takes `ext <0..0xffff>` (all port pins) or `p<0|1>_<0..7> 0|1` (one pin) |
| `gpio <n> 0|1|z` | drive GPIOn from outside, or let it go (`z`) |
| `gpio <n>` | the level of GPIOn now, `0` or `1`, whoever drives it |
| `i2c1 <command>` | queue a command for the I2C1 master in live mode (`M33MU_I2C1_MASTER=live`), script syntax of `rp2350_i2c1_master.c`; prints `line=<n>`, the number its `RESULT` line carries |
| `i2c1` | `idle` or `busy`, then the last 16 `RESULT` lines of the live I2C1 master, newest first (the host model queues its transfers there too) |
| `host` | the host CPU model (`M33MU_HOST=1`): phase, CPUSTATE, interrupts handled, the input registers it read |
| `host <input> [<value>]` | `suspend`, `resume`, `reboot`, `poweroff`, `crash`, `hang bootloader\|kernel\|none`, `handover none\|pivot\|kexec`, `kernel_ms`, `online_ms`, `state <n>`, `micbias <mV>`, `frame index\|gradient\|checker\|fill:<v>\|file:<pgm>`, `frame_len <n>`, `spi_hz <hz>` |
| `pwm` | the PWM model (`M33MU_PWM=1`): `power_led rrggbb`, `backlight on\|off <mA>`, then per watched pin `gpio<n> <name> released\|low\|high\|pwm <Hz> <share high>` |
| `jack` | the 3.5 mm jack model (`M33MU_JACK=1`): plug, key, micbias, mic_ohm, HP_MIC and key pin mV |
| `jack <input> <value>` | set `plug none\|headphones\|headset`, `key none\|a\|b\|c\|d`, `micbias <mV>`, `mic_ohm <ohm>` |
| `adc` | each ADC channel 0-8: mV and source (`model`, `set`, `temp`, `none`) |
| `adc <ch> <mV>\|off` | hold a channel at a voltage, or let it go |
| `usb` | the USB host model (`M33MU_USBHOST=1`): state, cable, USB2.0_SEL, pull-up, VID/PID, strings, CDC, bytes pending |
| `usb attach 0\|1`, `usb dtr 0\|1`, `usb reset` | the PC plugged into the main Type-C as a source (the Type-C model's partner) or pulled, DTR (SET_CONTROL_LINE_STATE), a bus reset |
| `usb write <hex>`, `usb read` | bytes to the CDC OUT endpoint; what came from CDC IN, as `usb <pending> <hex>` like `uart read` |
| `bootsel` | the last `reboot()` into BOOTSEL: `in_bootsel 0\|1` (the core waits in the ROM until a reset), `requests`, `flags` (p0), `gpio` (p1), `delay_ms`, `pads_low` (pins the MCU drove low when it called it) |
| `ws2812` | the WS2812 LED chains (`M33MU_WS2812=1`), one line each: `chain<n> gpio<n> power=0\|1` and the colour of every LED as `rrggbb` |

## A power-loss test

```text
monitor uart attach 0x40004800
monitor flash save original.bin
monitor flash trace golden.txt
monitor run-for 2000000            # an update, uninterrupted
continue
monitor flash trace off            # golden.txt: N operations
# for each n < N:
monitor flash load original.bin
monitor flash cut <n>
monitor power-cycle
monitor run-for 2000000
continue                           # stops at the cut
monitor flash cut status
monitor power-cycle                # power comes back
monitor run-for 2000000
continue
monitor uart read 0x40004800       # did the device recover?
```
