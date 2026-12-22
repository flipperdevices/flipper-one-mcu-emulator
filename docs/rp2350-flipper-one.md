# Flipper One MCU firmware on the RP2350 profile

The `rp2350` profile runs the Flipper One MCU firmware
([flipperone-mcu-firmware](https://github.com/flipperdevices/flipperone-mcu-firmware),
`f1` and `f2` targets, RP2350B) up to its CLI. The models it needs beyond the
base profile are in `cpu/rp2350/`: a PL011 UART, multi-channel DMA, the
partition table, OTP rows, register stubs for blocks the firmware only
configures, and optional device models for the I2C buses. The device models
are off unless their environment variable is set.

## Build

See [Set up](flipper-one-testing.md#set-up) in the testing guide.

## Running the firmware

The firmware build writes the image and `partition_table.uf2` (from
`targets/partition_table.json`) to its build directory. Pass the partition
table through `M33MU_RP2350_PT` so `rom_get_partition_table_info()` and
`rom_get_boot_info()` answer like the bootrom does after booting partition 0:

```sh
M33MU_RP2350_PT=partition_table.uf2 \
M33MU_RTT=rtt.log \
M33MU_OTP_FILE=otp.bin \
M33MU_UART_LINK_PREFIX=/tmp/m33mu- \
build/m33mu --cpu rp2350 --timeout 600 flipper_one_f1.uf2
```

Each UART opens a pty once the firmware enables it. With
`M33MU_UART_LINK_PREFIX` set, `/tmp/m33mu-UART0` and `/tmp/m33mu-UART1` link
to them. The stock `f1` and `f2` images have the CLI on UART1:

```sh
python3 -m serial.tools.miniterm /tmp/m33mu-UART1 115200
```

The baud rate on the host side does not matter. The firmware log goes to the
RTT file.

## Environment

General:

| Variable | Meaning |
|---|---|
| `M33MU_RP2350_PT=<file>` | picotool partition table, `.uf2` or `.bin` |
| `M33MU_RTT=<file\|->` | drain SEGGER RTT up-buffer 0 to a file or stdout |
| `M33MU_OTP_FILE=<file>` | OTP backing file for this run (default `rp2350_OTP.bin` in the working directory) |
| `M33MU_UART_LINK_PREFIX=<prefix>` | symlink each UART pty to `<prefix>UART<n>` |
| `M33MU_UART_LOG_PREFIX=<prefix>` | copy everything sent on UART`n` to `<prefix>UART<n>.txlog` |
| `M33MU_RP2350_CLK_PERI_HZ=<hz>` | clk_peri for UART bit timing (default 150 MHz) |
| `M33MU_RP2350_CPU_HZ=<hz>` | clk_sys, one instruction per cycle (default 150 MHz, what `clocks_init()` sets up) |

Device models:

| Variable | Meaning |
|---|---|
| `M33MU_PIO_I2C_SDA=22`, `_SCL=23` | pads of the PIO bit-banged bus (the main bus) the device models on it sit on |
| `M33MU_INA219=1` | INA219 on the PIO bus (`_ADDR`, `_SHUNT_UV`, `_BUS_MV`, `_LOG`) |
| `M33MU_INA219_EXTRA=0x40,...` | plain 16-bit register files at more addresses on the same pads |
| `M33MU_PCAL6416=1` | Control Expander, a PCAL6416A (I2C0, 0x20, INT GPIO46, RESET GPIO43; `_BUS`, `_ADDR`, `_EXT`, `_INT`, `_RESET`, `_LOG`) |
| `M33MU_BQ25798=1` | BQ25798 charger on the PIO bus, 0x6B, INT to P0_2 of the Main Expander (`_VBUS`, `_VBAT`, `_ILIM_MA` (the ILIM_HIZ pin, 440 mA), `_LOG`; inputs `vbus`, `vbat`, `ilim`, `load`, `tdie`, `vbus_leak` (mV of a weak source on VBUS, a sink's leakage) and `vbus_leak_kohm` (behind it, 11 kOhm: 1.7 V reads 0.6 V under the pull-down)) |
| `M33MU_BQ28Z620=1` | BQ28Z620 fuel gauge on the PIO bus, 0x55 (`_SOC`, `_LOG`; inputs `soc`, `voltage`, `current`, `temp`, `fcc`, `cycles`, `soh`) |
| `M33MU_INA4230=1` | INA4230 4-channel power monitors on the PIO bus, 0x40, 0x41, 0x43, 0x44, 0x46 (`_ADDRS`, `_BUS`, `_LOG`; inputs `ch<1..4>_vbus` mV, `ch<1..4>_vshunt` uV) |
| `M33MU_DRV2605L=1` | DRV2605L haptic driver on I2C0, 0x5A, EN GPIO7 (`_BUS`, `_ADDR`, `_EN`, `_LOG`; inputs `fail`, `vdd`) |
| `M33MU_USBHOST=1` | a USB host on the main Type-C: enumerates the firmware's USB device like Linux and talks CDC ACM; the device is on the bus while the PC is the Type-C partner (`usb attach 1` plugs it in as a source; a partner set with `partner` has no USB host), USB2.0_SEL (Main Expander P1_0) is low and the firmware's pull-up is on (`_ATTACH`, `_LOG`; monitor `usb`) |
| `M33MU_HOST=1` | the host CPU as its Linux flipper-one-mcu driver: powered by SYS_S5_EN (Main Expander P1_4; MASKROM P1_7 keeps it in maskrom), writes CPUSTATE and handles CPU_INTn (GPIO42) through the live I2C1 master; needs `M33MU_I2C1_MASTER=live` and `M33MU_PCAL6416_MAIN` and sends display frames over SPI0 (CS GPIO25, SCK 26, MOSI 28, active 27) (`_KERNEL_MS`, `_ONLINE_MS`, `_INT`, `_SPI`, `_LOG`; monitor `host`) |
| `M33MU_JACK=1` | the 3.5 mm jack: detect on GPIO45, headset key on ADC channel 7 (GPIO47) from MICBIAS through 2.2 kohm and a 10 ms filter (`_DETECT`, `_KEY_CH`, `_LOG`; monitor `jack`). ADC channels without a source read mid-scale (0x7ff), the temperature sensor 0.706 V; monitor `adc` |
| `M33MU_PWM=1` | PWM outputs and what hangs on them: the Power LED (GPIO10 red through a gate pull-up, GPIO24 green and GPIO35 blue lit low) and the STI9287CA backlight driver, EN/PWM on GPIO13, FB dimming input GPIO6 (`_LED`, `_BL_EN`, `_BL_FB`, `_BL_OFF_MS`, `_BL_GLITCH_NS`, `_LOG`; monitor `pwm`) |
| `M33MU_WS2812=1` | WS2812 status LED chains decoded from the PIO waveform on GPIO29, 30, 31 (4, 6, 6 LEDs), powered by the boost on GPIO11 and the Control Expander outputs P1_7, P1_6, P1_5 (`_PINS`, `_LEDS`, `_PWR`, `_EXP_BITS`, `_STROBE_NS`, `_RESET_US`, `_LOG`; monitor `ws2812`) |
| `M33MU_IQS7211E=1` | IQS7211E trackpad controller on I2C0, 0x56, RDY GPIO9 (open drain) (`_BUS`, `_ADDR`, `_RDY`, `_LOG`; inputs `touch <x>,<y>[,<strength>[,<area>]]`, `touch2`, `release`, `gesture tap\|double\|triple\|hold\|palm\|swipe_x+\|swipe_x-\|swipe_y+\|swipe_y-`, `reset`) |
| `M33MU_FUSB302=1` | FUSB302B USB-C port controller on the PIO bus, 0x22, INT_N GPIO34 and Main Expander P0_3 (`_INT`, `_EXP_BIT`, `_DEVICE_ID`, `_LOG`, `_GCRC_FILTER`, `_EXT_ACK`, `_COLL_KEEP`, `_HR_HANG`, `_FLIP_NACK_US`, `_TXSENT_DELAY_US`, `_SETTLE_US`, `_BCLVL_NOISE`; partner and cable inputs `partner`, `rp`, `flip`, `emarker`, `src_mv`, `debounce_ms`, `vbus_on_ms`, `drp_ms`, `pd`, `rev`, `pdos`, `req`, `t_receive_us`, `dp`, `dp_source`, `dp_pins`, `hpd`, `vconn`, `cable`, `cable_ma`, `fault`, `send`, `inject`), see [FUSB302 model](fusb302-model.md) |
| `M33MU_HD3SS3220=1` | the upper USB ports: HD3SS3220 on the PIO bus, 0x47, powered by the VCC5V0_DEVICE rail (Main Expander P1_3), INT_N to P0_4; the TPS25210 switches of the upper USB-A (enable P1_2, PG P0_6) and Type-C (nMUX_EN P0_7 and a device attached, PG P0_5); needs `M33MU_PCAL6416_MAIN` (`_LOG`; inputs `attach none\|snk\|src\|audio\|debug`, `flip`, `current`, `active_cable`, `usba_fault`, `typec_fault`) |
| `M33MU_PCAL6416_MAIN=1` | Main Expander, a PCAL6416A (PIO bus, 0x20, INT GPIO39, RESET GPIO38, EXT 0x007f; the same suffixes) |
| `M33MU_JD9853=1` | TE output of the display panel (`_TE` GPIO, default 5; `_HZ`, default 60; `_TE_US`, default 1000 us high per frame) |
| `M33MU_JD9853_FRAME=<file>` | write every frame sent to the panel to this file, a binary PGM (`_CS` GPIO, default 17; `_W`, `_H`, default 258x144) |

Speed:

| Variable | Meaning |
|---|---|
| `M33MU_IDLE_SLEEP=1` | core 0 sleeps as on WFI when it spins on a fixed point (the RTOS idle task between ticks), see below |
| `M33MU_I2C1_MASTER=<script>` | I2C1 in slave mode with a scripted master, see below; `live`: no script, commands come from the GDB monitor (`i2c1 <command>`) |
| `M33MU_I2C1_MASTER_LOG=<file>` | results of the script (default stdout) |
| `M33MU_I2C1_MASTER_HZ`, `_STRETCH_MS`, `_GAP_US` | SCL rate (400000), longest clock stretch (100), bus free time (50 us) |
| `M33MU_I2C1_TRACE=1` | also log the firmware's I2C1 register accesses and slave events |

Device models sit in one table per bus (`rp2350_i2c_dev.c`): I2C0, I2C1 and
the PIO bus. The DW_apb_i2c engine and a pad-level decoder of the PIO bus turn
what the master does into START with an address, bytes written and read, the
master's ACK after a read and STOP or repeated START, and hand them to the
device at that address; the address and each written byte are ACKed by the
device. The exit report has a line per bus with the STARTs and the addresses
nobody answered.

The defaults of each model and the registers it covers are listed at the top
of its source file (`rp2350_ina219.c`, `rp2350_pcal6416.c`,
`rp2350_i2c1_master.c`, `rp2350_jd9853.c`).

Without `M33MU_JD9853` the firmware waits about a second for TE at boot, spinning
on a thread yield, which costs some 20 s of wall time, and then runs without a
display. With it the panel is found and frames go out: the firmware starts a
frame on a TE rising edge (a GPIO interrupt) and sends it by DMA to the HSTX
FIFO, which takes every word at once. With `M33MU_JD9853_FRAME` the model
keeps each frame (chip select low, a 4-word header, then the canvas bytes) and
replaces the file with it; that is the firmware's canvas byte for byte, the
same as the RPC screen stream gives, at no cost to the firmware.

When the next tick is less than 4 ms away, FreeRTOS does not sleep: the idle
task spins until the next interrupt, and the emulator runs every instruction
of it, some 20 times slower than the chip while the UI is busy.
`M33MU_IDLE_SLEEP=1` makes such spinning a sleep, for any code, without
symbols. The run loop keeps the CPU state (core and FPU registers, flags,
stack pointers, CONTROL, masks) at its last check points; when the core is
back at one of them with the same state and nothing happened in between (no
memory write by any master, no device access, no coprocessor instruction:
`mm_activity`, which also counts the stacking of every exception), it has only
read memory that did not change and come to the same state again, so it
would go round the same way until an interrupt. It sleeps until an interrupt
or until another master writes memory. Loops that poll a device, a timer or a
GPIO are not fixed points and run as they are. The UARTs move a character per
character time while the core sleeps, as they do while it runs.

A sleeping core wakes at the next of: SysTick, an armed TIMER0/1 alarm, a
device model's event, the next UART character, the `run-for` deadline. So an
alarm (a pico-sdk `sleep_us`, an alarm pool) fires at its microsecond.

GPIO interrupts work as on the chip for core 0: `INTR` (input levels, edges
latched in virtual time and cleared by writing 1), `PROC0_INTE`/`INTF`/`INTS`
and the secure `IRQSUMMARY` raise `IO_IRQ_BANK0`. Edges of the device models'
pins (PCAL6416A INT, TE) reach the firmware this way.

Debugging: `M33MU_PL011_TRACE`, `M33MU_DMA_TRACE`, `M33MU_STUB_TRACE`,
`M33MU_NVIC_TRACE`, `M33MU_PIO_DUMP`, `M33MU_PC_SAMPLE=<cycles>`, and the
probes `M33MU_PROBE_LOG`, `M33MU_PROBE_FN`, `M33MU_PROBE_DMA_PIO`
(`rp2350_extra.c`).

## I2C1 scripted master

With `M33MU_I2C1_MASTER` set, I2C1 works in slave mode and a script plays
the CPU side of the bus (the firmware's I2C slave is at 0x69). One command per
line, `#` starts a comment, addresses and bytes in hex, counts and times in
decimal:

| Command | Meaning |
|---|---|
| `wait_log <text>` | wait until `<text>` shows up in the RTT log (needs `M33MU_RTT`) |
| `delay_ms <n>`, `delay_us <n>` | wait, emulated time |
| `gap_us <n>` | bus free time before each later START |
| `irq_hold_us <n>` | for the next `n` us the I2C1 IRQ line reads low to the NVIC, as if the firmware sat in a critical section; the FIFOs keep working |
| `write <addr> <byte>...` | START, address + W, the bytes, STOP |
| `read <addr> <n>` | START, address + R, `n` bytes, STOP |
| `write_read <addr> <byte>... : <n>` | write, repeated START, read `n` bytes, STOP |
| `log <text>` | copy `<text>` to the log |

Example: two short register writes while the IRQ is held off, then read them
back:

```
wait_log enabling I2C slave mode
delay_ms 50
irq_hold_us 3000
write 69 03 10 11 11
write 69 03 16 22 22
delay_ms 10
write_read 69 03 10 : 8
```

Each command logs a `RESULT` line with what came back. With the firmware at
`b2df0ff` (dev, 2026-11-09) the two writes run together
([mcu-firmware#263](https://github.com/flipperdevices/flipperone-mcu-firmware/issues/263)),
so the address of the second one lands in the registers after the first:

```
RESULT line=7 write_read 69 03 10 : 8 -> OK read: 11 11 03 16 22 22 00 00
```

An image that keeps the two writes apart reads `11 11 00 00 00 00 22 22`.

[scripts/flipper-one](../scripts/flipper-one/README.md) has the scripts used
for #263 and #284, a runner and a checker.

DMA moves data at once, except to or from a PIO FIFO, where it follows the
FIFO's DREQ as on the chip: a channel whose FIFO is full (TX) or empty (RX)
stays BUSY with the rest of its count while the core runs, and goes on after
the state machine cycles that make room or data. A channel whose state
machine never moves stays BUSY; the exit report lists it.

## Not modelled

- Time is emulated time. Durations in the logs are not board timings.
- The I2C models work at byte level: no SCL/SDA waveforms, set-up and hold
  times, glitch filter or arbitration.
- In I2C1 slave mode `IC_DATA_CMD` bit 11 (FIRST_DATA_BYTE) is set on the
  first byte after an address. Bit 10 (RESTART) always reads 0.
- The scripted master is not a model of the RK3576 I2C controller or of a
  Linux driver.
- The INA219 and PCAL6416A models answer the registers the firmware uses;
  they are not models of the silicon.
- GPIO interrupts: `INOVER`/`IRQOVER`, the non-secure line, core 1 and
  dormant wake.
- The display panel beyond its TE pin and the capture of the frames sent to
  it: its register commands are not decoded.
- The board parts left out are listed in
  [the testing guide](flipper-one-testing.md#the-board).
