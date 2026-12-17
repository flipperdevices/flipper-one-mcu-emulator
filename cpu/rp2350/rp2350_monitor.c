/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * GDB monitor commands of the RP2350 device models (docs/gdb-monitor.md):
 *
 *   dev list                                 the I2C devices, one per line
 *   dev <i2c0|i2c1|pio> <addr> set <name> <value>
 *                                            set a physical input of a model
 *   gpio <n> 0|1|z                           drive GPIOn from outside, or let
 *                                            it go
 *   i2c1 <command>                           queue a command for the live I2C1
 *                                            master (rp2350_i2c1_master.c)
 *   i2c1                                     its state and last result
 *   ws2812                                   the LED chains: power and the
 *                                            colour of every LED (rrggbb)
 *   pwm                                      the Power LED, the backlight and
 *                                            the PWM pins they hang on
 *   jack [<input> <value>]                   the 3.5 mm jack: its state, or set
 *                                            plug, key, micbias, mic_ohm
 *   adc [<ch> <mV>|off]                      the ADC inputs, or hold a channel
 *                                            at a voltage / let it go
 *   host [<input> [<value>]]                 the host CPU model: its state, or
 *                                            an input (suspend, reboot, ...)
 *   usb [attach|dtr|reset|write|read ...]    the USB host model (a PC)
 *   bootsel                                  BOOTSEL: whether the core waits in
 *                                            it, the last reboot() parameters
 *
 * They run while the core is halted, so what they change takes effect at
 * that point of virtual time.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m33mu/gdbstub.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_i2c1_master.h"
#include "rp2350/rp2350_models.h"
#include "rp2350/rp2350_adc.h"
#include "rp2350/rp2350_bootrom.h"
#include "rp2350/rp2350_pads.h"

static const char *const k_bus_names[MM_RP2350_I2C_BUSES] = {"i2c0", "i2c1", "pio"};

static int cmd_dev(const char *args, char *out, size_t out_len)
{
    char bus_name[16], name[32], value[96], verb[8];
    unsigned addr;
    mm_u32 bus;
    if (strcmp(args, "list") == 0) {
        size_t pos = 0;
        mm_u32 b, i;
        for (b = 0; b < MM_RP2350_I2C_BUSES; ++b) {
            mm_u8 a;
            const char *n;
            for (i = 0; mm_rp2350_i2c_dev_get(b, i, &a, &n); ++i) {
                int w = snprintf(out + pos, out_len - pos, "%s 0x%02x %s\n", k_bus_names[b], (unsigned)a, n);
                if (w < 0 || (size_t)w >= out_len - pos) return 1;
                pos += (size_t)w;
            }
        }
        return 1;
    }
    if (sscanf(args, "%15s %x %7s %31s %95s", bus_name, &addr, verb, name, value) != 5 ||
        strcmp(verb, "set") != 0) {
        snprintf(out, out_len, "dev list | dev <i2c0|i2c1|pio> <addr> set <name> <value>");
        return -1;
    }
    if (!mm_rp2350_i2c_bus_by_name(bus_name, &bus)) {
        snprintf(out, out_len, "dev: bus is i2c0, i2c1 or pio");
        return -1;
    }
    if (addr > 0x7fu || !mm_rp2350_i2c_dev_set(bus, (mm_u8)addr, name, value, out, out_len)) {
        if (addr > 0x7fu) snprintf(out, out_len, "dev: 7-bit address");
        return -1;
    }
    out[0] = '\0';
    return 1;
}

static int cmd_gpio(const char *args, char *out, size_t out_len)
{
    unsigned n;
    char level[4];
    int got = sscanf(args, "%u %3s", &n, level);
    if (got == 1 && n <= 47u) {
        snprintf(out, out_len, "%u\n", (unsigned)((mm_rp2350_pads_levels() >> n) & 1u));
        return 1;
    }
    if (got != 2 || n > 47u ||
        (strcmp(level, "0") != 0 && strcmp(level, "1") != 0 && strcmp(level, "z") != 0)) {
        snprintf(out, out_len, "gpio <0..47> [0|1|z]");
        return -1;
    }
    mm_rp2350_gpio_set_external(n, level[0] == 'z' ? -1 : (level[0] - '0'));
    return 1;
}

static int cmd_i2c1(const char *args, char *out, size_t out_len)
{
    while (*args == ' ') args++;
    if (*args == '\0') {
        mm_rp2350_i2c1_master_state(out, out_len);
        return 1;
    }
    {
        int line = mm_rp2350_i2c1_master_submit(args, out, out_len);
        if (line <= 0) return -1;
        snprintf(out, out_len, "line=%d\n", line);
    }
    return 1;
}

static int cmd_adc(const char *args, char *out, size_t out_len)
{
    unsigned ch;
    char value[16];
    while (*args == ' ') args++;
    if (*args == '\0') {
        mm_rp2350_adc_state(out, out_len);
        return 1;
    }
    if (sscanf(args, "%u %15s", &ch, value) != 2 || ch >= MM_RP2350_ADC_CHANNELS) {
        snprintf(out, out_len, "adc [<0..8> <mV>|off]");
        return -1;
    }
    mm_rp2350_adc_set_mv(ch, strcmp(value, "off") == 0 ? -1 : atoi(value));
    out[0] = '\0';
    return 1;
}

static int rp2350_monitor(const char *cmd, char *out, size_t out_len)
{
    if (strcmp(cmd, "i2c1") == 0 || strncmp(cmd, "i2c1 ", 5) == 0) return cmd_i2c1(cmd + 4, out, out_len);
    if (strncmp(cmd, "dev ", 4) == 0) return cmd_dev(cmd + 4, out, out_len);
    if (strncmp(cmd, "gpio ", 5) == 0) return cmd_gpio(cmd + 5, out, out_len);
    if (strcmp(cmd, "bootsel") == 0) {
        mm_rp2350_bootsel_state(out, out_len);
        return 1;
    }
    if (strcmp(cmd, "adc") == 0 || strncmp(cmd, "adc ", 4) == 0) return cmd_adc(cmd + 3, out, out_len);
    return mm_rp2350_models_monitor(cmd, out, out_len); /* the board models */
}

void mm_rp2350_monitor_register(void)
{
    mm_gdb_set_monitor_hook(rp2350_monitor);
    mm_gdb_set_power_cycle_hook(mm_rp2350_models_power_cycle);
}
