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
#include "rp2350/rp2350_ws2812.h"
#include "rp2350/rp2350_pwm.h"
#include "rp2350/rp2350_jack.h"
#include "rp2350/rp2350_adc.h"
#include "rp2350/rp2350_host.h"
#include "rp2350/rp2350_usbhost.h"
#include "rp2350/rp2350_bootrom.h"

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
    if (sscanf(args, "%u %3s", &n, level) != 2 || n > 47u ||
        (strcmp(level, "0") != 0 && strcmp(level, "1") != 0 && strcmp(level, "z") != 0)) {
        snprintf(out, out_len, "gpio <0..47> 0|1|z");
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

static int cmd_jack(const char *args, char *out, size_t out_len)
{
    char name[16], value[32];
    while (*args == ' ') args++;
    if (*args == '\0') {
        if (mm_rp2350_jack_state(out, out_len)) return 1;
        snprintf(out, out_len, "jack: the model is off (M33MU_JACK=1)");
        return -1;
    }
    if (sscanf(args, "%15s %31s", name, value) != 2) {
        snprintf(out, out_len, "jack [plug|key|micbias|mic_ohm <value>]");
        return -1;
    }
    if (!mm_rp2350_jack_set(name, value, out, out_len)) return -1;
    out[0] = '\0';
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

static int cmd_host(const char *args, char *out, size_t out_len)
{
    char name[16], value[32];
    int n;
    while (*args == ' ') args++;
    if (*args == '\0') {
        if (mm_rp2350_host_state(out, out_len)) return 1;
        snprintf(out, out_len, "host: the model is off (M33MU_HOST=1)");
        return -1;
    }
    value[0] = '\0';
    n = sscanf(args, "%15s %31s", name, value);
    if (n < 1) {
        snprintf(out, out_len, "host [<input> [<value>]]");
        return -1;
    }
    if (!mm_rp2350_host_set(name, value, out, out_len)) return -1;
    out[0] = '\0';
    return 1;
}

static int rp2350_monitor(const char *cmd, char *out, size_t out_len)
{
    if (strcmp(cmd, "i2c1") == 0 || strncmp(cmd, "i2c1 ", 5) == 0) return cmd_i2c1(cmd + 4, out, out_len);
    if (strncmp(cmd, "dev ", 4) == 0) return cmd_dev(cmd + 4, out, out_len);
    if (strncmp(cmd, "gpio ", 5) == 0) return cmd_gpio(cmd + 5, out, out_len);
    if (strcmp(cmd, "ws2812") == 0) {
        if (mm_rp2350_ws2812_state(out, out_len)) return 1;
        snprintf(out, out_len, "ws2812: the model is off (M33MU_WS2812=1)");
        return -1;
    }
    if (strcmp(cmd, "jack") == 0 || strncmp(cmd, "jack ", 5) == 0) return cmd_jack(cmd + 4, out, out_len);
    if (strcmp(cmd, "bootsel") == 0) {
        mm_rp2350_bootsel_state(out, out_len);
        return 1;
    }
    if (strcmp(cmd, "usb") == 0 || strncmp(cmd, "usb ", 4) == 0) return mm_rp2350_usbhost_monitor(cmd + 3, out, out_len);
    if (strcmp(cmd, "host") == 0 || strncmp(cmd, "host ", 5) == 0) return cmd_host(cmd + 4, out, out_len);
    if (strcmp(cmd, "adc") == 0 || strncmp(cmd, "adc ", 4) == 0) return cmd_adc(cmd + 3, out, out_len);
    if (strcmp(cmd, "pwm") == 0) {
        if (mm_rp2350_pwm_state(out, out_len)) return 1;
        snprintf(out, out_len, "pwm: the model is off (M33MU_PWM=1)");
        return -1;
    }
    return 0;
}

void mm_rp2350_monitor_register(void)
{
    mm_gdb_set_monitor_hook(rp2350_monitor);
}
