/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * The board models of the Flipper One, one table: attach order, monitor
 * commands, counters at exit.  A new model is a file and a line here.
 */
#include <string.h>
#include "rp2350/rp2350_models.h"
#include "rp2350/rp2350_ina219.h"
#include "rp2350/rp2350_pcal6416.h"
#include "rp2350/rp2350_bq25798.h"
#include "rp2350/rp2350_bq28z620.h"
#include "rp2350/rp2350_ina4230.h"
#include "rp2350/rp2350_drv2605l.h"
#include "rp2350/rp2350_fusb302.h"
#include "rp2350/rp2350_upports.h"
#include "rp2350/rp2350_iqs7211e.h"
#include "rp2350/rp2350_ws2812.h"
#include "rp2350/rp2350_pwm.h"
#include "rp2350/rp2350_jack.h"
#include "rp2350/rp2350_host.h"
#include "rp2350/rp2350_usbhost.h"

/* The upper ports, the LED chains, the PWM outputs and the host follow the
 * Main Expander's outputs, the jack and the USB host the outside world: none
 * has a power_cycle of its own.
 *
 * Attach order matters where a model listens to another: the expanders
 * first, the host after the expander and the jack, the USB host's USB2.0_SEL
 * after the Main Expander. */
static const struct mm_rp2350_model k_models[] = {
    {"pcal6416", mm_rp2350_pcal6416_attach, 0, 0, mm_rp2350_pcal6416_stats, mm_rp2350_pcal6416_power_cycle},
    {"ina219", mm_rp2350_ina219_attach, 0, 0, mm_rp2350_ina219_stats, mm_rp2350_ina219_power_cycle},
    {"bq25798", mm_rp2350_bq25798_attach, 0, 0, mm_rp2350_bq25798_stats, mm_rp2350_bq25798_power_cycle},
    {"bq28z620", mm_rp2350_bq28z620_attach, 0, 0, mm_rp2350_bq28z620_stats, mm_rp2350_bq28z620_power_cycle},
    {"ina4230", mm_rp2350_ina4230_attach, 0, 0, mm_rp2350_ina4230_stats, mm_rp2350_ina4230_power_cycle},
    {"drv2605l", mm_rp2350_drv2605l_attach, 0, 0, mm_rp2350_drv2605l_stats, mm_rp2350_drv2605l_power_cycle},
    {"fusb302", mm_rp2350_fusb302_attach, 0, 0, mm_rp2350_fusb302_stats, mm_rp2350_fusb302_power_cycle},
    {"upports", mm_rp2350_upports_attach, 0, 0, mm_rp2350_upports_stats, 0},
    {"iqs7211e", mm_rp2350_iqs7211e_attach, 0, 0, mm_rp2350_iqs7211e_stats, mm_rp2350_iqs7211e_power_cycle},
    {"ws2812", mm_rp2350_ws2812_attach, "ws2812", mm_rp2350_ws2812_monitor, mm_rp2350_ws2812_stats, 0},
    {"pwm", mm_rp2350_pwm_attach, "pwm", mm_rp2350_pwm_monitor, mm_rp2350_pwm_stats, 0},
    {"jack", mm_rp2350_jack_attach, "jack", mm_rp2350_jack_monitor, mm_rp2350_jack_stats, 0},
    {"host", mm_rp2350_host_attach, "host", mm_rp2350_host_monitor, mm_rp2350_host_stats, 0},
    {"usbhost", mm_rp2350_usbhost_attach_expander, "usb", mm_rp2350_usbhost_monitor, mm_rp2350_usbhost_stats, 0},
};

#define N_MODELS (sizeof(k_models) / sizeof(k_models[0]))

void mm_rp2350_models_attach(void)
{
    static mm_bool done = MM_FALSE;
    size_t i;
    if (done) return;
    done = MM_TRUE;
    for (i = 0; i < N_MODELS; ++i) {
        if (k_models[i].attach != 0) k_models[i].attach();
    }
}

void mm_rp2350_models_stats(void)
{
    size_t i;
    for (i = 0; i < N_MODELS; ++i) {
        if (k_models[i].stats != 0) k_models[i].stats();
    }
}

int mm_rp2350_models_monitor(const char *cmd, char *out, size_t out_len)
{
    size_t i;
    for (i = 0; i < N_MODELS; ++i) {
        const char *name = k_models[i].monitor;
        size_t n;
        if (name == 0) continue;
        n = strlen(name);
        if (strncmp(cmd, name, n) == 0 && (cmd[n] == '\0' || cmd[n] == ' '))
            return k_models[i].monitor_fn(cmd + n, out, out_len);
    }
    return 0;
}

void mm_rp2350_models_power_cycle(void)
{
    size_t i;
    for (i = 0; i < N_MODELS; ++i) {
        if (k_models[i].power_cycle != 0) k_models[i].power_cycle();
    }
}
