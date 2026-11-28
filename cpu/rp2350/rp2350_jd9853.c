/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * TE output of the JD9853 display panel on the Flipper One.  It exists so
 * that a firmware which waits for TE before it sends a frame finds the panel
 * there; it is NOT a model of the panel: commands and pixels on the HSTX
 * lines are not decoded.
 *
 * Environment:
 *   M33MU_JD9853=1              enable (default: off, the TE pin stays as the
 *                               pad pull leaves it)
 *   M33MU_JD9853_TE=5           GPIO the TE output is wired to
 *   M33MU_JD9853_HZ=60          frame rate
 *   M33MU_JD9853_TE_US=1000     how long TE stays high in each frame
 *
 * TE is high for TE_US at the start of every frame, from virtual time 0 on,
 * whatever the panel was told (sleep, display off, TE off are not modelled).
 * The pin reads the TE level only while the MCU does not drive it.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_jd9853.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_timers.h"

static struct {
    int enabled; /* -1: environment not read yet */
    int pin;
    mm_u64 hz;
    mm_u64 te_us;
    mm_u64 last_frame; /* frame index at the previous take_rises */
} g = {-1, 5, 60u, 1000u, 0u};

static mm_u64 env_u64(const char *name, mm_u64 def)
{
    const char *v = getenv(name);
    if (v == 0 || v[0] == '\0') return def;
    return strtoull(v, 0, 0);
}

static void load_env(void)
{
    const char *v = getenv("M33MU_JD9853");
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    g.pin = (int)env_u64("M33MU_JD9853_TE", 5u);
    g.hz = env_u64("M33MU_JD9853_HZ", 60u);
    g.te_us = env_u64("M33MU_JD9853_TE_US", 1000u);
    if (g.pin < 0 || g.pin > 47) g.pin = 5;
    if (g.hz == 0u) g.hz = 60u;
    if (g.te_us == 0u || g.te_us * g.hz >= 1000000u) g.te_us = 1000000u / g.hz / 2u;
    printf("[JD9853] TE on GPIO%d, %llu Hz, high %llu us of each frame\n",
           g.pin, (unsigned long long)g.hz, (unsigned long long)g.te_us);
}

mm_bool mm_rp2350_jd9853_enabled(void)
{
    if (g.enabled < 0) load_env();
    return g.enabled ? MM_TRUE : MM_FALSE;
}

int mm_rp2350_jd9853_te_pin(void)
{
    return mm_rp2350_jd9853_enabled() ? g.pin : -1;
}

/* frame length and TE high time in system clock cycles */
static void timing(mm_u64 *period, mm_u64 *high)
{
    mm_u64 hz = mm_rp2350_cpu_hz();
    if (hz == 0u) hz = 150000000u;
    *period = hz / g.hz;
    *high = hz / 1000000u * g.te_us;
    if (*period == 0u) *period = 1u;
    if (*high == 0u || *high >= *period) *high = *period / 2u;
}

void mm_rp2350_jd9853_pads(mm_u64 *high, mm_u64 *low)
{
    mm_u64 period, hi;
    mm_u64 bit;
    if (!mm_rp2350_jd9853_enabled()) return;
    timing(&period, &hi);
    bit = 1ull << g.pin;
    if (mm_rp2350_now_cycles() % period < hi) {
        if (high != 0) *high |= bit;
    } else {
        if (low != 0) *low |= bit;
    }
}

mm_u64 mm_rp2350_jd9853_next_event(void)
{
    mm_u64 period, hi, now, in;
    if (!mm_rp2350_jd9853_enabled()) return (mm_u64)-1;
    timing(&period, &hi);
    now = mm_rp2350_now_cycles();
    in = now % period;
    return (in < hi) ? hi - in : period - in;
}

mm_u64 mm_rp2350_jd9853_take_rises(void)
{
    mm_u64 period, hi, frame, n;
    if (!mm_rp2350_jd9853_enabled()) return 0u;
    timing(&period, &hi);
    frame = mm_rp2350_now_cycles() / period;
    n = frame - g.last_frame;
    g.last_frame = frame;
    return n;
}
