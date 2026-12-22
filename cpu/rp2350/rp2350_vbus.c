/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * The VBUS net, see rp2350_vbus.h.  Not an electrical model: the net goes up
 * to the highest source at once (sources ramp themselves if they need to);
 * with no source above its level it decays exponentially towards the highest
 * source in 1 ms steps: a time constant of 30 ms with the charger's pull-down
 * on (6 kOhm on about 5 uF), 100 ms without.  Below 50 mV above the target
 * it is at the target.  The test's source sets the level at once, both ways.
 * A leak is a weak source behind a resistance: its level is divided by the
 * pull-down when that is on.
 */
#include <stdio.h>
#include <stdlib.h>
#include "rp2350/rp2350_vbus.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_timers.h"

#define MAX_LISTEN 8u
#define STEP_US 1000u
#define TAU_PD_US 30000u
#define TAU_LEAK_US 100000u
#define PULLDOWN_KOHM 6u

static struct {
    mm_u32 src[MM_RP2350_VBUS_NSRC];
    mm_bool pulldown;
    mm_u32 leak_mv, leak_kohm;
    mm_u32 mv;
    struct mm_rp2350_ev step;
    mm_bool step_init;
    mm_rp2350_vbus_fn fn[MAX_LISTEN];
    void *ctx[MAX_LISTEN];
    mm_u32 n;
} g;

static mm_u32 target(void)
{
    mm_u32 i, t = 0u, leak = g.leak_mv;
    for (i = 0; i < MM_RP2350_VBUS_NSRC; i++)
        if (g.src[i] > t) t = g.src[i];
    if (g.pulldown) leak = (mm_u32)((mm_u64)leak * PULLDOWN_KOHM / (PULLDOWN_KOHM + g.leak_kohm));
    return leak > t ? leak : t;
}

static void notify(mm_u64 t)
{
    mm_u32 i;
    for (i = 0; i < g.n; i++) g.fn[i](g.ctx[i], t, g.mv);
}

static void on_step(void *ctx, mm_u64 at);

static void settle(mm_u64 t)
{
    mm_u32 tgt = target();
    if (!g.step_init) {
        mm_rp2350_ev_init(&g.step, on_step, 0);
        g.step_init = MM_TRUE;
    }
    if (tgt >= g.mv) {
        mm_rp2350_ev_cancel(&g.step);
        if (tgt != g.mv) {
            g.mv = tgt;
            notify(t);
        }
        return;
    }
    if (!g.step.armed) mm_rp2350_ev_arm(&g.step, t + mm_rp2350_us_to_cycles(STEP_US));
}

static void on_step(void *ctx, mm_u64 at)
{
    mm_u32 tgt = target();
    mm_u64 tau = g.pulldown ? TAU_PD_US : TAU_LEAK_US;
    mm_u32 drop;
    (void)ctx;
    if (g.mv <= tgt) {
        settle(at);
        return;
    }
    /* v -= (v - target) * step / tau, at least 1 mV */
    drop = (mm_u32)((mm_u64)(g.mv - tgt) * STEP_US / tau);
    if (drop == 0u) drop = 1u;
    g.mv -= drop;
    if (g.mv < tgt + 50u) g.mv = tgt;
    notify(at);
    if (g.mv > tgt) mm_rp2350_ev_arm(&g.step, at + mm_rp2350_us_to_cycles(STEP_US));
}

void mm_rp2350_vbus_set_source(enum mm_rp2350_vbus_src src, mm_u32 mv)
{
    if ((mm_u32)src >= MM_RP2350_VBUS_NSRC || g.src[src] == mv) return;
    g.src[src] = mv;
    if (src == MM_RP2350_VBUS_TEST && g.mv > target()) {
        /* a test forces the level: no decay */
        mm_rp2350_ev_cancel(&g.step);
        g.mv = target();
        notify(mm_rp2350_now_cycles());
    }
    settle(mm_rp2350_now_cycles());
}

mm_u32 mm_rp2350_vbus_source(enum mm_rp2350_vbus_src src)
{
    return (mm_u32)src < MM_RP2350_VBUS_NSRC ? g.src[src] : 0u;
}

void mm_rp2350_vbus_set_pulldown(mm_bool on)
{
    g.pulldown = on ? MM_TRUE : MM_FALSE;
    settle(mm_rp2350_now_cycles());
}

void mm_rp2350_vbus_set_leak(mm_u32 mv, mm_u32 kohm)
{
    g.leak_mv = mv;
    g.leak_kohm = kohm;
    settle(mm_rp2350_now_cycles());
}

mm_u32 mm_rp2350_vbus_mv(void)
{
    return g.mv;
}

void mm_rp2350_vbus_listen(mm_rp2350_vbus_fn fn, void *ctx)
{
    if (g.n >= MAX_LISTEN) return;
    g.fn[g.n] = fn;
    g.ctx[g.n] = ctx;
    g.n++;
}
