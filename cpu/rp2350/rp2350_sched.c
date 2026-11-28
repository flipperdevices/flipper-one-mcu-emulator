/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Events of the device models in emulated time, see rp2350_sched.h.  A short
 * list scanned linearly: the models arm a handful of events at most.
 */
#include <stdio.h>
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_timers.h"

#define MAX_EV 64u

static struct mm_rp2350_ev *g_list[MAX_EV];
static mm_u32 g_n;
static mm_u64 g_earliest = (mm_u64)-1; /* cycle of the earliest armed event */

static void recompute(void)
{
    mm_u32 i;
    g_earliest = (mm_u64)-1;
    for (i = 0; i < g_n; i++)
        if (g_list[i]->armed && g_list[i]->at < g_earliest) g_earliest = g_list[i]->at;
}

void mm_rp2350_ev_init(struct mm_rp2350_ev *ev, mm_rp2350_ev_fn fn, void *ctx)
{
    ev->fn = fn;
    ev->ctx = ctx;
    ev->at = 0u;
    ev->armed = MM_FALSE;
    if (ev->listed) return;
    if (g_n >= MAX_EV) {
        fprintf(stderr, "[SCHED] more than %u model events\n", (unsigned)MAX_EV);
        return;
    }
    g_list[g_n++] = ev;
    ev->listed = MM_TRUE;
}

void mm_rp2350_ev_arm(struct mm_rp2350_ev *ev, mm_u64 at)
{
    ev->at = at;
    ev->armed = MM_TRUE;
    if (at < g_earliest) g_earliest = at;
}

mm_u64 mm_rp2350_us_to_cycles(mm_u64 us)
{
    return us * (mm_rp2350_cpu_hz() / 1000000ull);
}

void mm_rp2350_ev_arm_us(struct mm_rp2350_ev *ev, mm_u64 us)
{
    mm_rp2350_ev_arm(ev, mm_rp2350_now_cycles() + mm_rp2350_us_to_cycles(us));
}

void mm_rp2350_ev_cancel(struct mm_rp2350_ev *ev)
{
    if (!ev->armed) return;
    ev->armed = MM_FALSE;
    if (ev->at == g_earliest) recompute();
}

void mm_rp2350_ev_run(void)
{
    mm_u64 now;
    mm_u32 i, guard;
    if (g_earliest == (mm_u64)-1) return;
    now = mm_rp2350_now_cycles();
    if (now < g_earliest) return;
    /* a callback may arm events, its own included, that are due already */
    for (guard = 0; guard < 1000u && g_earliest <= now; guard++) {
        struct mm_rp2350_ev *due = 0;
        for (i = 0; i < g_n; i++) {
            struct mm_rp2350_ev *ev = g_list[i];
            if (ev->armed && ev->at <= now && (due == 0 || ev->at < due->at)) due = ev;
        }
        if (due == 0) break;
        due->armed = MM_FALSE;
        recompute();
        due->fn(due->ctx, due->at);
    }
    recompute();
}

mm_u64 mm_rp2350_ev_next(void)
{
    mm_u64 now;
    if (g_earliest == (mm_u64)-1) return (mm_u64)-1;
    now = mm_rp2350_now_cycles();
    return g_earliest > now ? g_earliest - now : 0u;
}
