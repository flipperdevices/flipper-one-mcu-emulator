/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * The wire trace (M33MU_PD_TRACE=<file>), see rp2350_trace.h. Events:
 *   frame  {t, end, from, sop, hex, crc_ok, overlap}: a frame or reset signal
 *   cc     {ours, theirs, vconn, partner_vconn}: the terminations, VCONN
 *   vbus   {mv}: VBUS, in 50 mV steps
 *   sink   {ma, ilim}: the most the board may draw from VBUS
 *   otg    {mv}: what the charger puts on VBUS itself
 *   bist   {on}: BIST Carrier Mode 2
 */
#include <stdio.h>
#include <stdlib.h>
#include "rp2350/rp2350_trace.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_vbus.h"

static struct {
    FILE *f;
    mm_bool opened;
    mm_bool cc_valid;
    const char *ours[2], *theirs[2];
    int vconn;
    mm_bool pvconn;
    mm_u32 mv;      /* VBUS last traced */
    mm_u32 sink_ma; /* the sink limit last traced, + 1 (0: none yet) */
    mm_bool sink_ilim;
    mm_u32 otg_mv;  /* our own VBUS last traced, + 1 (0: none yet) */
    int pulldown;   /* the pull-down last traced: 2 on, 1 off, 0 none yet */
} g;

static const char *const k_sop[] = {"SOP", "SOP1", "SOP2", "SOP1_DBG", "SOP2_DBG", "HARD_RESET", "CABLE_RESET"};

static unsigned long long to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return (unsigned long long)(cycles / per_us);
}

static void on_vbus(void *ctx, mm_u64 t, mm_u32 mv)
{
    mm_u32 d = mv > g.mv ? mv - g.mv : g.mv - mv;
    (void)ctx;
    if (d < 50u && (mv == 0u) == (g.mv == 0u)) return;
    g.mv = mv;
    fprintf(g.f, "{\"t\":%llu,\"ev\":\"vbus\",\"mv\":%lu}\n", to_us(t), (unsigned long)mv);
    fflush(g.f);
}

void mm_trace_open(void)
{
    const char *p = getenv("M33MU_PD_TRACE");
    if (g.opened) return;
    g.opened = MM_TRUE;
    if (p == 0 || p[0] == '\0') return;
    g.f = fopen(p, "w");
    if (g.f != 0) mm_rp2350_vbus_listen(on_vbus, 0);
}

void mm_trace_frame(mm_u64 t0, mm_u64 t1, const char *from, const struct mm_pd_frame *f, mm_bool overlap)
{
    mm_u32 i;
    if (g.f == 0) return;
    fprintf(g.f, "{\"t\":%llu,\"end\":%llu,\"ev\":\"frame\",\"from\":\"%s\",\"sop\":\"%s\",\"hex\":\"", to_us(t0),
            to_us(t1), from, k_sop[f->sop]);
    if (f->sop != MM_PD_HARD_RESET && f->sop != MM_PD_CABLE_RESET)
        for (i = 0; i < f->n; i++) fprintf(g.f, "%02x", f->b[i]);
    fprintf(g.f, "\",\"crc_ok\":%s,\"overlap\":%s}\n", f->crc_ok ? "true" : "false", overlap ? "true" : "false");
    fflush(g.f);
}

void mm_trace_cc(mm_u64 t, const char *const ours[2], const char *const theirs[2], int vconn, mm_bool partner_vconn)
{
    if (g.f == 0) return;
    if (g.cc_valid && g.ours[0] == ours[0] && g.ours[1] == ours[1] && g.theirs[0] == theirs[0] &&
        g.theirs[1] == theirs[1] && g.vconn == vconn && g.pvconn == partner_vconn)
        return;
    g.cc_valid = MM_TRUE;
    g.ours[0] = ours[0];
    g.ours[1] = ours[1];
    g.theirs[0] = theirs[0];
    g.theirs[1] = theirs[1];
    g.vconn = vconn;
    g.pvconn = partner_vconn;
    fprintf(g.f,
            "{\"t\":%llu,\"ev\":\"cc\",\"ours\":[\"%s\",\"%s\"],\"theirs\":[\"%s\",\"%s\"],"
            "\"vconn\":%d,\"partner_vconn\":%s}\n",
            to_us(t), ours[0], ours[1], theirs[0], theirs[1], vconn, partner_vconn ? "true" : "false");
    fflush(g.f);
}

void mm_trace_sink(mm_u64 t, mm_u32 ma, mm_bool ilim)
{
    if (g.f == 0 || (g.sink_ma == ma + 1u && g.sink_ilim == ilim)) return;
    g.sink_ma = ma + 1u;
    g.sink_ilim = ilim;
    fprintf(g.f, "{\"t\":%llu,\"ev\":\"sink\",\"ma\":%lu,\"ilim\":%s}\n", to_us(t), (unsigned long)ma,
            ilim ? "true" : "false");
    fflush(g.f);
}

void mm_trace_otg(mm_u64 t, mm_u32 mv)
{
    if (g.f == 0 || g.otg_mv == mv + 1u) return;
    g.otg_mv = mv + 1u;
    fprintf(g.f, "{\"t\":%llu,\"ev\":\"otg\",\"mv\":%lu}\n", to_us(t), (unsigned long)mv);
    fflush(g.f);
}

void mm_trace_pulldown(mm_u64 t, mm_bool on)
{
    if (g.f == 0 || g.pulldown == (on ? 2 : 1)) return;
    g.pulldown = on ? 2 : 1;
    fprintf(g.f, "{\"t\":%llu,\"ev\":\"pulldown\",\"on\":%s}\n", to_us(t), on ? "true" : "false");
    fflush(g.f);
}

void mm_trace_bist(mm_u64 t, mm_bool on)
{
    if (g.f == 0) return;
    fprintf(g.f, "{\"t\":%llu,\"ev\":\"bist\",\"on\":%s}\n", to_us(t), on ? "true" : "false");
    fflush(g.f);
}
