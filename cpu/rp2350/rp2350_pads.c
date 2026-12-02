/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * GPIO lines: what the MCU drives on each and what the board's parts do to
 * it, resolved to one level that SIO, the PIO blocks and the GPIO interrupts
 * all read.
 *
 * Per line, in this order:
 *   the MCU's drive where its output is enabled, else its pad pull-up;
 *   an open-drain part's pull-up where the MCU does not drive;
 *   a strong part's level where the MCU does not drive;
 *   low where an open-drain part pulls low, whoever else drives the line.
 * A line nothing drives and nothing pulls up reads 0.  Contention between
 * the MCU and a strong part is not modelled: the MCU wins.
 */
#include <string.h>
#include "rp2350/rp2350_pads.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_pio.h"

#define MAX_DRIVERS 16
#define MAX_SOURCES 8

static struct {
    const char *name;
    enum mm_rp2350_pad_kind kind;
    mm_u64 valid;
    mm_u64 high;
} g_drv[MAX_DRIVERS];
static int g_n_drv;

static struct {
    const char *name;
    enum mm_rp2350_pad_kind kind;
    mm_rp2350_pad_fn fn;
    void *ctx;
} g_src[MAX_SOURCES];
static int g_n_src;

/* the pushed drivers, folded: open-drain lows and pull-ups, strong levels */
static mm_u64 g_od_low, g_od_high, g_st_valid, g_st_high;

static void fold(void)
{
    int i;
    g_od_low = g_od_high = g_st_valid = g_st_high = 0u;
    for (i = 0; i < g_n_drv; ++i) {
        if (g_drv[i].kind == MM_RP2350_PAD_OPEN_DRAIN) {
            g_od_low |= g_drv[i].valid & ~g_drv[i].high;
            g_od_high |= g_drv[i].valid & g_drv[i].high;
        } else {
            g_st_valid |= g_drv[i].valid;
            g_st_high = (g_st_high & ~g_drv[i].valid) | (g_drv[i].high & g_drv[i].valid);
        }
    }
}

int mm_rp2350_pads_driver(const char *name, enum mm_rp2350_pad_kind kind)
{
    int i;
    for (i = 0; i < g_n_drv; ++i) {
        if (strcmp(g_drv[i].name, name) == 0) return i; /* attached again */
    }
    if (g_n_drv >= MAX_DRIVERS) return -1;
    g_drv[g_n_drv].name = name;
    g_drv[g_n_drv].kind = kind;
    g_drv[g_n_drv].valid = 0u;
    g_drv[g_n_drv].high = 0u;
    return g_n_drv++;
}

void mm_rp2350_pads_set(int id, mm_u64 mask, mm_u64 high)
{
    mm_u64 valid, level;
    if (id < 0 || id >= g_n_drv) return;
    valid = g_drv[id].valid | mask;
    level = (g_drv[id].high & ~mask) | (high & mask);
    if (valid == g_drv[id].valid && level == g_drv[id].high) return;
    g_drv[id].valid = valid;
    g_drv[id].high = level;
    fold();
}

void mm_rp2350_pads_release(int id, mm_u64 mask)
{
    if (id < 0 || id >= g_n_drv || (g_drv[id].valid & mask) == 0u) return;
    g_drv[id].valid &= ~mask;
    g_drv[id].high &= ~mask;
    fold();
}

void mm_rp2350_pads_get(int id, mm_u64 *high, mm_u64 *valid)
{
    if (id < 0 || id >= g_n_drv) {
        if (high != 0) *high = 0u;
        if (valid != 0) *valid = 0u;
        return;
    }
    if (high != 0) *high = g_drv[id].high;
    if (valid != 0) *valid = g_drv[id].valid;
}

void mm_rp2350_pads_source(const char *name, enum mm_rp2350_pad_kind kind, mm_rp2350_pad_fn fn, void *ctx)
{
    int i;
    for (i = 0; i < g_n_src; ++i) {
        if (g_src[i].fn == fn && g_src[i].ctx == ctx) return;
    }
    if (g_n_src >= MAX_SOURCES || fn == 0) return;
    g_src[g_n_src].name = name;
    g_src[g_n_src].kind = kind;
    g_src[g_n_src].fn = fn;
    g_src[g_n_src].ctx = ctx;
    g_n_src++;
}

void mm_rp2350_pads_mcu(mm_u64 *oe, mm_u64 *out)
{
    mm_u32 plo = 0u, phi = 0u, poe_lo = 0u, poe_hi = 0u;
    mm_u64 soe, sout, poe, pout, off;
    mm_rp2350_sio_drive(&soe, &sout);
    mm_rp2350_pio_pad_state(&plo, &phi, &poe_lo, &poe_hi);
    pout = (mm_u64)plo | ((mm_u64)phi << 32);
    poe = (mm_u64)poe_lo | ((mm_u64)poe_hi << 32);
    off = mm_rp2350_pad_output_off();
    if (oe != 0) *oe = (poe | soe) & ~off;
    if (out != 0) *out = ((pout & poe) | (sout & ~poe)) & ~off;
}

mm_u64 mm_rp2350_pads_resolve(mm_u64 oe, mm_u64 out, mm_u64 pullups)
{
    mm_u64 od_low = g_od_low, od_high = g_od_high, st_valid = g_st_valid, st_high = g_st_high;
    mm_u64 level, und = ~oe;
    int i;
    for (i = 0; i < g_n_src; ++i) {
        mm_u64 high = 0u, low = 0u;
        g_src[i].fn(g_src[i].ctx, &high, &low);
        if (g_src[i].kind == MM_RP2350_PAD_OPEN_DRAIN) {
            od_low |= low;
            od_high |= high;
        } else {
            st_valid |= high | low;
            st_high = (st_high & ~(high | low)) | high;
        }
    }
    level = (out & oe) | (pullups & und) | (od_high & und);
    level = (level & ~(st_valid & und)) | (st_high & st_valid & und);
    return level & ~od_low;
}

mm_u64 mm_rp2350_pads_levels(void)
{
    mm_u64 oe, out;
    mm_rp2350_pads_mcu(&oe, &out);
    return mm_rp2350_pads_resolve(oe, out, mm_rp2350_pad_pullups());
}
