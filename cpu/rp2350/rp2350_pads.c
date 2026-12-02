/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * GPIO lines: what the MCU drives on each and what the board's parts do to
 * it, resolved to one level that SIO, the PIO blocks and the GPIO interrupts
 * all read.
 *
 * Per line, in this order:
 *   the MCU's drive where its output is enabled, else the stronger of its
 *   pad pull and the board's resistor on the line;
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
#include "rp2350/rp2350_timers.h"

#define MAX_DRIVERS 16
#define MAX_SOURCES 8
#define MAX_WATCHERS 16

/* The RP2350 pad pull, about 50k: a board resistor below it wins over it. */
#define PAD_PULL_OHMS 50000u

/* Flipper One's resistors on the MCU's lines (Control A.4 and Main A.4
 * schematics; through the X4/X8 interconnect where the line goes on). */
static const struct {
    int gpio;
    mm_bool up;
    mm_u32 ohms;
} k_board_pulls[] = {
    {0, MM_TRUE, 10000u},   /* QSPI_SS1, R24 */
    {1, MM_FALSE, 100000u}, /* nBOOT_DISABLE, R93 */
    {5, MM_FALSE, 100000u}, /* DISPLAY_TE, R59 */
    {7, MM_FALSE, 100000u}, /* Haptic_EN, R82 */
    {9, MM_TRUE, 2200u},    /* TOUCHPAD_RDY, R77 */
    {11, MM_FALSE, 100000u}, /* LED_POWER_EN, R3 */
    {13, MM_FALSE, 100000u}, /* DISPLAY_BACKLIGHT_EN, R62 */
    {20, MM_TRUE, 2200u},   /* I2C control SDA, R19 */
    {21, MM_TRUE, 2200u},   /* I2C control SCL, R20 */
    {22, MM_TRUE, 4700u},   /* I2C main SDA, R21 */
    {23, MM_TRUE, 4700u},   /* I2C main SCL, R22 */
    {25, MM_TRUE, 47000u},  /* CPU SPI CS, R23 */
    {34, MM_TRUE, 47000u},  /* AUDIO_HEADSET_INT, R403 on Main */
    /* MAIN_BOARD_RESET, R86; on Main it reaches EXPANDER_RSTn and RESET_L
     * through diodes that pass only a low, each with its own pull-up */
    {38, MM_TRUE, 10000u},
    {39, MM_TRUE, 47000u},  /* MAIN_EXPANDER_INTn, R16 on Main */
    {42, MM_TRUE, 47000u},  /* CPU_INTn, R9 on Main */
    {43, MM_TRUE, 10000u},  /* KEY_LED_EXPANDER_RSTn, R31 */
    {46, MM_TRUE, 10000u},  /* KEY_LED_EXPANDER_INTn, R30 */
};
#define N_BOARD_PULLS (sizeof(k_board_pulls) / sizeof(k_board_pulls[0]))

/* the board's pulls: those that beat the pad's pull, those that do not */
static mm_u64 g_strong, g_strong_up, g_weak, g_weak_up;
static mm_bool g_pulls_done;

static void board_pulls(void)
{
    size_t i;
    if (g_pulls_done) return;
    for (i = 0; i < N_BOARD_PULLS; ++i) {
        mm_u64 bit = 1ull << k_board_pulls[i].gpio;
        mm_bool strong = k_board_pulls[i].ohms < PAD_PULL_OHMS ? MM_TRUE : MM_FALSE;
        if (strong) g_strong |= bit;
        else g_weak |= bit;
        if (k_board_pulls[i].up && strong) g_strong_up |= bit;
        if (k_board_pulls[i].up && !strong) g_weak_up |= bit;
    }
    g_pulls_done = MM_TRUE;
}

/* Lines an undriven MCU pad leaves high: the board's strong pulls, then the
 * pad's own pull, then the board's weak ones. */
static mm_u64 pulled_up(void)
{
    mm_u64 pu = mm_rp2350_pad_pullups(), pd = mm_rp2350_pad_pulldowns();
    board_pulls();
    return g_strong_up | (pu & ~g_strong) | (g_weak_up & ~g_strong & ~(pu | pd));
}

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

static struct {
    mm_u64 mask;
    mm_rp2350_pad_watch_fn fn;
    void *ctx;
} g_watch[MAX_WATCHERS];
static int g_n_watch;
static mm_u64 g_watched;
static mm_bool g_watch_have; /* the last levels below are valid */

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
    mm_rp2350_pads_changed();
}

void mm_rp2350_pads_release(int id, mm_u64 mask)
{
    if (id < 0 || id >= g_n_drv || (g_drv[id].valid & mask) == 0u) return;
    g_drv[id].valid &= ~mask;
    g_drv[id].high &= ~mask;
    fold();
    mm_rp2350_pads_changed();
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

mm_u64 mm_rp2350_pads_resolve(mm_u64 oe, mm_u64 out)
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
    level = (out & oe) | (pulled_up() & und) | (od_high & und);
    level = (level & ~(st_valid & und)) | (st_high & st_valid & und);
    return level & ~od_low;
}

mm_u64 mm_rp2350_pads_levels(void)
{
    mm_u64 oe, out;
    mm_rp2350_pads_mcu(&oe, &out);
    return mm_rp2350_pads_resolve(oe, out);
}

void mm_rp2350_pads_watch(mm_u64 mask, mm_rp2350_pad_watch_fn fn, void *ctx)
{
    int i;
    for (i = 0; i < g_n_watch; ++i) {
        if (g_watch[i].fn == fn && g_watch[i].ctx == ctx) return;
    }
    if (g_n_watch >= MAX_WATCHERS || fn == 0 || mask == 0u) return;
    g_watch[g_n_watch].mask = mask;
    g_watch[g_n_watch].fn = fn;
    g_watch[g_n_watch].ctx = ctx;
    g_n_watch++;
    g_watched |= mask;
    g_watch_have = MM_FALSE;
}

void mm_rp2350_pads_changed(void)
{
    static mm_bool busy, again;
    static mm_u64 sig[6], last;
    mm_u64 now[6], oe, out, level, changed;
    int i;
    if (g_n_watch == 0) return;
    if (busy) { /* a watcher moved a line: once more when it is done */
        again = MM_TRUE;
        return;
    }
    busy = MM_TRUE;
    do {
        again = MM_FALSE;
        /* what moves a watched line, sources aside (they change with time,
         * not with a write) */
        mm_rp2350_pads_mcu(&oe, &out);
        now[0] = oe & g_watched;
        now[1] = out & g_watched;
        now[2] = pulled_up() & g_watched;
        now[3] = g_od_low & g_watched;
        now[4] = g_st_valid & g_watched;
        now[5] = (g_st_high | g_od_high) & g_watched;
        if (g_watch_have && memcmp(now, sig, sizeof(now)) == 0) break;
        memcpy(sig, now, sizeof(now));
        level = mm_rp2350_pads_resolve(oe, out) & g_watched;
        changed = g_watch_have ? (level ^ last) : g_watched;
        last = level;
        g_watch_have = MM_TRUE;
        if (changed == 0u) continue;
        for (i = 0; i < g_n_watch; ++i) {
            if ((g_watch[i].mask & changed) != 0u) {
                g_watch[i].fn(g_watch[i].ctx, mm_rp2350_now_cycles(), g_watch[i].mask & changed, level);
            }
        }
    } while (again);
    busy = MM_FALSE;
}
