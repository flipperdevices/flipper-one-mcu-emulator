/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Behavioural model of an Azoteq IQS7211E trackpad controller, as a device
 * in the I2C device table (on Flipper One: the control bus, I2C0, 0x56, RDY
 * on GPIO9).  It keeps the register map, opens communication windows on RDY,
 * runs reset, ATI and event mode as the firmware's driver expects them, and
 * reports the fingers and gestures a test sets.  Not modelled: capacitive
 * sensing, filters, a real ATI, gesture recognition (a test says which
 * gesture happened), the low-power modes and the ALP channel, the suspend and
 * watchdog features, clock stretching (a transfer outside a window is
 * answered at once), anything RDY pulled low by the MCU would do to the chip.
 *
 * Environment:
 *   M33MU_IQS7211E=1          enable (default: off)
 *   M33MU_IQS7211E_BUS=i2c0   i2c0, i2c1 or pio
 *   M33MU_IQS7211E_ADDR=0x56  7-bit address
 *   M33MU_IQS7211E_RDY=9      GPIO of RDY (open drain, pulled up on the board)
 *   M33MU_IQS7211E_LOG=<file> log ("-" or unset: stdout)
 * Inputs (`monitor dev i2c0 0x56 set ...`):
 *   touch <x>,<y>[,<strength>[,<area>]]   finger 1 down or moved
 *   touch2 <x>,<y>[,...]                   finger 2 down or moved
 *   release                                both fingers up
 *   gesture tap|double|triple|hold|palm|swipe_x+|swipe_x-|swipe_y+|swipe_y-
 *                                          reported once, in the next window
 *   reset                                  the chip resets by itself
 *
 * Registers (data sheet, memory map): 16 bits each, little-endian, a byte
 * address; the address moves on by one register after every two bytes.
 * 0x00 PRODUCT_NUM 0x0458, 0x01/0x02 version 1.3.  0x0A-0x1E are read-only
 * data: GESTURES 0x0E, INFO_FLAGS 0x0F (charging mode, re-ATI, SHOW_RESET,
 * number of fingers, movement), fingers 1 and 2 at 0x10-0x17 (X, Y, strength,
 * area; 0xFFFF for X and Y without a finger), touch states 0x18-0x1A.  The
 * rest is stored as written; X and Y resolution (0x43, 0x44) clamp the
 * fingers; ACTIVE_MODE_RR (0x28) is the report period, I2C_TIMEOUT (0x32) the
 * longest a window waits for a STOP.
 *   SYS_CONTROL 0x33: ACK_RESET clears SHOW_RESET; TP_RE_ATI sets RE_ATI
 *   for 50 ms (an ATI); SW_RESET resets the device once the window closes:
 *   registers back, SHOW_RESET, a window 20 ms later.  The command bits read
 *   back 0.
 *   CONFIG_SETTINGS 0x34: EVENT_MODE; then windows only for events, as
 *   enabled: TP_EVENT (movement and touches), TP_TOUCH_EVENT (a finger comes
 *   or goes), GESTURE_EVENT, RE_ATI_EVENT; a reset always opens one.
 * Windows: RDY low until a STOP to the device (or I2C_TIMEOUT, 100 ms if 0),
 * then released; every ACTIVE_MODE_RR (10 ms if 0) in stream mode, one report
 * period after an event in event mode.  The data a window reports is taken
 * when it opens; the gestures and movement it reported are cleared when it
 * closes, those that came while it was open go to the next one.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_iqs7211e.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_timers.h"

#define NREG 0x80u
#define R_GESTURES 0x0eu
#define R_INFO 0x0fu
#define R_F1 0x10u
#define R_F2 0x14u
#define R_TOUCH0 0x18u
#define R_RR 0x28u
#define R_I2C_TIMEOUT 0x32u
#define R_SYS 0x33u
#define R_CONFIG 0x34u
#define R_XRES 0x43u
#define R_YRES 0x44u
#define ATI_MS 50u
#define BOOT_MS 20u

/* INFO_FLAGS */
#define IF_RE_ATI 0x0010u
#define IF_SHOW_RESET 0x0080u
#define IF_MOVEMENT 0x0400u
/* CONFIG_SETTINGS */
#define CS_EVENT_MODE 0x0100u
#define CS_GESTURE_EVENT 0x0200u
#define CS_TP_EVENT 0x0400u
#define CS_RE_ATI_EVENT 0x0800u
#define CS_TP_TOUCH_EVENT 0x4000u

struct finger {
    mm_bool down;
    mm_u16 x, y, strength, area;
};

static struct {
    int enabled;
    FILE *log;
    mm_u32 bus;
    mm_u32 addr;
    int rdy;
    mm_u16 r[NREG];
    struct finger f[2];
    mm_u16 gesture;
    mm_bool moved;
    mm_bool moved_open;     /* moved again while a window was open */
    mm_bool event;          /* something for event mode to report */
    mm_bool open;           /* RDY low */
    mm_bool reset_pending;  /* SW_RESET once the window closes */
    struct mm_rp2350_ev ev_window;  /* the next window */
    struct mm_rp2350_ev ev_timeout; /* the open one times out */
    struct mm_rp2350_ev ev_ati;
    /* transfer */
    mm_u8 ptr;
    mm_u32 nbytes;
    mm_u8 lo;
    mm_bool addressed;
    mm_bool rw;
    mm_u64 n_windows;
    mm_u64 n_timeouts;
    mm_u64 n_resets;
} g = {.enabled = -1};

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return cycles / per_us;
}

static void logf_head(mm_u64 t, const char *what)
{
    fprintf(g.log, "t_us=%-10llu %-8s", (unsigned long long)to_us(t), what);
}

static mm_u32 rr_ms(void)
{
    return g.r[R_RR] ? g.r[R_RR] : 10u;
}

static mm_bool event_mode(void)
{
    return (g.r[R_CONFIG] & CS_EVENT_MODE) ? MM_TRUE : MM_FALSE;
}

static void rdy(mm_bool low)
{
    if (g.rdy >= 0) mm_rp2350_gpio_set_external((mm_u32)g.rdy, low ? 0 : 1);
}

static void regs_reset(void)
{
    memset(g.r, 0, sizeof(g.r));
    g.r[0x00] = 0x0458u;
    g.r[0x01] = 1u;
    g.r[0x02] = 3u;
    g.r[R_INFO] = IF_SHOW_RESET;
    g.gesture = 0u;
    g.moved = MM_FALSE;
}

/* the data registers from the fingers, at the start of a window */
static void snapshot(void)
{
    mm_u32 i, n = 0u;
    mm_u16 info = (mm_u16)(g.r[R_INFO] & (IF_RE_ATI | IF_SHOW_RESET));
    for (i = 0; i < 2u; i++) {
        mm_u32 base = i ? R_F2 : R_F1;
        const struct finger *f = &g.f[i];
        if (f->down) n++;
        g.r[base] = f->down ? f->x : 0xffffu;
        g.r[base + 1u] = f->down ? f->y : 0xffffu;
        g.r[base + 2u] = f->down ? f->strength : 0u;
        g.r[base + 3u] = f->down ? f->area : 0u;
    }
    info |= (mm_u16)(n << 8);
    if (g.moved) info |= IF_MOVEMENT;
    g.r[R_INFO] = info;
    g.r[R_GESTURES] = g.gesture;
    g.r[R_TOUCH0] = n ? 0x0001u : 0u; /* a channel in touch: enough for "something touches" */
}

static void schedule_window(mm_u64 t, mm_u32 ms)
{
    if (!g.ev_window.armed || g.ev_window.at > t + mm_rp2350_us_to_cycles((mm_u64)ms * 1000u))
        mm_rp2350_ev_arm(&g.ev_window, t + mm_rp2350_us_to_cycles((mm_u64)ms * 1000u));
}

static void open_window(mm_u64 t)
{
    mm_u32 timeout_ms = g.r[R_I2C_TIMEOUT] ? g.r[R_I2C_TIMEOUT] : 100u;
    if (g.open) return;
    snapshot();
    g.moved_open = MM_FALSE;
    if (g.r[R_GESTURES] != 0u || (g.r[R_INFO] & IF_MOVEMENT)) {
        logf_head(t, "WINDOW");
        fprintf(g.log, " reports gestures 0x%04x%s\n", (unsigned)g.r[R_GESTURES],
                (g.r[R_INFO] & IF_MOVEMENT) ? ", movement" : "");
        fflush(g.log);
    }
    g.open = MM_TRUE;
    g.event = MM_FALSE;
    g.n_windows++;
    rdy(MM_TRUE);
    mm_rp2350_ev_arm(&g.ev_timeout, t + mm_rp2350_us_to_cycles((mm_u64)timeout_ms * 1000u));
}

static void do_reset(mm_u64 t, const char *why)
{
    g.n_resets++;
    regs_reset();
    mm_rp2350_ev_cancel(&g.ev_ati);
    logf_head(t, "RESET");
    fprintf(g.log, " %s: registers back, SHOW_RESET; a window in %u ms\n", why, (unsigned)BOOT_MS);
    fflush(g.log);
    mm_rp2350_ev_cancel(&g.ev_window);
    schedule_window(t, BOOT_MS);
}

static void close_window(mm_u64 t, mm_bool timed_out)
{
    if (!g.open) return;
    g.open = MM_FALSE;
    rdy(MM_FALSE);
    mm_rp2350_ev_cancel(&g.ev_timeout);
    /* what the window reported is cleared; what came while it was open
     * waits for the next one */
    g.gesture &= (mm_u16)~g.r[R_GESTURES];
    if (!g.moved_open) g.moved = MM_FALSE;
    if (timed_out) {
        g.n_timeouts++;
        logf_head(t, "WINDOW");
        fprintf(g.log, " timed out, no STOP\n");
        fflush(g.log);
    }
    if (g.reset_pending) {
        g.reset_pending = MM_FALSE;
        do_reset(t, "SW_RESET");
        return;
    }
    if (!event_mode() || g.event || (g.r[R_INFO] & IF_SHOW_RESET)) schedule_window(t, rr_ms());
}

static void on_window(void *ctx, mm_u64 at)
{
    (void)ctx;
    open_window(at);
}

static void on_timeout(void *ctx, mm_u64 at)
{
    (void)ctx;
    close_window(at, MM_TRUE);
}

static void on_ati(void *ctx, mm_u64 at)
{
    (void)ctx;
    g.r[R_INFO] &= (mm_u16)~IF_RE_ATI;
    logf_head(at, "ATI");
    fprintf(g.log, " done\n");
    fflush(g.log);
    if (event_mode() && (g.r[R_CONFIG] & CS_RE_ATI_EVENT)) {
        g.event = MM_TRUE;
        schedule_window(at, rr_ms());
    }
}

/* something happened: event mode reports it if it is enabled */
static void raise_event(mm_u64 t, mm_u16 enable_mask)
{
    if (!event_mode()) return; /* stream mode reports it anyway */
    if (!(g.r[R_CONFIG] & enable_mask)) return;
    g.event = MM_TRUE;
    if (!g.open) schedule_window(t, rr_ms());
}

static void reg_written(mm_u64 t, mm_u8 a, mm_u16 v)
{
    if (a < 0x1fu || a >= NREG) return; /* read-only data */
    if (a == R_SYS) {
        g.r[R_SYS] = (mm_u16)(v & 0x0807u); /* mode select, suspend kept; commands read back 0 */
        if (v & 0x0080u) {
            g.r[R_INFO] &= (mm_u16)~IF_SHOW_RESET;
            logf_head(t, "SYS");
            fprintf(g.log, " ACK_RESET\n");
        }
        if (v & 0x0020u) {
            g.r[R_INFO] |= IF_RE_ATI;
            mm_rp2350_ev_arm(&g.ev_ati, t + mm_rp2350_us_to_cycles((mm_u64)ATI_MS * 1000u));
            logf_head(t, "SYS");
            fprintf(g.log, " TP_RE_ATI: ATI for %u ms\n", (unsigned)ATI_MS);
        }
        if (v & 0x0200u) {
            g.reset_pending = MM_TRUE;
            logf_head(t, "SYS");
            fprintf(g.log, " SW_RESET once the window closes\n");
        }
        fflush(g.log);
        return;
    }
    if (a == R_CONFIG && ((g.r[R_CONFIG] ^ v) & CS_EVENT_MODE)) {
        logf_head(t, "CONFIG");
        fprintf(g.log, " %s mode\n", (v & CS_EVENT_MODE) ? "event" : "stream");
        fflush(g.log);
    }
    g.r[a] = v;
}

/* ---- the device on its bus ---- */

static mm_bool dev_start(void *ctx, mm_u64 t, mm_u8 addr7, mm_bool read)
{
    (void)ctx; (void)t; (void)addr7;
    g.addressed = MM_TRUE;
    g.rw = read ? MM_TRUE : MM_FALSE;
    g.nbytes = 0u;
    return MM_TRUE;
}

static mm_bool dev_write(void *ctx, mm_u64 t, mm_u8 b)
{
    (void)ctx;
    if (g.nbytes++ == 0u) {
        g.ptr = b;
        return MM_TRUE;
    }
    if (g.ptr == 0xffu) return MM_TRUE; /* comms end command: data ignored */
    if ((g.nbytes & 1u) == 0u) {
        g.lo = b;
    } else {
        reg_written(t, g.ptr, (mm_u16)(g.lo | ((mm_u16)b << 8)));
        g.ptr++;
    }
    return MM_TRUE;
}

static mm_u8 dev_read(void *ctx, mm_u64 t)
{
    mm_u16 v;
    mm_u8 b;
    (void)ctx; (void)t;
    v = g.ptr < NREG ? g.r[g.ptr] : 0u;
    b = (g.nbytes & 1u) ? (mm_u8)(v >> 8) : (mm_u8)v;
    if (g.nbytes & 1u) g.ptr++;
    g.nbytes++;
    return b;
}

static void dev_stop(void *ctx, mm_u64 t, mm_bool restart)
{
    (void)ctx;
    if (!g.addressed) return;
    g.addressed = MM_FALSE;
    if (!restart) close_window(t, MM_FALSE); /* a STOP ends the window */
}

static mm_bool parse_finger(const char *v, struct finger *f)
{
    unsigned long n[4] = {0, 0, 200, 20};
    int k = sscanf(v, "%lu,%lu,%lu,%lu", &n[0], &n[1], &n[2], &n[3]);
    if (k < 2) return MM_FALSE;
    if (g.r[R_XRES] && n[0] >= g.r[R_XRES]) n[0] = g.r[R_XRES] - 1u;
    if (g.r[R_YRES] && n[1] >= g.r[R_YRES]) n[1] = g.r[R_YRES] - 1u;
    f->x = (mm_u16)n[0];
    f->y = (mm_u16)n[1];
    f->strength = (mm_u16)n[2];
    f->area = (mm_u16)n[3];
    return MM_TRUE;
}

static mm_bool dev_set(void *ctx, const char *name, const char *value, char *err, size_t err_len)
{
    static const char *const k_gest[] = {"tap", "double", "triple", "hold", "palm", 0, 0, 0,
                                         "swipe_x+", "swipe_x-", "swipe_y+", "swipe_y-"};
    mm_u64 t = mm_rp2350_now_cycles();
    mm_u32 i;
    (void)ctx;
    if (strcmp(name, "touch") == 0 || strcmp(name, "touch2") == 0) {
        struct finger *f = &g.f[name[5] == '2' ? 1 : 0];
        mm_bool was = f->down;
        if (!parse_finger(value, f)) {
            snprintf(err, err_len, "%s: <x>,<y>[,<strength>[,<area>]]", name);
            return MM_FALSE;
        }
        f->down = MM_TRUE;
        if (was) {
            g.moved = MM_TRUE;
            if (g.open) g.moved_open = MM_TRUE;
        }
        logf_head(t, "FINGER");
        fprintf(g.log, " %s at %u,%u%s\n", name[5] == '2' ? "2" : "1", (unsigned)f->x, (unsigned)f->y,
                was ? " (moved)" : " (down)");
        fflush(g.log);
        raise_event(t, was ? CS_TP_EVENT : (CS_TP_EVENT | CS_TP_TOUCH_EVENT));
        return MM_TRUE;
    }
    if (strcmp(name, "release") == 0) {
        mm_bool any = g.f[0].down || g.f[1].down;
        g.f[0].down = g.f[1].down = MM_FALSE;
        logf_head(t, "FINGER");
        fprintf(g.log, " all up\n");
        fflush(g.log);
        if (any) raise_event(t, CS_TP_EVENT | CS_TP_TOUCH_EVENT);
        return MM_TRUE;
    }
    if (strcmp(name, "gesture") == 0) {
        for (i = 0; i < sizeof(k_gest) / sizeof(k_gest[0]); i++) {
            if (k_gest[i] != 0 && strcmp(value, k_gest[i]) == 0) {
                g.gesture |= (mm_u16)(1u << i);
                logf_head(t, "GESTURE");
                fprintf(g.log, " %s\n", value);
                fflush(g.log);
                raise_event(t, CS_GESTURE_EVENT);
                return MM_TRUE;
            }
        }
        snprintf(err, err_len, "gesture: tap, double, triple, hold, palm, swipe_x+, swipe_x-, swipe_y+, swipe_y-");
        return MM_FALSE;
    }
    if (strcmp(name, "reset") == 0) {
        /* the chip resets by itself (brown-out, ESD): an open window ends */
        if (g.open) {
            g.open = MM_FALSE;
            rdy(MM_FALSE);
            mm_rp2350_ev_cancel(&g.ev_timeout);
        }
        g.reset_pending = MM_FALSE;
        do_reset(t, "external");
        return MM_TRUE;
    }
    snprintf(err, err_len, "IQS7211E: inputs are touch, touch2, release, gesture, reset");
    return MM_FALSE;
}

static const struct mm_rp2350_i2c_dev_ops k_ops = {dev_start, dev_write, dev_read, 0, dev_stop, 0, dev_set};

void mm_rp2350_iqs7211e_attach(void)
{
    const char *v, *p;
    if (g.enabled >= 0) return;
    v = getenv("M33MU_IQS7211E");
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    g.bus = BOARD_BUS_CONTROL;
    g.addr = BOARD_ADDR_TOUCHPAD;
    g.rdy = BOARD_GPIO_TOUCHPAD_RDY;
    if ((p = getenv("M33MU_IQS7211E_BUS")) != 0 && p[0] != '\0') (void)mm_rp2350_i2c_bus_by_name(p, &g.bus);
    if ((p = getenv("M33MU_IQS7211E_ADDR")) != 0 && p[0] != '\0') g.addr = (mm_u32)strtoul(p, 0, 0) & 0x7fu;
    if ((p = getenv("M33MU_IQS7211E_RDY")) != 0 && p[0] != '\0') g.rdy = (int)strtol(p, 0, 0);
    if (g.rdy > 47) g.rdy = -1;
    p = getenv("M33MU_IQS7211E_LOG");
    if (p != 0 && p[0] != '\0' && strcmp(p, "-") != 0) g.log = fopen(p, "w");
    if (g.log == 0) g.log = stdout;
    mm_rp2350_ev_init(&g.ev_window, on_window, 0);
    mm_rp2350_ev_init(&g.ev_timeout, on_timeout, 0);
    mm_rp2350_ev_init(&g.ev_ati, on_ati, 0);
    if (!mm_rp2350_i2c_attach(g.bus, (mm_u8)g.addr, "IQS7211E", &k_ops, 0)) {
        g.enabled = 0;
        return;
    }
    fprintf(g.log, "# IQS7211E behavioural model (emulated, not silicon): addr=0x%02x RDY=GPIO%d; "
                   "t_us = emulated time since reset\n", (unsigned)g.addr, g.rdy);
    rdy(MM_FALSE);
    do_reset(mm_rp2350_now_cycles(), "power-on");
    printf("[IQS7211E] model on: addr=0x%02x RDY=GPIO%d\n", (unsigned)g.addr, g.rdy);
}

void mm_rp2350_iqs7211e_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[IQS7211E] windows=%llu timed_out=%llu resets=%llu\n", (unsigned long long)g.n_windows,
            (unsigned long long)g.n_timeouts, (unsigned long long)g.n_resets);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}

void mm_rp2350_iqs7211e_power_cycle(void)
{
    mm_u64 t = mm_rp2350_now_cycles();
    if (g.enabled <= 0) return;
    g.open = MM_FALSE;
    g.reset_pending = MM_FALSE;
    rdy(MM_FALSE);
    mm_rp2350_ev_cancel(&g.ev_timeout);
    mm_rp2350_ev_cancel(&g.ev_ati);
    do_reset(t, "power cycle");
}
