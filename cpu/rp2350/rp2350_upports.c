/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * The upper USB ports of the Flipper One (the main, PD-capable Type-C with
 * the FUSB302 is elsewhere): an upper Type-C behind a TI HD3SS3220 mux and an
 * upper USB-A, both going to the USB hub and on to the RK3576.  Their 5 V comes
 * through two TI TPS25210 switches off the VCC5V0_DEVICE rail, which also
 * powers the HD3SS3220.  Everything is controlled through the Main Expander
 * (rp2350_pcal6416.c), whose enable lines are pulled down on the board:
 *   P1_3 VCC5V0_DEVICE_S0_EN  the rail
 *   P1_2 TYPE-A_UP_SW_EN      the USB-A switch, straight
 *   P0_7 nMUX_EN              low: lets the HD3SS3220 turn the Type-C switch
 *                             on (it does once attached as DFP, i.e. a device
 *                             is plugged in)
 *   P0_6 TYPE-A_UP_SW_PG, P0_5 TYPE-C_UP_SWITCH_PG   the switches' power good
 *   P0_4 the HD3SS3220 INT_N (named MuxVconnFault in the firmware)
 *
 * HD3SS3220 (data sheet 7.6), on the PIO bus at 0x47, answering only while the
 * rail is on (NACK otherwise; registers back to reset when it goes off):
 *   0x00-0x07 device ID "223BSUT" + 0 (0x00 first), 0xA0 revision 0x02
 *   0x08 CURRENT_MODE_ADVERTISE (RW), CURRENT_MODE_DETECT, ACCESSORY_CONNECTED,
 *        ACTIVE_CABLE_DETECTION
 *   0x09 ATTACHED_STATE, CABLE_DIR, INTERRUPT_STATUS (write 1 to clear; INT_N
 *        is low while it is 1), VCONN_FAULT, DRP_DUTY_CYCLE and
 *        DISABLE_UFP_ACCESSORY (RW)
 *   0x0A DEBOUNCE, MODE_SELECT (DRP, UFP, DFP), I2C_SOFT_RESET (self-clearing:
 *        detaches), SOURCE_PREF, DISABLE_TERM (RW)
 * The pointer moves on by one after each byte.  An attach takes the DEBOUNCE
 * time (168 ms by default); a detach is seen at once.  The partner of the
 * upper Type-C (`monitor dev pio 0x47 set ...`):
 *   attach none|snk|src|audio|debug   nothing, a device (we are DFP), a host
 *                                     (we are UFP), an accessory
 *   flip 0|1          CC2 instead of CC1 (CABLE_DIR)
 *   current default|1.5|3.0   what a host advertises (CURRENT_MODE_DETECT)
 *   active_cable 0|1
 * MODE_SELECT decides who attaches: DRP either, UFP a host only, DFP a device
 * only; DISABLE_TERM nobody.
 *
 * The switches: on 3 ms after their enable (soft start), off at once when the
 * enable goes or a fault is set (`usba_fault 1`, `typec_fault 1`).  PG is open
 * drain, pulled up to VCC3V3_CONTROL: high while the switch is on, low while
 * it has its input (the rail) but the output is not up, and high again with
 * the rail off, the switch unpowered.  The Type-C switch's enable is a NOR of
 * MUX_ID (the mux's ID, low as DFP) and MUX_EN (P0_7): on only with both low.
 * INT_N reaches P0_4 through a level shifter that is off without the mux's
 * 3.3 V, so it reads high then.  No load, no current limit, no VBUS of these
 * ports.
 *
 * Environment:
 *   M33MU_HD3SS3220=1          enable (default: off; needs M33MU_PCAL6416_MAIN)
 *   M33MU_HD3SS3220_LOG=<file> log ("-" or unset: stdout)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_upports.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_pcal6416.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_timers.h"

#define ADDR BOARD_ADDR_UP_PORTS_MUX
#define BIT_INT BOARD_BIT(BOARD_MAIN_MUX_INT_N)
#define BIT_C_PG BOARD_BIT(BOARD_MAIN_TYPE_C_UP_SWITCH_PG)
#define BIT_A_PG BOARD_BIT(BOARD_MAIN_TYPE_A_UP_SW_PG)
#define BIT_NMUX_EN BOARD_BIT(BOARD_MAIN_MUX_EN)
#define BIT_A_EN BOARD_BIT(BOARD_MAIN_TYPE_A_UP_SW_EN)
#define BIT_RAIL BOARD_BIT(BOARD_MAIN_VCC5V0_DEVICE_S0_EN)
#define SOFT_START_US 3000u

enum attach { AT_NONE = 0, AT_SNK, AT_SRC, AT_AUDIO, AT_DEBUG };
static const char *const k_attach[] = {"none", "snk", "src", "audio", "debug"};

struct sw {
    const char *name;
    mm_u16 pg_bit;
    mm_bool en;
    mm_bool on;
    int fault;
    mm_bool pg_known;
    mm_bool pg_high;
    struct mm_rp2350_ev ev;
};

static struct {
    int enabled;
    FILE *log;
    mm_u16 exp_high;     /* the expander's outputs driven high */
    mm_bool powered;
    /* HD3SS3220 */
    mm_u8 r[0x0bu];
    mm_u8 rev;
    mm_u8 ptr;
    mm_u32 nbytes;
    mm_bool addressed;
    /* the partner of the upper Type-C */
    enum attach partner;
    int flip;
    int current;         /* 0 default, 1 medium, 3 high */
    int active_cable;
    enum attach attached;
    struct mm_rp2350_ev ev_attach;
    struct sw usba;
    struct sw typec;
    mm_u64 n_nack;
    mm_u64 n_int;
} g = {.enabled = -1};

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return cycles / per_us;
}

static void logf_head(mm_u64 t, const char *what)
{
    fprintf(g.log, "t_us=%-10llu %-9s", (unsigned long long)to_us(t), what);
}

static void exp_inputs(mm_u16 mask, mm_u16 level)
{
    (void)mm_rp2350_pcal6416_set_inputs(BOARD_EXP_MAIN, mask, level);
}

static void mux_reset(void)
{
    static const mm_u8 k_id[8] = {0x32, 0x32, 0x33, 0x42, 0x53, 0x55, 0x54, 0x00};
    memset(g.r, 0, sizeof(g.r));
    memcpy(g.r, k_id, sizeof(k_id));
    g.rev = 0x02u;
    g.attached = AT_NONE;
    mm_rp2350_ev_cancel(&g.ev_attach);
}

static void drive_int(mm_u64 t)
{
    static int low = -1;
    int now = (g.powered && (g.r[0x09] & 0x10u)) ? 1 : 0;
    if (now == low) return;
    low = now;
    if (now) g.n_int++;
    exp_inputs(BIT_INT, now ? 0u : BIT_INT);
    logf_head(t, "INT_N");
    fprintf(g.log, " %s\n", now ? "low" : "released");
}

/* ---- the switches ---- */

/* PG: open drain, pulled up to VCC3V3_CONTROL (always there); low only while
 * the switch has its input and its output is not up */
static void pg_drive(mm_u64 t, struct sw *s)
{
    mm_bool high = (!g.powered || s->on) ? MM_TRUE : MM_FALSE;
    if (s->pg_known && s->pg_high == high) return;
    s->pg_known = MM_TRUE;
    s->pg_high = high;
    exp_inputs(s->pg_bit, high ? s->pg_bit : 0u);
    logf_head(t, s->name);
    fprintf(g.log, " PG %s%s\n", high ? "high" : "low", g.powered ? "" : " (no input: pulled up)");
}

static void sw_update(mm_u64 t, struct sw *s, mm_bool en)
{
    s->en = en;
    if (!en || s->fault) {
        if (s->ev.armed) {
            logf_head(t, s->name);
            fprintf(g.log, " soft start cut short (enable gone or fault)\n");
        }
        mm_rp2350_ev_cancel(&s->ev);
        if (s->on) {
            s->on = MM_FALSE;
            logf_head(t, s->name);
            fprintf(g.log, " off%s\n", s->fault && en ? " (fault)" : "");
        }
        pg_drive(t, s);
        return;
    }
    if (!s->on && !s->ev.armed) {
        mm_rp2350_ev_arm(&s->ev, t + mm_rp2350_us_to_cycles(SOFT_START_US));
        logf_head(t, s->name);
        fprintf(g.log, " enabled, soft start\n");
    }
    pg_drive(t, s);
}

static void on_sw(void *ctx, mm_u64 at)
{
    struct sw *s = (struct sw *)ctx;
    if (!s->en || s->fault) return;
    s->on = MM_TRUE;
    logf_head(at, s->name);
    fprintf(g.log, " on\n");
    pg_drive(at, s);
    fflush(g.log);
}

static void switches(mm_u64 t)
{
    mm_bool rail = g.powered;
    mm_bool dfp = (g.attached == AT_SNK) ? MM_TRUE : MM_FALSE; /* ID low */
    sw_update(t, &g.usba, (rail && (g.exp_high & BIT_A_EN)) ? MM_TRUE : MM_FALSE);
    sw_update(t, &g.typec, (rail && !(g.exp_high & BIT_NMUX_EN) && dfp) ? MM_TRUE : MM_FALSE);
}

/* ---- the HD3SS3220 and its partner ---- */

/* who attaches, given the mode */
static enum attach would_attach(void)
{
    mm_u32 mode = (g.r[0x0a] >> 4) & 3u;
    if (!g.powered || (g.r[0x0a] & 1u)) return AT_NONE;
    if (g.partner == AT_SNK && mode == 1u) return AT_NONE; /* UFP only */
    if (g.partner == AT_SRC && mode == 2u) return AT_NONE; /* DFP only */
    return g.partner;
}

static void set_attached(mm_u64 t, enum attach a)
{
    static const mm_u8 k_state[] = {0u, 1u, 2u, 3u, 3u};
    mm_u8 cs = g.r[0x08], ctl = g.r[0x09];
    g.attached = a;
    ctl = (mm_u8)((ctl & 0x0fu) | (k_state[a] << 6) | (a != AT_NONE && !g.flip ? 0x20u : 0u));
    cs = (mm_u8)(cs & 0xc0u);
    if (a == AT_SRC) cs |= (mm_u8)(g.current << 4);
    if (a == AT_AUDIO) cs |= (mm_u8)(4u << 1);
    if (a == AT_DEBUG) cs |= (mm_u8)(6u << 1);
    if (a != AT_NONE && g.active_cable) cs |= 1u;
    if (cs != g.r[0x08] || ctl != g.r[0x09]) ctl |= 0x10u; /* INTERRUPT_STATUS */
    g.r[0x08] = cs;
    g.r[0x09] = ctl;
    logf_head(t, "HD3SS3220");
    fprintf(g.log, " %s%s (0x08=0x%02x 0x09=0x%02x)\n", a == AT_NONE ? "detached" : "attached: ",
            a == AT_NONE ? "" : a == AT_SNK ? "a device, we are DFP" : a == AT_SRC ? "a host, we are UFP" :
            k_attach[a], (unsigned)g.r[0x08], (unsigned)g.r[0x09]);
    drive_int(t);
    switches(t);
    fflush(g.log);
}

static void reconsider(mm_u64 t)
{
    enum attach want = would_attach();
    if (want == g.attached) {
        mm_rp2350_ev_cancel(&g.ev_attach);
        return;
    }
    if (want == AT_NONE) {
        mm_rp2350_ev_cancel(&g.ev_attach);
        set_attached(t, AT_NONE);
        return;
    }
    if (g.attached != AT_NONE) set_attached(t, AT_NONE);
    if (!g.ev_attach.armed) {
        static const mm_u32 k_debounce_ms[4] = {168u, 118u, 134u, 152u};
        mm_rp2350_ev_arm(&g.ev_attach,
                         t + mm_rp2350_us_to_cycles((mm_u64)k_debounce_ms[(g.r[0x0a] >> 6) & 3u] * 1000u));
    }
}

static void on_attach(void *ctx, mm_u64 at)
{
    (void)ctx;
    if (would_attach() != AT_NONE) set_attached(at, would_attach());
}

static void power(mm_u64 t, mm_bool on)
{
    if (g.powered == on) return;
    g.powered = on;
    logf_head(t, "RAIL");
    fprintf(g.log, " VCC5V0_DEVICE %s\n", on ? "on: the HD3SS3220 powers up" : "off");
    mux_reset();
    drive_int(t);
    reconsider(t);
    switches(t);
    fflush(g.log);
}

static void on_expander(void *ctx, mm_u64 t, mm_u16 high)
{
    (void)ctx;
    g.exp_high = high;
    power(t, (high & BIT_RAIL) ? MM_TRUE : MM_FALSE);
    switches(t);
    fflush(g.log);
}

static mm_u8 reg_read(mm_u8 a)
{
    if (a < sizeof(g.r)) return g.r[a];
    if (a == 0xa0u) return g.rev;
    return 0u;
}

static void reg_write(mm_u64 t, mm_u8 a, mm_u8 v)
{
    if (a == 0x08u) g.r[0x08] = (mm_u8)((g.r[0x08] & 0x3fu) | (v & 0xc0u));
    else if (a == 0x09u) {
        g.r[0x09] = (mm_u8)((g.r[0x09] & 0xf8u) | (v & 0x07u));
        if (v & 0x10u) g.r[0x09] &= (mm_u8)~0x10u; /* INTERRUPT_STATUS: write 1 to clear */
        if (v & 0x08u) g.r[0x09] &= (mm_u8)~0x08u; /* VCONN_FAULT likewise */
        drive_int(t);
    } else if (a == 0x0au) {
        if (v & 0x08u) { /* I2C_SOFT_RESET */
            logf_head(t, "HD3SS3220");
            fprintf(g.log, " I2C_SOFT_RESET\n");
            g.r[0x0a] = (mm_u8)(v & ~0x08u);
            if (g.attached != AT_NONE) set_attached(t, AT_NONE);
        } else {
            g.r[0x0a] = v;
        }
        reconsider(t);
    }
}

static mm_bool dev_start(void *ctx, mm_u64 t, mm_u8 addr7, mm_bool read)
{
    (void)ctx; (void)addr7; (void)read; (void)t;
    if (!g.powered) {
        g.n_nack++;
        return MM_FALSE;
    }
    g.addressed = MM_TRUE;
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
    logf_head(t, "WR");
    fprintf(g.log, " reg=0x%02x val=0x%02x\n", (unsigned)g.ptr, (unsigned)b);
    reg_write(t, g.ptr++, b);
    fflush(g.log);
    return MM_TRUE;
}

static mm_u8 dev_read(void *ctx, mm_u64 t)
{
    (void)ctx; (void)t;
    g.nbytes++;
    return reg_read(g.ptr++);
}

static void dev_stop(void *ctx, mm_u64 t, mm_bool restart)
{
    (void)ctx; (void)t; (void)restart;
    g.addressed = MM_FALSE;
}

static mm_bool dev_set(void *ctx, const char *name, const char *value, char *err, size_t err_len)
{
    mm_u64 t = mm_rp2350_now_cycles();
    mm_u32 i;
    (void)ctx;
    if (strcmp(name, "attach") == 0) {
        for (i = 0; i < sizeof(k_attach) / sizeof(k_attach[0]); i++) {
            if (strcmp(value, k_attach[i]) == 0) {
                g.partner = (enum attach)i;
                logf_head(t, "PARTNER");
                fprintf(g.log, " upper Type-C: %s\n", value);
                reconsider(t);
                fflush(g.log);
                return MM_TRUE;
            }
        }
        snprintf(err, err_len, "attach: none, snk, src, audio or debug");
        return MM_FALSE;
    }
    if (strcmp(name, "current") == 0) {
        if (strcmp(value, "default") == 0) g.current = 0;
        else if (strcmp(value, "1.5") == 0) g.current = 1;
        else if (strcmp(value, "3.0") == 0) g.current = 3;
        else {
            snprintf(err, err_len, "current: default, 1.5 or 3.0");
            return MM_FALSE;
        }
        return MM_TRUE;
    }
    if (strcmp(name, "flip") == 0 || strcmp(name, "active_cable") == 0 || strcmp(name, "usba_fault") == 0 ||
        strcmp(name, "typec_fault") == 0) {
        int v = (strcmp(value, "1") == 0) ? 1 : (strcmp(value, "0") == 0) ? 0 : -1;
        if (v < 0) {
            snprintf(err, err_len, "%s: 0 or 1", name);
            return MM_FALSE;
        }
        if (name[0] == 'f') g.flip = v;
        else if (name[0] == 'a') g.active_cable = v;
        else if (name[0] == 'u') g.usba.fault = v;
        else g.typec.fault = v;
        logf_head(t, "SET");
        fprintf(g.log, " %s=%d\n", name, v);
        switches(t);
        fflush(g.log);
        return MM_TRUE;
    }
    snprintf(err, err_len, "upper ports: attach, flip, current, active_cable, usba_fault, typec_fault");
    return MM_FALSE;
}

static const struct mm_rp2350_i2c_dev_ops k_ops = {dev_start, dev_write, dev_read, 0, dev_stop, 0, dev_set};

void mm_rp2350_upports_attach(void)
{
    const char *v, *p;
    if (g.enabled >= 0) return;
    v = getenv("M33MU_HD3SS3220");
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    p = getenv("M33MU_HD3SS3220_LOG");
    if (p != 0 && p[0] != '\0' && strcmp(p, "-") != 0) g.log = fopen(p, "w");
    if (g.log == 0) g.log = stdout;
    g.usba.name = "USB-A SW";
    g.usba.pg_bit = BIT_A_PG;
    g.typec.name = "TYPE-C SW";
    g.typec.pg_bit = BIT_C_PG;
    mm_rp2350_ev_init(&g.usba.ev, on_sw, &g.usba);
    mm_rp2350_ev_init(&g.typec.ev, on_sw, &g.typec);
    mm_rp2350_ev_init(&g.ev_attach, on_attach, 0);
    mux_reset();
    if (!mm_rp2350_pcal6416_listen(BOARD_EXP_MAIN, on_expander, 0)) {
        printf("[HD3SS3220] needs the Main Expander model (M33MU_PCAL6416_MAIN); off\n");
        g.enabled = 0;
        return;
    }
    if (!mm_rp2350_i2c_attach(BOARD_BUS_MAIN, ADDR, "HD3SS3220", &k_ops, 0)) {
        g.enabled = 0;
        return;
    }
    /* INT_N released: the level shifter is off without the mux's 3.3 V */
    exp_inputs(BIT_INT, BIT_INT);
    on_expander(0, mm_rp2350_now_cycles(), mm_rp2350_pcal6416_driven_high(BOARD_EXP_MAIN));
    fprintf(g.log, "# upper USB ports (emulated, not silicon): HD3SS3220 at 0x47 on the VCC5V0_DEVICE rail, "
                   "two TPS25210 switches; t_us = emulated time since reset\n");
    fflush(g.log);
    printf("[HD3SS3220] upper USB ports model on\n");
}

void mm_rp2350_upports_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[HD3SS3220] nacked_while_unpowered=%llu int_asserts=%llu\n", (unsigned long long)g.n_nack,
            (unsigned long long)g.n_int);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}
