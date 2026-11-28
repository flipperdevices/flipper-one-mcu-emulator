/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Behavioural model of an onsemi FUSB302B USB Type-C/PD port controller, as a
 * device in the I2C device table (the Flipper One main bus, 0x22).  The far
 * end of the cable is rp2350_typec.c, VBUS is rp2350_vbus.c.  What the model
 * has to reproduce, including the chip's quirks, is listed in
 * docs/fusb302-model.md; this is stage 1 of it: registers, interrupts,
 * terminations, CC and VBUS measurements and the TOGGLE state machine.  Not
 * yet: the FIFOs and everything PD (FIFOS reads 0, writes are dropped; a Hard
 * Reset only raises I_HARDSENT 300 us later), VCONN, WAKE, OCP and
 * over-temperature.
 *
 * Environment:
 *   M33MU_FUSB302=1            enable (default: off)
 *   M33MU_FUSB302_BUS=pio      i2c0, i2c1 or pio
 *   M33MU_FUSB302_ADDR=0x22    7-bit address
 *   M33MU_FUSB302_INT=34       GPIO INT_N drives, open drain (-1: none)
 *   M33MU_FUSB302_EXP_BIT=3    Main Expander input INT_N drives as well (-1: none)
 *   M33MU_FUSB302_DEVICE_ID=0x91
 *   M33MU_FUSB302_LOG=<file>   register, CC and partner log ("-" or unset: stdout)
 * Inputs (`monitor dev pio 0x22 set ...`): the partner and the cable, see
 * rp2350_typec.c (`partner src`, `rp 3.0`, `flip 1`, ...).
 *
 * Registers (FUSB302B data sheet, Table 18): reset values; the pointer moves
 * on by one after each byte, except at FIFOS.  INTERRUPT, INTERRUPTA and
 * INTERRUPTB clear on read; their bits are set whether masked or not, the
 * masks and CONTROL0.INT_MASK only gate INT_N.  SW_RESET restores every
 * register.  TX_FLUSH, RX_FLUSH, TX_START, SEND_HARD_RESET and the RESET bits
 * read back 0.
 *
 * Terminations: from SWITCHES0 (PU_ENx with CONTROL0.HOST_CUR, PDWNx).  While
 * the toggle runs, the state machine's own: Rd on both pins as a sink (tTOG1
 * 45 ms), Rp on both as a source (tTOG2 30 ms), open for tDIS
 * (TOG_SAVE_PWR: 0/40/80/160 ms); DRP mode alternates sink and source, SNK and
 * SRC modes poll as one only.  The toggle starts on a 0-to-1 edge of
 * CONTROL2.TOGGLE (writing 1 over 1 restarts nothing) and stops on:
 *   - as a source, Rd on one pin: TOGSS SRC_CC1/2; Rd on both: SRC_CC1;
 *     Ra on both: AudioAccessory (with TOG_RD_ONLY only if TOG_EXIT_AUD);
 *     without TOG_RD_ONLY, Ra on one pin and nothing on the other as well
 *   - as a sink, Rp on a pin: TOGSS SNK_CC1/2
 * then raises I_TOGDONE and keeps TOGSS while TOGGLE stays 1.  After it stops
 * the pins are what the state machine leaves until SWITCHES0 is written:
 * open after a source settle (PU_EN is not kept), Rd after a sink settle.
 *
 * Measurements, with the measure block powered (POWER bit 2): BC_LVL from the
 * pin MEAS_CC1/2 selects, thresholds 200/660/1230 mV; COMP: that pin above
 * (MDAC + 1) x 42 mV, or with MEAS_VBUS VBUS above (MDAC + 1) x 420 mV;
 * VBUSOK: VBUS at 4.0 V or more.  A change raises I_BC_LVL, I_COMP_CHNG or
 * I_VBUSOK; they settle at once (no comparator delay yet).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_fusb302.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_pcal6416.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_timers.h"
#include "rp2350/rp2350_typec.h"
#include "rp2350/rp2350_vbus.h"

#define NREG 0x44u

#define R_DEVICE_ID 0x01u
#define R_SWITCHES0 0x02u
#define R_SWITCHES1 0x03u
#define R_MEASURE 0x04u
#define R_CONTROL0 0x06u
#define R_CONTROL1 0x07u
#define R_CONTROL2 0x08u
#define R_CONTROL3 0x09u
#define R_MASK 0x0au
#define R_POWER 0x0bu
#define R_RESET 0x0cu
#define R_MASKA 0x0eu
#define R_MASKB 0x0fu
#define R_CONTROL4 0x10u
#define R_STATUS0A 0x3cu
#define R_STATUS1A 0x3du
#define R_INTERRUPTA 0x3eu
#define R_INTERRUPTB 0x3fu
#define R_STATUS0 0x40u
#define R_STATUS1 0x41u
#define R_INTERRUPT 0x42u
#define R_FIFOS 0x43u

/* INTERRUPT bits */
#define I_BC_LVL 0x01u
#define I_COMP_CHNG 0x20u
#define I_VBUSOK 0x80u
/* INTERRUPTA bits */
#define I_HARDSENT 0x08u
#define I_TOGDONE 0x40u

/* preamble and the four K-codes of the Hard Reset ordered set at 300 kbit/s */
#define HARD_RESET_US 300u

enum phase { PH_SNK = 0, PH_SRC, PH_DIS };

static const char *const k_term[] = {"open", "Rd", "Ra", "Rp-default", "Rp-1.5A", "Rp-3.0A"};
static const char *const k_togss[] = {"running", "SRC CC1", "SRC CC2", "?", "?", "SNK CC1", "SNK CC2", "audio"};

static struct {
    int enabled;
    FILE *log;
    mm_u32 bus;
    mm_u32 addr;
    int int_gpio;
    int exp_bit;
    mm_u8 device_id;
    mm_u8 r[NREG];
    /* toggle */
    mm_bool running;
    mm_bool settled;
    mm_bool settled_src;
    mm_bool sw0_written; /* SWITCHES0 written since the toggle stopped */
    enum phase phase;
    struct mm_rp2350_ev ev_toggle;
    struct mm_rp2350_ev ev_hardsent;
    /* what the pins and the measurements are now */
    enum mm_typec_term local[2];
    mm_u32 cc_mv[2];
    mm_bool int_low;
    int in_update;
    int again;
    /* transfer */
    mm_u8 ptr;
    mm_u8 rw;
    mm_u8 addressed;
    mm_u32 nbytes;
    mm_u8 first;
    mm_u8 seen[16];
    /* counters */
    mm_u64 n_wr;
    mm_u64 n_rd;
    mm_u64 n_int;
    mm_u64 n_togdone;
} g = {.enabled = -1};

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return cycles / per_us;
}

static void logf_head(mm_u64 t, const char *what)
{
    fprintf(g.log, "t_us=%-10llu %-7s", (unsigned long long)to_us(t), what);
}

static mm_bool read_only(mm_u32 reg)
{
    return (reg == R_DEVICE_ID || (reg >= 0x11u && reg <= 0x42u)) ? MM_TRUE : MM_FALSE;
}

static void por(void)
{
    static const mm_u8 k_low[0x11] = {0x00, 0x90, 0x03, 0x20, 0x31, 0x60, 0x24, 0x00,
                                      0x02, 0x06, 0x00, 0x01, 0x00, 0x0f, 0x00, 0x00, 0x00};
    memset(g.r, 0, sizeof(g.r));
    memcpy(g.r, k_low, sizeof(k_low));
    g.r[R_DEVICE_ID] = g.device_id;
    g.r[R_STATUS1] = 0x28u; /* TX_EMPTY, RX_EMPTY */
    g.running = MM_FALSE;
    g.settled = MM_FALSE;
    g.sw0_written = MM_FALSE;
    mm_rp2350_ev_cancel(&g.ev_toggle);
    mm_rp2350_ev_cancel(&g.ev_hardsent);
}

static enum mm_typec_term host_rp(void)
{
    switch ((g.r[R_CONTROL0] >> 2) & 3u) {
    case 1u: return MM_TYPEC_RP_DEF;
    case 2u: return MM_TYPEC_RP_1A5;
    case 3u: return MM_TYPEC_RP_3A0;
    default: return MM_TYPEC_OPEN;
    }
}

/* what our pins present now */
static void local_terms(enum mm_typec_term *cc1, enum mm_typec_term *cc2)
{
    mm_u8 sw0 = g.r[R_SWITCHES0];
    int i;
    enum mm_typec_term t[2];
    if ((g.r[R_CONTROL2] & 1u) && g.running) {
        t[0] = t[1] = g.phase == PH_SNK ? MM_TYPEC_RD : g.phase == PH_SRC ? host_rp() : MM_TYPEC_OPEN;
    } else if ((g.r[R_CONTROL2] & 1u) && g.settled && !g.sw0_written) {
        t[0] = t[1] = g.settled_src ? MM_TYPEC_OPEN : MM_TYPEC_RD;
    } else {
        for (i = 0; i < 2; i++) {
            if ((sw0 & (0x40u << i)) && host_rp() != MM_TYPEC_OPEN) t[i] = host_rp();
            else if (sw0 & (0x01u << i)) t[i] = MM_TYPEC_RD;
            else t[i] = MM_TYPEC_OPEN;
        }
    }
    *cc1 = t[0];
    *cc2 = t[1];
}

static void drive_int(mm_u64 t)
{
    mm_bool low = MM_FALSE;
    if ((g.r[R_CONTROL0] & 0x20u) == 0u) {
        low = ((g.r[R_INTERRUPT] & ~g.r[R_MASK]) | (g.r[R_INTERRUPTA] & ~g.r[R_MASKA]) |
               (g.r[R_INTERRUPTB] & ~g.r[R_MASKB] & 0x01u)) != 0u ? MM_TRUE : MM_FALSE;
    }
    if (low == g.int_low) return;
    g.int_low = low;
    if (low) g.n_int++;
    if (g.int_gpio >= 0) mm_rp2350_gpio_set_external((mm_u32)g.int_gpio, low ? 0 : 1);
    if (g.exp_bit >= 0)
        (void)mm_rp2350_pcal6416_set_inputs(MM_RP2350_I2C_PIO, 0x20u, (mm_u16)(1u << g.exp_bit),
                                            low ? 0u : (mm_u16)(1u << g.exp_bit));
    logf_head(t, "INT_N");
    fprintf(g.log, " %s (INTERRUPT=0x%02x A=0x%02x B=0x%02x)\n", low ? "low" : "released",
            (unsigned)g.r[R_INTERRUPT], (unsigned)g.r[R_INTERRUPTA], (unsigned)g.r[R_INTERRUPTB]);
    fflush(g.log);
}

static mm_u8 bc_lvl_of(mm_u32 mv)
{
    return mv < 200u ? 0u : mv < 660u ? 1u : mv < 1230u ? 2u : 3u;
}

/* Brings the pins, the measurements, the interrupts and INT_N up to date. */
static void update(mm_u64 t)
{
    enum mm_typec_term cc1, cc2;
    mm_u8 old, st0;
    mm_u32 vbus;
    int pin;

    if (g.in_update) {
        g.again = 1;
        return;
    }
    g.in_update = 1;
    do {
        g.again = 0;
        local_terms(&cc1, &cc2);
        if (cc1 != g.local[0] || cc2 != g.local[1]) {
            g.local[0] = cc1;
            g.local[1] = cc2;
            if (!g.running) { /* not every toggle phase */
                logf_head(t, "CC");
                fprintf(g.log, " we present CC1 %s, CC2 %s\n", k_term[cc1], k_term[cc2]);
            }
            mm_typec_local(t, cc1, cc2);
        }
        g.cc_mv[0] = mm_typec_cc_mv(1);
        g.cc_mv[1] = mm_typec_cc_mv(2);
        vbus = mm_rp2350_vbus_mv();
        old = g.r[R_STATUS0];
        st0 = (mm_u8)(old & 0x5cu); /* WAKE, ALERT, CRC_CHK, ACTIVITY kept */
        if (g.r[R_POWER] & 0x04u) {
            mm_u32 mdac = g.r[R_MEASURE] & 0x3fu;
            pin = (g.r[R_SWITCHES0] & 0x04u) ? 0 : (g.r[R_SWITCHES0] & 0x08u) ? 1 : -1;
            if (pin >= 0) st0 |= bc_lvl_of(g.cc_mv[pin]);
            if (g.r[R_MEASURE] & 0x40u) {
                if (vbus > (mdac + 1u) * 420u) st0 |= 0x20u;
            } else if (pin >= 0 && g.cc_mv[pin] > (mdac + 1u) * 42u) {
                st0 |= 0x20u;
            }
            if (vbus >= 4000u) st0 |= 0x80u;
        }
        g.r[R_STATUS0] = st0;
        if ((old ^ st0) & 0x03u) g.r[R_INTERRUPT] |= I_BC_LVL;
        if ((old ^ st0) & 0x20u) g.r[R_INTERRUPT] |= I_COMP_CHNG;
        if ((old ^ st0) & 0x80u) g.r[R_INTERRUPT] |= I_VBUSOK;
        if ((old ^ st0) & 0xa3u) {
            logf_head(t, "STATUS0");
            fprintf(g.log, " 0x%02x: BC_LVL %u COMP %u VBUSOK %u (CC1 %lu mV, CC2 %lu mV, VBUS %lu mV)\n",
                    (unsigned)st0, (unsigned)(st0 & 3u), (unsigned)((st0 >> 5) & 1u), (unsigned)(st0 >> 7),
                    (unsigned long)g.cc_mv[0], (unsigned long)g.cc_mv[1], (unsigned long)vbus);
        }
    } while (g.again);
    g.in_update = 0;
    drive_int(t);
    fflush(g.log);
}

/* ---- toggle ---- */

static mm_u32 phase_ms(enum phase ph)
{
    static const mm_u32 k_dis[4] = {0u, 40u, 80u, 160u};
    if (ph == PH_SNK) return 45u;
    if (ph == PH_SRC) return 30u;
    return k_dis[(g.r[R_CONTROL2] >> 6) & 3u];
}

static void settle(mm_u64 t, mm_u32 togss)
{
    g.running = MM_FALSE;
    g.settled = MM_TRUE;
    g.settled_src = (togss <= 2u || togss == 7u) ? MM_TRUE : MM_FALSE;
    g.sw0_written = MM_FALSE;
    mm_rp2350_ev_cancel(&g.ev_toggle);
    g.r[R_STATUS1A] = (mm_u8)((g.r[R_STATUS1A] & ~0x38u) | (togss << 3));
    g.r[R_INTERRUPTA] |= I_TOGDONE;
    g.n_togdone++;
    logf_head(t, "TOGGLE");
    fprintf(g.log, " stopped: %s (CC1 %s, CC2 %s on the far end)\n", k_togss[togss], k_term[mm_typec_remote(1)],
            k_term[mm_typec_remote(2)]);
}

/* the state machine looks at the far end in its current phase */
static void toggle_check(mm_u64 t)
{
    enum mm_typec_term r1 = mm_typec_remote(1), r2 = mm_typec_remote(2);
    mm_bool rd_only = (g.r[R_CONTROL2] & 0x20u) ? MM_TRUE : MM_FALSE;
    if (!g.running) return;
    if (g.phase == PH_SRC && host_rp() != MM_TYPEC_OPEN) {
        if (r1 == MM_TYPEC_RD) settle(t, 1u);
        else if (r2 == MM_TYPEC_RD) settle(t, 2u);
        else if (r1 == MM_TYPEC_RA && r2 == MM_TYPEC_RA) {
            if (!rd_only || (g.r[R_CONTROL4] & 1u)) settle(t, 7u);
        } else if (!rd_only && r1 == MM_TYPEC_RA && r2 == MM_TYPEC_OPEN) settle(t, 1u);
        else if (!rd_only && r2 == MM_TYPEC_RA && r1 == MM_TYPEC_OPEN) settle(t, 2u);
    } else if (g.phase == PH_SNK) {
        if (r1 >= MM_TYPEC_RP_DEF) settle(t, 5u);
        else if (r2 >= MM_TYPEC_RP_DEF) settle(t, 6u);
    }
}

static void enter_phase(mm_u64 t, enum phase ph)
{
    g.phase = ph;
    mm_rp2350_ev_arm(&g.ev_toggle, t + mm_rp2350_us_to_cycles((mm_u64)phase_ms(ph) * 1000u));
    update(t);
    toggle_check(t);
    if (g.settled) update(t);
}

static void on_toggle(void *ctx, mm_u64 at)
{
    mm_u32 mode = (g.r[R_CONTROL2] >> 1) & 3u;
    enum phase next;
    (void)ctx;
    if (!g.running) return;
    if (g.phase == PH_DIS) next = mode == 3u ? PH_SRC : PH_SNK;
    else if (mode == 1u && g.phase == PH_SNK) next = PH_SRC;
    else next = phase_ms(PH_DIS) ? PH_DIS : (mode == 3u ? PH_SRC : PH_SNK);
    enter_phase(at, next);
}

static void control2_written(mm_u64 t, mm_u8 old)
{
    mm_u8 now = g.r[R_CONTROL2];
    mm_u32 mode = (now >> 1) & 3u;
    if (!(old & 1u) && (now & 1u)) {
        if (mode == 0u) {
            logf_head(t, "TOGGLE");
            fprintf(g.log, " MODE 00: does not start\n");
            return;
        }
        g.running = MM_TRUE;
        g.settled = MM_FALSE;
        g.r[R_STATUS1A] &= (mm_u8)~0x38u;
        logf_head(t, "TOGGLE");
        fprintf(g.log, " started, %s%s, tDIS %lu ms\n", mode == 1u ? "DRP" : mode == 2u ? "SNK" : "SRC",
                (now & 0x20u) ? ", Rd only" : "", (unsigned long)phase_ms(PH_DIS));
        enter_phase(t, mode == 3u ? PH_SRC : PH_SNK);
    } else if ((old & 1u) && !(now & 1u)) {
        g.running = MM_FALSE;
        g.settled = MM_FALSE;
        mm_rp2350_ev_cancel(&g.ev_toggle);
        g.r[R_STATUS1A] &= (mm_u8)~0x38u;
        logf_head(t, "TOGGLE");
        fprintf(g.log, " off\n");
    }
}

static void on_hardsent(void *ctx, mm_u64 at)
{
    (void)ctx;
    g.r[R_INTERRUPTA] |= I_HARDSENT;
    logf_head(at, "HARDRST");
    fprintf(g.log, " sent (I_HARDSENT); no PD partner yet to act on it\n");
    update(at);
}

/* ---- the far end and VBUS ---- */

static void on_partner(void *ctx, mm_u64 t)
{
    (void)ctx;
    update(t);
    toggle_check(t);
    if (g.settled) update(t);
}

static void on_vbus(void *ctx, mm_u64 t, mm_u32 mv)
{
    (void)ctx; (void)mv;
    update(t);
}

/* ---- the device on its bus ---- */

static void reg_write(mm_u64 t, mm_u8 reg, mm_u8 b)
{
    mm_u8 old = g.r[reg];
    if (reg == R_FIFOS) return; /* stage 2 */
    if (read_only(reg) || reg >= NREG) return;
    g.r[reg] = b;
    switch (reg) {
    case R_RESET:
        g.r[R_RESET] = 0u;
        if (b & 0x01u) {
            logf_head(t, "RESET");
            fprintf(g.log, " SW_RESET: registers back to their reset values\n");
            por();
        }
        if (b & 0x02u) {
            logf_head(t, "RESET");
            fprintf(g.log, " PD_RESET\n");
        }
        break;
    case R_CONTROL0:
        g.r[R_CONTROL0] &= (mm_u8)~0x41u; /* TX_FLUSH, TX_START */
        break;
    case R_CONTROL1:
        g.r[R_CONTROL1] &= (mm_u8)~0x04u; /* RX_FLUSH */
        break;
    case R_CONTROL3:
        if (b & 0x40u) { /* SEND_HARD_RESET: the ordered set needs no GoodCRC */
            g.r[R_CONTROL3] &= (mm_u8)~0x40u;
            logf_head(t, "HARDRST");
            fprintf(g.log, " sending Hard Reset\n");
            mm_rp2350_ev_arm(&g.ev_hardsent, t + mm_rp2350_us_to_cycles(HARD_RESET_US));
        }
        break;
    case R_CONTROL2:
        control2_written(t, old);
        break;
    case R_SWITCHES0:
        g.sw0_written = MM_TRUE;
        break;
    default:
        break;
    }
}

static mm_bool dev_start(void *ctx, mm_u64 t, mm_u8 addr7, mm_bool read)
{
    (void)ctx; (void)addr7; (void)t;
    g.addressed = 1u;
    g.rw = read ? 1u : 0u;
    g.nbytes = 0u;
    g.first = g.ptr;
    return MM_TRUE;
}

static void advance_ptr(void)
{
    if (g.ptr != R_FIFOS) g.ptr++;
}

static mm_bool dev_write(void *ctx, mm_u64 t, mm_u8 b)
{
    (void)ctx;
    if (g.nbytes++ == 0u) {
        g.ptr = b;
        g.first = b;
        return MM_TRUE;
    }
    if (g.nbytes - 1u <= sizeof(g.seen)) g.seen[g.nbytes - 2u] = b;
    if (g.ptr < NREG) reg_write(t, g.ptr, b);
    advance_ptr();
    update(t);
    return MM_TRUE;
}

static mm_u8 dev_read(void *ctx, mm_u64 t)
{
    mm_u8 v = 0u;
    (void)ctx;
    if (g.ptr < NREG && g.ptr != R_FIFOS) {
        v = g.r[g.ptr];
        if (g.ptr == R_INTERRUPT || g.ptr == R_INTERRUPTA || g.ptr == R_INTERRUPTB) {
            g.r[g.ptr] = 0u;
            drive_int(t);
        }
    }
    if (g.nbytes < sizeof(g.seen)) g.seen[g.nbytes] = v;
    g.nbytes++;
    advance_ptr();
    return v;
}

static void dev_stop(void *ctx, mm_u64 t, mm_bool restart)
{
    mm_u32 i, n;
    (void)ctx; (void)restart;
    if (!g.addressed) return;
    g.addressed = 0u;
    if (g.rw && g.nbytes != 0u) {
        g.n_rd++;
        n = g.nbytes;
        logf_head(t, "RD");
    } else if (!g.rw && g.nbytes > 1u) {
        g.n_wr++;
        n = g.nbytes - 1u;
        logf_head(t, "WR");
    } else {
        return;
    }
    fprintf(g.log, " reg=0x%02x bytes=%lu:", (unsigned)g.first, (unsigned long)n);
    for (i = 0; i < n && i < sizeof(g.seen); ++i) fprintf(g.log, " %02x", (unsigned)g.seen[i]);
    fprintf(g.log, "\n");
    fflush(g.log);
}

static mm_bool dev_set(void *ctx, const char *name, const char *value, char *err, size_t err_len)
{
    (void)ctx;
    return mm_typec_set(name, value, err, err_len);
}

static const struct mm_rp2350_i2c_dev_ops k_ops = {dev_start, dev_write, dev_read, 0, dev_stop, 0, dev_set};

static void load_env(void)
{
    const char *v = getenv("M33MU_FUSB302");
    const char *p;
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    g.bus = MM_RP2350_I2C_PIO;
    g.addr = 0x22u;
    g.int_gpio = 34;
    g.exp_bit = 3;
    g.device_id = 0x91u;
    if ((p = getenv("M33MU_FUSB302_BUS")) != 0 && p[0] != '\0') (void)mm_rp2350_i2c_bus_by_name(p, &g.bus);
    if ((p = getenv("M33MU_FUSB302_ADDR")) != 0 && p[0] != '\0') g.addr = (mm_u32)strtoul(p, 0, 0) & 0x7fu;
    if ((p = getenv("M33MU_FUSB302_INT")) != 0 && p[0] != '\0') g.int_gpio = (int)strtol(p, 0, 0);
    if ((p = getenv("M33MU_FUSB302_EXP_BIT")) != 0 && p[0] != '\0') g.exp_bit = (int)strtol(p, 0, 0);
    if ((p = getenv("M33MU_FUSB302_DEVICE_ID")) != 0 && p[0] != '\0') g.device_id = (mm_u8)strtoul(p, 0, 0);
    if (g.int_gpio > 47) g.int_gpio = -1;
    if (g.exp_bit > 15) g.exp_bit = -1;
    p = getenv("M33MU_FUSB302_LOG");
    if (p != 0 && p[0] != '\0' && strcmp(p, "-") != 0) g.log = fopen(p, "w");
    if (g.log == 0) g.log = stdout;
    mm_rp2350_ev_init(&g.ev_toggle, on_toggle, 0);
    mm_rp2350_ev_init(&g.ev_hardsent, on_hardsent, 0);
    por();
    mm_typec_set_log(g.log);
    mm_typec_listen(on_partner, 0);
    mm_rp2350_vbus_listen(on_vbus, 0);
    if (g.int_gpio >= 0) mm_rp2350_gpio_set_external((mm_u32)g.int_gpio, 1);
    fprintf(g.log, "# FUSB302B behavioural model (emulated, not silicon): addr=0x%02x INT_N=GPIO%d, expander bit %d; "
                   "t_us = emulated time since reset\n", (unsigned)g.addr, g.int_gpio, g.exp_bit);
    fflush(g.log);
    printf("[FUSB302] model on: addr=0x%02x INT_N=GPIO%d\n", (unsigned)g.addr, g.int_gpio);
}

void mm_rp2350_fusb302_attach(void)
{
    if (g.enabled < 0) load_env();
    if (!g.enabled) return;
    if (!mm_rp2350_i2c_attach(g.bus, (mm_u8)g.addr, "FUSB302", &k_ops, 0)) g.enabled = 0;
}

void mm_rp2350_fusb302_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[FUSB302] reg_writes=%llu reg_reads=%llu int_asserts=%llu togdone=%llu\n",
            (unsigned long long)g.n_wr, (unsigned long long)g.n_rd, (unsigned long long)g.n_int,
            (unsigned long long)g.n_togdone);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}
