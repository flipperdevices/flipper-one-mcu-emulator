/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Behavioural model of an onsemi FUSB302B USB Type-C/PD port controller, as a
 * device in the I2C device table (the Flipper One main bus, 0x22).  The far
 * end of the cable is rp2350_typec.c, VBUS is rp2350_vbus.c.  What the model
 * has to reproduce, including the chip's quirks, is listed in
 * docs/fusb302-model.md (with what is still missing): registers, interrupts,
 * terminations, CC and VBUS measurements, the TOGGLE state machine, the FIFOs
 * and PD, BIST Carrier Mode 2 as an event in the trace.  Not modelled: VCONN,
 * WAKE, OCP, over-temperature.
 *
 * Environment:
 *   M33MU_FUSB302=1            enable (default: off)
 *   M33MU_FUSB302_BUS=pio      i2c0, i2c1 or pio
 *   M33MU_FUSB302_ADDR=0x22    7-bit address
 *   M33MU_FUSB302_INT=34       GPIO INT_N drives, open drain (-1: none)
 *   M33MU_FUSB302_EXP_BIT=3    Main Expander input INT_N drives as well (-1: none)
 *   M33MU_FUSB302_DEVICE_ID=0x91
 *   M33MU_FUSB302_LOG=<file>   register, CC and partner log ("-" or unset: stdout)
 *   M33MU_FUSB302_GCRC_FILTER, _EXT_ACK, _COLL_KEEP, _HR_HANG, _FLIP_NACK_US,
 *   _TXSENT_DELAY_US, _SETTLE_US, _BCLVL_NOISE: what is not known of the
 *   chip, see docs/fusb302-model.md
 * Inputs (`monitor dev pio 0x22 set ...`): the partner and the cable, see
 * rp2350_typec.c (`partner src`, `rp 3.0`, `flip 1`, ...); and a fault of the
 * bus, `nack_write <reg>:<n>`: the next n data bytes written to register reg
 * are NACKed and not stored (0:0 clears).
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
 * I_VBUSOK.  They show the old settings for 150 us after MEASURE or MEAS_CCx
 * change (M33MU_FUSB302_SETTLE_US).  ACTIVITY is up while a frame, ours or
 * the partner's, is on the wire; then the measured pin sees the BMC high
 * level, 1.1 V, so BC_LVL and COMP move with it (M33MU_FUSB302_BCLVL_NOISE).
 *
 * PD: writes to FIFOS fill the 48-byte TX FIFO (refused, NACK, with no
 * SWITCHES1.TX_CCx); TXON as a token (not inside PACKSYM data) or TX_START
 * sends what it holds as one frame on the TX_CC pin (rp2350_typec.c times it
 * on the wire), unless TOGGLE is 1 (it stays in the FIFO) or the partner is
 * on the wire (I_COLLISION, the frame stays: M33MU_FUSB302_COLL_KEEP).  Then
 * the chip waits 1 ms for GoodCRC: I_TXSENT, or N_RETRIES more tries with
 * AUTO_RETRY, then I_RETRYFAIL.  A GoodCRC from the FIFO is not waited on
 * and raises no I_TXSENT.
 * Writing the FIFO while a frame goes out spoils it and the next.  Received
 * frames (receiver powered, TOGGLE 0, on the TX_CC pin, SOP' and SOP'' only
 * when enabled) go to the 80-byte RX FIFO as token, header, data and CRC-32,
 * GoodCRCs included; I_CRC_CHK for each; with AUTO_CRC the chip answers
 * GoodCRC 25 us after the frame (roles and revision from SWITCHES1) and raises
 * I_GCRCSENT, except control type 0x11, Get_Source_Cap_Extended (measured
 * 2026-12-10, other types above 0x0D are acknowledged;
 * M33MU_FUSB302_GCRC_FILTER); extended messages are acknowledged too
 * (measured, M33MU_FUSB302_EXT_ACK).  A Hard Reset either way
 * (I_HARDSENT, I_HARDRST) leaves the FIFOs as they are and the receiver deaf
 * until SW_RESET (M33MU_FUSB302_HR_HANG).  Reading FIFOS when it is empty
 * gives 0.  RX_FLUSH while a frame comes in: that frame lands without its
 * token.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_fusb302.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_pcal6416.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_timers.h"
#include "rp2350/rp2350_typec.h"
#include "rp2350/rp2350_vbus.h"
#include "rp2350/rp2350_pd.h"

#define NREG 0x44u

#define R_DEVICE_ID 0x01u
#define R_SWITCHES0 0x02u
#define R_SWITCHES1 0x03u
#define R_MEASURE 0x04u
#define R_CONTROL0 0x06u
#define R_CONTROL1 0x07u
#define BIST_MODE2 0x10u /* CONTROL1 */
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
#define I_COLLISION 0x02u
#define I_ALERT 0x08u
#define I_CRC_CHK 0x10u
#define I_ACTIVITY 0x40u
/* INTERRUPTA bits */
#define I_HARDRST 0x01u
#define I_SOFTRST 0x02u
#define I_TXSENT 0x04u
#define I_HARDSENT 0x08u
#define I_RETRYFAIL 0x10u
#define I_TOGDONE 0x40u
/* INTERRUPTB bits */
#define I_GCRCSENT 0x01u

#define TX_FIFO 48u
#define RX_FIFO 80u
/* TX tokens */
#define T_TXON 0xa1u
#define T_SYNC1 0x12u
#define T_SYNC2 0x13u
#define T_SYNC3 0x1bu
#define T_RST1 0x15u
#define T_RST2 0x16u
#define T_PACKSYM 0x80u
#define T_JAMCRC 0xffu
#define T_EOP 0x14u
#define T_TXOFF 0xfeu
#define GAP_US 25u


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
    /* PD */
    mm_u8 txf[TX_FIFO];
    mm_u32 txn;
    mm_u8 rxf[RX_FIFO];
    mm_u32 rxn;
    mm_bool tx_waiting;        /* for the partner's GoodCRC */
    struct mm_pd_frame tx;     /* for the retries */
    mm_u32 tx_retries;
    mm_bool tx_corrupt_next;   /* FIFO written while a frame was going out */
    mm_u32 tx_data_left;       /* bytes after PACKSYM: data, not tokens */
    mm_bool rx_on_wire;
    mm_bool rx_flushed_mid;    /* RX_FLUSH while a frame came in */
    mm_bool rx_hung;           /* after a Hard Reset, until SW_RESET */
    struct mm_pd_frame ack;    /* our auto GoodCRC */
    struct mm_rp2350_ev ev_gcrc_wait;
    struct mm_rp2350_ev ev_ack_start;
    struct mm_rp2350_ev ev_ack_end;
    struct mm_rp2350_ev ev_tx_start;
    mm_bool bist; /* BIST Carrier Mode 2 on the wire */
    struct mm_rp2350_ev ev_tx_sent; /* I_TXSENT, M33MU_FUSB302_TXSENT_DELAY_US after the partner's GoodCRC */
    /* parameters for what is not known of the chip (docs/fusb302-model.md) */
    int q_gcrc_filter;  /* 0: none, 1: control type 0x11, Get_Source_Cap_Extended, never acked (default,
                         * measured 2026-12-10, other types above 0x0D are), 2: only with SPEC_REV 10b/11b */
    int q_ext_ack;      /* AUTO_CRC acks extended messages (1, measured 2026-12-10) */
    int q_coll_keep;    /* a collision leaves the frame in the TX FIFO (1) */
    int q_hr_hang;      /* a Hard Reset hangs the receiver until SW_RESET (1) */
    mm_u32 t_gcrc_us;   /* how long the chip waits for GoodCRC (1000) */
    mm_u32 flip_nack_us;   /* FIFOS refused this long after a sink-to-source flip (20000) */
    mm_u32 txsent_delay_us; /* I_TXSENT this much after the GoodCRC (0) */
    mm_u64 flip_until;
    mm_u8 nack_reg;         /* `nack_write`: register whose writes are refused */
    mm_u32 nack_left;       /* and how many more */
    mm_u32 settle_us;       /* the comparators follow MEASURE/SWITCHES0 this late (30) */
    int bclvl_noise;        /* BMC on the measured pin moves BC_LVL and COMP (1) */
    mm_u64 meas_until;      /* the comparators still show the old settings */
    mm_u64 traffic_until;   /* a frame of ours is on the wire */
    mm_bool activity_stuck; /* a frame that never completes (after a Hard Reset) */
    struct mm_rp2350_ev ev_settle;
    struct mm_rp2350_ev ev_traffic;
    mm_u64 n_tx;
    mm_u64 n_rx;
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
    mm_u8 seen[48];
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
    mm_rp2350_ev_cancel(&g.ev_gcrc_wait);
    mm_rp2350_ev_cancel(&g.ev_ack_start);
    mm_rp2350_ev_cancel(&g.ev_tx_start);
    g.txn = g.rxn = 0u;
    g.tx_data_left = 0u;
    g.tx_waiting = MM_FALSE;
    g.tx_corrupt_next = MM_FALSE;
    g.rx_hung = MM_FALSE;
    g.activity_stuck = MM_FALSE;
    g.meas_until = 0u;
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
        (void)mm_rp2350_pcal6416_set_inputs(BOARD_EXP_MAIN, (mm_u16)(1u << g.exp_bit),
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
    mm_bool busy;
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
        mm_typec_local_vconn(t, (int)((g.r[R_SWITCHES0] >> 4) & 3u));
        g.cc_mv[0] = mm_typec_cc_mv(1);
        g.cc_mv[1] = mm_typec_cc_mv(2);
        vbus = mm_rp2350_vbus_mv();
        old = g.r[R_STATUS0];
        busy = (g.rx_on_wire || t < g.traffic_until || g.activity_stuck) ? MM_TRUE : MM_FALSE;
        st0 = (mm_u8)((old & 0x1cu) | (busy ? 0x40u : 0u)); /* WAKE, ALERT, CRC_CHK kept */
        if (g.r[R_POWER] & 0x04u) {
            mm_u32 mdac = g.r[R_MEASURE] & 0x3fu;
            mm_u32 mv;
            pin = (g.r[R_SWITCHES0] & 0x04u) ? 0 : (g.r[R_SWITCHES0] & 0x08u) ? 1 : -1;
            mv = pin >= 0 ? g.cc_mv[pin] : 0u;
            /* BMC on the measured wire: the comparators see its high level */
            if (busy && g.bclvl_noise && pin >= 0 && pin + 1 == mm_typec_pd_partner_cc()) mv = 1100u;
            if (pin >= 0) st0 |= bc_lvl_of(mv);
            if (g.r[R_MEASURE] & 0x40u) {
                if (vbus > (mdac + 1u) * 420u) st0 |= 0x20u;
            } else if (pin >= 0 && mv > (mdac + 1u) * 42u) {
                st0 |= 0x20u;
            }
            if (vbus >= 4000u) st0 |= 0x80u;
            if (t < g.meas_until) st0 = (mm_u8)((st0 & ~0x23u) | (old & 0x23u)); /* not settled yet */
        }
        g.r[R_STATUS0] = st0;
        if ((old ^ st0) & 0x40u) g.r[R_INTERRUPT] |= I_ACTIVITY;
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


/* ---- PD ---- */

static void fifo_status(void)
{
    mm_u8 s1 = (mm_u8)(g.r[R_STATUS1] & ~0x3cu);
    if (g.txn == 0u) s1 |= 0x08u;
    if (g.txn >= TX_FIFO) s1 |= 0x04u;
    if (g.rxn == 0u) s1 |= 0x20u;
    if (g.rxn >= RX_FIFO) s1 |= 0x10u;
    g.r[R_STATUS1] = s1;
}

static int tx_cc(void)
{
    mm_u8 sw1 = g.r[R_SWITCHES1];
    return (sw1 & 1u) ? 1 : (sw1 & 2u) ? 2 : 0;
}

static void log_frame(mm_u64 t, const char *dir, const struct mm_pd_frame *f, const char *note)
{
    logf_head(t, dir);
    if (f->sop == MM_PD_HARD_RESET || f->sop == MM_PD_CABLE_RESET) {
        fprintf(g.log, " %s%s\n", mm_pd_sop_name(f->sop), note);
    } else {
        mm_u16 h = mm_pd_header(f);
        fprintf(g.log, " %s %s id=%lu ndo=%lu%s%s\n", mm_pd_sop_name(f->sop), mm_pd_msg_name(h),
                (unsigned long)MM_PD_HDR_ID(h), (unsigned long)MM_PD_HDR_NDO(h), f->crc_ok ? "" : " (bad CRC)", note);
    }
    fflush(g.log);
}

/* the TX FIFO's tokens as one frame; MM_FALSE when they do not make one */
static mm_bool parse_tx(struct mm_pd_frame *f)
{
    mm_u32 i = 0u, k, n;
    mm_u8 s[4];
    memset(f, 0, sizeof(*f));
    f->crc_ok = MM_TRUE;
    if (g.txn < 4u) return MM_FALSE;
    for (k = 0; k < 4u; k++) s[k] = g.txf[k];
    i = 4u;
    if (s[0] == T_SYNC1 && s[1] == T_SYNC1 && s[2] == T_SYNC1 && s[3] == T_SYNC2) f->sop = MM_PD_SOP;
    else if (s[0] == T_SYNC1 && s[1] == T_SYNC1 && s[2] == T_SYNC3 && s[3] == T_SYNC3) f->sop = MM_PD_SOP1;
    else if (s[0] == T_SYNC1 && s[1] == T_SYNC3 && s[2] == T_SYNC1 && s[3] == T_SYNC3) f->sop = MM_PD_SOP2;
    else if (s[0] == T_SYNC1 && s[1] == T_RST2 && s[2] == T_RST2 && s[3] == T_SYNC3) f->sop = MM_PD_SOP1_DBG;
    else if (s[0] == T_SYNC1 && s[1] == T_RST2 && s[2] == T_SYNC3 && s[3] == T_SYNC2) f->sop = MM_PD_SOP2_DBG;
    else if (s[0] == T_RST1 && s[1] == T_RST1 && s[2] == T_RST1 && s[3] == T_RST2) {
        f->sop = MM_PD_HARD_RESET;
        return MM_TRUE;
    } else if (s[0] == T_RST1 && s[1] == T_SYNC1 && s[2] == T_RST1 && s[3] == T_SYNC3) {
        f->sop = MM_PD_CABLE_RESET;
        return MM_TRUE;
    } else return MM_FALSE;
    if (i >= g.txn || (g.txf[i] & 0xe0u) != T_PACKSYM) return MM_FALSE;
    n = g.txf[i++] & 0x1fu;
    if (n < 2u || n > MM_PD_MAX_BYTES || i + n > g.txn) return MM_FALSE;
    memcpy(f->b, &g.txf[i], n);
    f->n = n;
    i += n;
    return (i < g.txn && g.txf[i] == T_JAMCRC) ? MM_TRUE : MM_FALSE;
}

/* one of our frames is on the wire until `until` */
static void traffic(mm_u64 until)
{
    if (until > g.traffic_until) g.traffic_until = until;
    mm_rp2350_ev_arm(&g.ev_traffic, g.traffic_until);
}

static void send_now(mm_u64 t, const struct mm_pd_frame *f)
{
    mm_u64 end = mm_typec_pd_chip_send(t, tx_cc(), f);
    traffic(end);
    g.n_tx++;
    log_frame(t, "PD ->", f, g.tx_retries ? " (retry)" : "");
    if (f->sop == MM_PD_HARD_RESET || f->sop == MM_PD_CABLE_RESET) {
        mm_rp2350_ev_arm(&g.ev_hardsent, end);
        return;
    }
    if (MM_PD_HDR_TYPE(mm_pd_header(f)) == MM_PD_GOODCRC && MM_PD_HDR_NDO(mm_pd_header(f)) == 0u) {
        /* a GoodCRC from the FIFO: no I_TXSENT, no wait (measured 2026-12-10) */
        return;
    }
    g.tx_waiting = MM_TRUE;
    mm_rp2350_ev_arm(&g.ev_gcrc_wait, end + mm_rp2350_us_to_cycles(g.t_gcrc_us));
}

/* TXON or TX_START */
static void start_tx(mm_u64 t)
{
    struct mm_pd_frame f;
    if (g.r[R_CONTROL1] & BIST_MODE2) { /* the carrier, until BIST_MODE2 is cleared */
        if (!g.bist) mm_typec_bist_carrier(t, MM_TRUE);
        g.bist = MM_TRUE;
        return;
    }
    if (g.r[R_CONTROL2] & 1u) {
        logf_head(t, "PD ->");
        fprintf(g.log, " TXON with TOGGLE = 1: nothing goes out, %lu bytes stay in the TX FIFO\n",
                (unsigned long)g.txn);
        return;
    }
    if (mm_typec_pd_chip_busy(t)) { /* our auto GoodCRC is still going out */
        mm_rp2350_ev_arm(&g.ev_tx_start, t + mm_rp2350_us_to_cycles(GAP_US));
        return;
    }
    if (mm_typec_pd_busy(t)) {
        g.r[R_INTERRUPT] |= I_COLLISION;
        logf_head(t, "PD ->");
        fprintf(g.log, " collision: the partner is on the wire (I_COLLISION)%s\n",
                g.q_coll_keep ? ", the frame stays in the TX FIFO" : "");
        if (!g.q_coll_keep) g.txn = 0u;
        g.tx_data_left = 0u;
        fifo_status();
        update(t);
        return;
    }
    if (!parse_tx(&f)) {
        logf_head(t, "PD ->");
        fprintf(g.log, " the TX FIFO holds no frame (%lu bytes), dropped\n", (unsigned long)g.txn);
        g.txn = 0u;
        g.tx_data_left = 0u;
        fifo_status();
        return;
    }
    if (g.tx_corrupt_next) {
        f.crc_ok = MM_FALSE;
        g.tx_corrupt_next = MM_FALSE;
    }
    g.txn = 0u;
        g.tx_data_left = 0u;
    fifo_status();
    g.r[R_STATUS0A] &= (mm_u8)~0x30u; /* RETRYFAIL, SOFTFAIL */
    g.tx = f;
    g.tx_retries = 0u;
    send_now(t, &f);
}

static void on_update(void *ctx, mm_u64 at)
{
    (void)ctx;
    update(at);
}

static void on_tx_start(void *ctx, mm_u64 at)
{
    (void)ctx;
    start_tx(at);
}

static void on_tx_sent(void *ctx, mm_u64 at)
{
    (void)ctx;
    g.r[R_INTERRUPTA] |= I_TXSENT;
    update(at);
}

static void on_gcrc_wait(void *ctx, mm_u64 at)
{
    mm_u32 max = (g.r[R_CONTROL3] & 1u) ? (g.r[R_CONTROL3] >> 1) & 3u : 0u;
    (void)ctx;
    if (!g.tx_waiting) return;
    if (g.rx_on_wire) { /* a GoodCRC may be on its way */
        mm_rp2350_ev_arm(&g.ev_gcrc_wait, at + mm_rp2350_us_to_cycles(50u));
        return;
    }
    if (g.tx_retries < max) {
        g.tx_retries++;
        send_now(at, &g.tx);
        return;
    }
    g.tx_waiting = MM_FALSE;
    g.r[R_INTERRUPTA] |= I_RETRYFAIL;
    g.r[R_STATUS0A] |= 0x10u;
    logf_head(at, "PD ->");
    fprintf(g.log, " no GoodCRC after %lu retries (I_RETRYFAIL)\n", (unsigned long)g.tx_retries);
    update(at);
}

static void on_hardsent(void *ctx, mm_u64 at)
{
    (void)ctx;
    g.r[R_INTERRUPTA] |= I_HARDSENT;
    logf_head(at, "HARDRST");
    fprintf(g.log, " sent (I_HARDSENT)%s\n", g.q_hr_hang ? "; the receiver hangs until SW_RESET" : "");
    if (g.q_hr_hang) g.rx_hung = MM_TRUE;
    update(at);
}

static void on_ack_start(void *ctx, mm_u64 at)
{
    mm_u64 end;
    (void)ctx;
    end = mm_typec_pd_chip_send(at, tx_cc(), &g.ack);
    traffic(end);
    update(at);
    log_frame(at, "PD ->", &g.ack, " (auto)");
    mm_rp2350_ev_arm(&g.ev_ack_end, end);
}

static void on_ack_end(void *ctx, mm_u64 at)
{
    (void)ctx;
    g.r[R_INTERRUPTB] |= I_GCRCSENT;
    update(at);
}

/* does AUTO_CRC answer this frame? */
static mm_bool auto_acks(mm_u16 h)
{
    mm_u32 rev = (g.r[R_SWITCHES1] >> 5) & 3u;
    if (!(g.r[R_SWITCHES1] & 0x04u)) return MM_FALSE;
    if (MM_PD_HDR_EXT(h)) return g.q_ext_ack ? MM_TRUE : MM_FALSE;
    if (MM_PD_HDR_TYPE(h) == 0x11u && (g.q_gcrc_filter == 1 || (g.q_gcrc_filter == 2 && rev >= 2u))) return MM_FALSE;
    return MM_TRUE;
}

static void rx_store(const struct mm_pd_frame *f)
{
    static const mm_u8 k_tok[5] = {0xe0u, 0xc0u, 0xa0u, 0x80u, 0x60u};
    mm_u32 crc = mm_pd_crc32(f->b, f->n), need = 1u + f->n + 4u, i;
    if (g.rxn + need > RX_FIFO) {
        g.r[R_INTERRUPT] |= I_ALERT;
        g.r[R_STATUS0] |= 0x08u;
        return;
    }
    if (!g.rx_flushed_mid) g.rxf[g.rxn++] = k_tok[f->sop];
    for (i = 0; i < f->n; i++) g.rxf[g.rxn++] = f->b[i];
    for (i = 0; i < 4u; i++) g.rxf[g.rxn++] = (mm_u8)(crc >> (8u * i));
    g.r[R_STATUS1A] = (mm_u8)((g.r[R_STATUS1A] & ~0x07u) | (f->sop == MM_PD_SOP ? 1u : f->sop == MM_PD_SOP1_DBG ? 2u :
                                                             f->sop == MM_PD_SOP2_DBG ? 4u : 0u));
    g.r[R_STATUS1] = (mm_u8)((g.r[R_STATUS1] & ~0xc0u) | (f->sop == MM_PD_SOP1 ? 0x40u : f->sop == MM_PD_SOP2 ? 0x80u : 0u));
    fifo_status();
}

/* a frame of the partner's begins or ends on the wire */
static void on_wire(void *ctx, mm_u64 t, const struct mm_pd_frame *f, mm_bool start)
{
    mm_u16 h;
    mm_bool rx_on = (g.r[R_POWER] & 0x02u) && !(g.r[R_CONTROL2] & 1u) && tx_cc() == mm_typec_pd_partner_cc();
    (void)ctx;
    if (start) {
        g.rx_on_wire = MM_TRUE;
        g.rx_flushed_mid = MM_FALSE;
        update(t);
        return;
    }
    g.rx_on_wire = MM_FALSE;
    if (!rx_on) {
        log_frame(t, "PD <-", f, (g.r[R_CONTROL2] & 1u) ? " (not received: TOGGLE = 1)" : " (not received)");
        update(t);
        return;
    }
    if (g.rx_hung) {
        g.activity_stuck = MM_TRUE; /* ACTIVITY for a frame that never completes */
        log_frame(t, "PD <-", f, " (lost: the receiver hangs after a Hard Reset)");
        update(t);
        return;
    }
    g.n_rx++;
    if (f->sop == MM_PD_HARD_RESET) {
        log_frame(t, "PD <-", f, " (I_HARDRST)");
        g.r[R_INTERRUPTA] |= I_HARDRST;
        g.r[R_STATUS0A] |= 0x01u;
        g.tx_waiting = MM_FALSE;
        mm_rp2350_ev_cancel(&g.ev_gcrc_wait);
        if (g.q_hr_hang) g.rx_hung = MM_TRUE;
        update(t);
        return;
    }
    if (f->sop == MM_PD_CABLE_RESET) {
        update(t);
        return;
    }
    if ((f->sop == MM_PD_SOP1 && !(g.r[R_CONTROL1] & 0x01u)) || (f->sop == MM_PD_SOP2 && !(g.r[R_CONTROL1] & 0x02u)) ||
        (f->sop == MM_PD_SOP1_DBG && !(g.r[R_CONTROL1] & 0x20u)) ||
        (f->sop == MM_PD_SOP2_DBG && !(g.r[R_CONTROL1] & 0x40u))) {
        log_frame(t, "PD <-", f, " (SOP type not enabled)");
        update(t);
        return;
    }
    g.r[R_INTERRUPT] |= I_CRC_CHK;
    if (!f->crc_ok) {
        g.r[R_STATUS0] &= (mm_u8)~0x10u;
        log_frame(t, "PD <-", f, "");
        update(t);
        return;
    }
    g.r[R_STATUS0] |= 0x10u;
    h = mm_pd_header(f);
    if (MM_PD_HDR_TYPE(h) == MM_PD_GOODCRC && MM_PD_HDR_NDO(h) == 0u && !MM_PD_HDR_EXT(h)) {
        rx_store(f);
        if (g.tx_waiting) {
            g.tx_waiting = MM_FALSE;
            mm_rp2350_ev_cancel(&g.ev_gcrc_wait);
            if (g.txsent_delay_us) mm_rp2350_ev_arm(&g.ev_tx_sent, t + mm_rp2350_us_to_cycles(g.txsent_delay_us));
            else g.r[R_INTERRUPTA] |= I_TXSENT;
            log_frame(t, "PD <-", f, " (I_TXSENT)");
        } else {
            log_frame(t, "PD <-", f, "");
        }
        update(t);
        return;
    }
    rx_store(f);
    if (MM_PD_HDR_TYPE(h) == MM_PD_SOFT_RESET && MM_PD_HDR_NDO(h) == 0u) g.r[R_INTERRUPTA] |= I_SOFTRST;
    if (auto_acks(h)) {
        mm_u16 a = (mm_u16)(MM_PD_GOODCRC | (MM_PD_HDR_ID(h) << 9) | (((g.r[R_SWITCHES1] >> 5) & 3u) << 6));
        if (f->sop == MM_PD_SOP) a |= (mm_u16)(((g.r[R_SWITCHES1] >> 4) & 1u) << 5 | ((g.r[R_SWITCHES1] >> 7) & 1u) << 8);
        memset(&g.ack, 0, sizeof(g.ack));
        g.ack.sop = f->sop;
        g.ack.crc_ok = MM_TRUE;
        g.ack.b[0] = (mm_u8)a;
        g.ack.b[1] = (mm_u8)(a >> 8);
        g.ack.n = 2u;
        mm_rp2350_ev_arm(&g.ev_ack_start, t + mm_rp2350_us_to_cycles(GAP_US));
        log_frame(t, "PD <-", f, "");
    } else {
        log_frame(t, "PD <-", f, (g.r[R_SWITCHES1] & 0x04u) ? " (AUTO_CRC does not answer this one)" : "");
    }
    update(t);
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

/* MM_FALSE: the chip NACKs the byte */
static mm_bool reg_write(mm_u64 t, mm_u8 reg, mm_u8 b)
{
    mm_u8 old = g.r[reg];
    if (reg == R_FIFOS) {
        if (tx_cc() == 0) return MM_FALSE; /* no BMC driver routed: writes to FIFOS are refused */
        if (t < g.flip_until) return MM_FALSE; /* just turned source: the modulator is not ready */
        if (mm_typec_pd_chip_busy(t) && !g.ev_ack_end.armed) {
            /* written while a frame goes out: that one and the next are garbage */
            mm_typec_pd_chip_corrupt();
            g.tx_corrupt_next = MM_TRUE;
        }
        if (g.txn < TX_FIFO) g.txf[g.txn++] = b;
        else {
            g.r[R_INTERRUPT] |= I_ALERT;
            g.r[R_STATUS0] |= 0x08u;
        }
        fifo_status();
        if (g.tx_data_left != 0u) g.tx_data_left--;
        else if ((b & 0xe0u) == T_PACKSYM) g.tx_data_left = b & 0x1fu;
        else if (b == T_TXON) start_tx(t);
        return MM_TRUE;
    }
    if (read_only(reg) || reg >= NREG) return MM_TRUE;
    g.r[reg] = b;
    switch (reg) {
    case R_RESET:
        g.r[R_RESET] = 0u;
        if (b & 0x01u) {
            logf_head(t, "RESET");
            fprintf(g.log, " SW_RESET: registers back to their reset values\n");
            por();
            if (g.bist) mm_typec_bist_carrier(t, MM_FALSE);
            g.bist = MM_FALSE;
        }
        if (b & 0x02u) {
            logf_head(t, "RESET");
            fprintf(g.log, " PD_RESET: FIFOs empty, the transmitter stops%s\n",
                    g.rx_hung ? "; the receiver still hangs" : "");
            g.txn = g.rxn = 0u;
    g.tx_data_left = 0u;
            g.tx_waiting = MM_FALSE;
            mm_rp2350_ev_cancel(&g.ev_gcrc_wait);
            mm_rp2350_ev_cancel(&g.ev_tx_start);
            fifo_status();
        }
        break;
    case R_CONTROL0:
        g.r[R_CONTROL0] &= (mm_u8)~0x41u;
        if (b & 0x40u) { /* TX_FLUSH */
            g.txn = 0u;
        g.tx_data_left = 0u;
            fifo_status();
        }
        if (b & 0x01u) start_tx(t); /* TX_START */
        break;
    case R_CONTROL1:
        g.r[R_CONTROL1] &= (mm_u8)~0x04u;
        if (g.bist && !(b & BIST_MODE2)) {
            g.bist = MM_FALSE;
            mm_typec_bist_carrier(t, MM_FALSE);
        }
        if (b & 0x04u) { /* RX_FLUSH */
            g.rxn = 0u;
            if (g.rx_on_wire) g.rx_flushed_mid = MM_TRUE; /* that frame lands without its token */
            fifo_status();
        }
        break;
    case R_CONTROL3:
        if (b & 0x40u) { /* SEND_HARD_RESET: the ordered set needs no GoodCRC */
            struct mm_pd_frame hr;
            g.r[R_CONTROL3] &= (mm_u8)~0x40u;
            memset(&hr, 0, sizeof(hr));
            hr.sop = MM_PD_HARD_RESET;
            hr.crc_ok = MM_TRUE;
            g.tx_waiting = MM_FALSE;
            mm_rp2350_ev_cancel(&g.ev_gcrc_wait);
            g.tx_retries = 0u;
            send_now(t, &hr);
        }
        break;
    case R_CONTROL2:
        control2_written(t, old);
        break;
    case R_MEASURE:
        if (g.settle_us) {
            g.meas_until = t + mm_rp2350_us_to_cycles(g.settle_us);
            mm_rp2350_ev_arm(&g.ev_settle, g.meas_until);
        }
        break;
    case R_SWITCHES0:
        g.sw0_written = MM_TRUE;
        if (((old ^ b) & 0x0cu) && g.settle_us) { /* MEAS_CC moved */
            g.meas_until = t + mm_rp2350_us_to_cycles(g.settle_us);
            mm_rp2350_ev_arm(&g.ev_settle, g.meas_until);
        }
        if ((old & 0x03u) && !(old & 0xc0u) && (b & 0xc0u) && g.flip_nack_us) {
            g.flip_until = t + mm_rp2350_us_to_cycles(g.flip_nack_us);
            logf_head(t, "CC");
            fprintf(g.log, " sink-to-source flip: FIFOS refused for %lu us\n", (unsigned long)g.flip_nack_us);
        }
        break;
    default:
        break;
    }
    return MM_TRUE;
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
    if (g.nack_left != 0u && g.ptr == g.nack_reg) {
        g.nack_left--;
        logf_head(t, "NACK");
        fprintf(g.log, " write to 0x%02x refused (nack_write)\n", (unsigned)g.ptr);
        return MM_FALSE;
    }
    if (g.ptr < NREG && !reg_write(t, g.ptr, b)) {
        logf_head(t, "NACK");
        fprintf(g.log, " write to 0x%02x refused\n", (unsigned)g.ptr);
        return MM_FALSE;
    }
    advance_ptr();
    update(t);
    return MM_TRUE;
}

static mm_u8 dev_read(void *ctx, mm_u64 t)
{
    mm_u8 v = 0u;
    (void)ctx;
    if (g.ptr == R_FIFOS) {
        if (g.rxn != 0u) { /* empty: an undefined byte, 0 here */
            v = g.rxf[0];
            memmove(g.rxf, g.rxf + 1, --g.rxn);
            fifo_status();
        }
    } else if (g.ptr < NREG) {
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
    if (strcmp(name, "nack_write") == 0) {
        char *end;
        unsigned long reg = strtoul(value, &end, 0);
        if (*end != ':' || reg >= NREG) {
            snprintf(err, err_len, "nack_write wants <reg>:<count>");
            return MM_FALSE;
        }
        g.nack_reg = (mm_u8)reg;
        g.nack_left = (mm_u32)strtoul(end + 1, 0, 0);
        return MM_TRUE;
    }
    return mm_typec_set(name, value, err, err_len);
}

static const struct mm_rp2350_i2c_dev_ops k_ops = {dev_start, dev_write, dev_read, 0, dev_stop, 0, dev_set};

static void load_env(void)
{
    const char *v = getenv("M33MU_FUSB302");
    const char *p;
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    g.bus = BOARD_BUS_MAIN;
    g.addr = BOARD_ADDR_TYPEC;
    g.int_gpio = BOARD_GPIO_AUDIO_HEADSET_INT;
    g.exp_bit = BOARD_MAIN_FUSB302_INTN;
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
    mm_rp2350_ev_init(&g.ev_gcrc_wait, on_gcrc_wait, 0);
    mm_rp2350_ev_init(&g.ev_ack_start, on_ack_start, 0);
    mm_rp2350_ev_init(&g.ev_ack_end, on_ack_end, 0);
    mm_rp2350_ev_init(&g.ev_tx_start, on_tx_start, 0);
    mm_rp2350_ev_init(&g.ev_tx_sent, on_tx_sent, 0);
    mm_rp2350_ev_init(&g.ev_settle, on_update, 0);
    mm_rp2350_ev_init(&g.ev_traffic, on_update, 0);
    g.settle_us = 150u; /* the bench: stale ~50-100 us after the write */
    g.bclvl_noise = 1;
    if ((p = getenv("M33MU_FUSB302_SETTLE_US")) != 0 && p[0] != '\0') g.settle_us = (mm_u32)strtoul(p, 0, 0);
    if ((p = getenv("M33MU_FUSB302_BCLVL_NOISE")) != 0 && p[0] != '\0') g.bclvl_noise = (int)strtol(p, 0, 0);
    g.q_gcrc_filter = 1;
    g.q_ext_ack = 1;
    g.q_coll_keep = 1;
    g.q_hr_hang = 1;
    g.t_gcrc_us = 1000u;
    g.flip_nack_us = 20000u;
    if ((p = getenv("M33MU_FUSB302_FLIP_NACK_US")) != 0 && p[0] != '\0') g.flip_nack_us = (mm_u32)strtoul(p, 0, 0);
    if ((p = getenv("M33MU_FUSB302_TXSENT_DELAY_US")) != 0 && p[0] != '\0') g.txsent_delay_us = (mm_u32)strtoul(p, 0, 0);
    if ((p = getenv("M33MU_FUSB302_GCRC_FILTER")) != 0 && p[0] != '\0') g.q_gcrc_filter = (int)strtol(p, 0, 0);
    if ((p = getenv("M33MU_FUSB302_EXT_ACK")) != 0 && p[0] != '\0') g.q_ext_ack = (int)strtol(p, 0, 0);
    if ((p = getenv("M33MU_FUSB302_COLL_KEEP")) != 0 && p[0] != '\0') g.q_coll_keep = (int)strtol(p, 0, 0);
    if ((p = getenv("M33MU_FUSB302_HR_HANG")) != 0 && p[0] != '\0') g.q_hr_hang = (int)strtol(p, 0, 0);
    mm_typec_pd_chip(on_wire, 0);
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
    fprintf(stderr, "[FUSB302] reg_writes=%llu reg_reads=%llu int_asserts=%llu togdone=%llu pd_tx=%llu pd_rx=%llu\n",
            (unsigned long long)g.n_wr, (unsigned long long)g.n_rd, (unsigned long long)g.n_int,
            (unsigned long long)g.n_togdone, (unsigned long long)g.n_tx, (unsigned long long)g.n_rx);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}

void mm_rp2350_fusb302_power_cycle(void)
{
    mm_u64 t = mm_rp2350_now_cycles();
    if (g.enabled <= 0) return;
    por();
    mm_rp2350_ev_cancel(&g.ev_ack_end);
    mm_rp2350_ev_cancel(&g.ev_tx_sent);
    mm_rp2350_ev_cancel(&g.ev_settle);
    mm_rp2350_ev_cancel(&g.ev_traffic);
    logf_head(t, "POWER");
    fprintf(g.log, " cycled: registers back to their reset values\n");
    update(t);
    mm_typec_power_cycle(t); /* what is plugged in starts afresh */
    fflush(g.log);
}
