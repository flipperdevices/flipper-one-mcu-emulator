/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Behavioural model of a TI BQ25798 buck-boost battery charger, as a device in
 * the I2C device table (the Flipper One main bus).  It exists so that a
 * firmware's charger driver finds the part, configures it and sees a charger
 * plugged in or pulled out; it is NOT a model of the silicon: no power stage,
 * no charge cycle in time, no MPPT, no backup mode, no D+/D- detection.
 *
 * Environment:
 *   M33MU_BQ25798=1          enable (default: off)
 *   M33MU_BQ25798_BUS=pio    i2c0, i2c1 or pio
 *   M33MU_BQ25798_ADDR=0x6b  7-bit address
 *   M33MU_BQ25798_LOG=<file> register access log ("-" or unset: stdout)
 *   M33MU_BQ25798_VBUS=0     input voltage at the start, mV (0: nothing plugged)
 *   M33MU_BQ25798_VBAT=7600  battery voltage, mV
 *   M33MU_BQ25798_ILIM_MA=440  the input current limit the ILIM_HIZ pin sets
 *                            (0: none): R148 255k / R150 100k from REGN
 *                            4.8 V give 1.35 V, (1.35 V - 1 V) / 0.8 Ohm;
 *                            it limits the input with IINDPM while EN_EXTILIM
 *                            (REG14 bit 1, on after a reset) is set
 * Physical inputs a test sets during a run (`monitor dev pio 0x6b set ...`):
 *   vbus <mV>   input voltage: plugging (> 3.5 V) or pulling a charger
 *   vbat <mV>   battery voltage
 *   ilim <mA>   the ILIM_HIZ pin's limit (0: none)
 *   load <mA>   what the system draws from the battery when not charging
 *   tdie <C>    die temperature
 *   otg_short 0|1  a short on VBUS: OTG holds nothing up while it lasts (the
 *               trace still shows what EN_OTG asks for)
 *   nack_write <reg>:<n>  the next n data bytes written to register reg are
 *                NACKed and not stored
 *   pd_nack <n>  while VBUS_PD_EN is on, the next n transactions are NACKed
 *               at the address: a pull-down the firmware cannot turn off (a
 *               NACK of a write's last byte would not do: the PIO I2C master
 *               ignores it)
 * VBUS is the shared net of rp2350_vbus.c: `vbus` sets the test's source on
 * it (and the level at once); EN_OTG (REG12 bit 6) sources it at VOTG
 * (REG0B), VBUS_PD_EN (REG16 bit 3) turns on its pull-down; a Type-C partner
 * model may source it as well. They act at the STOP of the write, so VOTG
 * changes as one value, not a byte at a time.
 * INT is open drain to P0_2 of the Main Expander (rp2350_pcal6416.c): a
 * pulse, pulled low and released at once; the expander's input latch keeps
 * it (the 256 us pulse width of the data sheet is not modelled).
 *
 * Registers (BQ25798 data sheet, register map 9.5): one byte each from 0x00
 * to 0x48; a 16-bit register is two bytes, most significant first.  A write
 * or a read moves the pointer on by one byte.  Power-on values are the data
 * sheet's, with the PROG pin set for a 2-cell battery: VREG 8.4 V, ICHG 1 A,
 * IINDPM 3 A, VSYSMIN 7 V, VAC_OVP 7 V (the BQ25798 value).
 *   REG09 REG_RST    restores the power-on values; reads back 0
 *   REG10 WD_RST     reads back 0
 *   REG1B..REG1F     status, from the inputs: VBUS_PRESENT and PG above 3.5 V,
 *                    VBUS_STAT 5 (unknown adaptor) or 7 (OTG), CHG_STAT fast
 *                    charge (3) below VREG, termination done (7) at VREG, not
 *                    charging (0) without input, with EN_CHG 0 or in HIZ
 *   REG22..REG27     flags: set when the status bit they follow changes,
 *                    cleared by reading; an unmasked new flag pulses INT
 *   REG31..REG45     ADC, refreshed while ADC_EN is 1: IBUS, IBAT (charge
 *                    current while charging, -load otherwise), VBUS, VAC1,
 *                    VAC2 0, VBAT, VSYS (VBAT, at least VSYSMIN), TS 50 %,
 *                    TDIE (0.5 C), D+/D- 0
 *   REG48            part information: PN 011 (BQ25798), DEV_REV 1
 * Writes to read-only registers (status, flags, ADC, part information) are
 * ignored.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_bq25798.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_pcal6416.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_timers.h"
#include "rp2350/rp2350_trace.h"
#include "rp2350/rp2350_vbus.h"

#define NREG 0x49u

/* power-on values, 0x00..0x48 (16-bit registers MSB first) */
static const mm_u8 k_por[NREG] = {
    /* 00 VSYSMIN 7.0 V */ 0x12,
    /* 01 VREG 8.4 V */ 0x03, 0x48,
    /* 03 ICHG 1 A */ 0x00, 0x64,
    /* 05 VINDPM */ 0x24,
    /* 06 IINDPM 3 A */ 0x01, 0x2c,
    /* 08 */ 0xc3,
    /* 09 */ 0x05,
    /* 0A 2 cells */ 0x63,
    /* 0B VOTG */ 0x00, 0xdc,
    /* 0D IOTG */ 0x4b,
    /* 0E */ 0x3d,
    /* 0F EN_CHG, EN_ICO, EN_TERM */ 0xa2,
    /* 10 WATCHDOG 40 s, VAC_OVP 7 V, VBUS_BACKUP */ 0xb5,
    /* 11 */ 0x40,
    /* 12 */ 0x00,
    /* 13 */ 0x01,
    /* 14 */ 0x16,
    /* 15 */ 0xaa,
    /* 16 */ 0xc0,
    /* 17 */ 0x7a,
    /* 18 */ 0x54,
    /* 19 ICO_ILIM */ 0x00, 0x00,
    /* 1B..1F status */ 0, 0, 0, 0, 0,
    /* 20..21 fault */ 0, 0,
    /* 22..27 flags */ 0, 0, 0, 0, 0, 0,
    /* 28..2D masks */ 0, 0, 0, 0, 0, 0,
    /* 2E ADC */ 0x30,
    /* 2F..30 */ 0, 0,
    /* 31..46 ADC */ 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    /* 47 */ 0x00,
    /* 48 PN 011, DEV_REV 1 */ 0x19,
};

static struct {
    int enabled;
    FILE *log;
    mm_u32 bus;
    mm_u32 addr;
    mm_u8 r[NREG];
    /* physical inputs */
    mm_u32 vbat_mv;
    mm_u32 load_ma;
    mm_u32 ilim_ma;     /* the ILIM_HIZ pin's input current limit, 0: none */
    mm_i32 tdie_c;
    mm_bool otg_short; /* VBUS shorted: OTG cannot hold it up */
    mm_u32 leak_mv, leak_kohm; /* a weak source on VBUS, rp2350_vbus.h */
    mm_u32 pd_nack; /* `pd_nack`: transactions still to refuse */
    mm_u8 nack_reg;         /* `nack_write`: register whose writes are refused */
    mm_u32 nack_left;
    /* transfer */
    mm_u8 ptr;
    mm_u8 addressed;
    mm_bool drive; /* a register written: the VBUS outputs again at the stop */
    mm_u8 rw;
    mm_u32 nbytes;
    mm_u8 first;
    mm_u8 seen[8];     /* bytes moved in this transfer, for the log */
    /* counters */
    mm_u64 n_wr;
    mm_u64 n_rd;
    mm_u64 n_int;
    mm_u64 n_rst;
} g = {.enabled = -1};

static mm_bool read_only(mm_u32 reg)
{
    return (reg >= 0x1bu && reg <= 0x27u) || (reg >= 0x31u && reg <= 0x46u) || reg == 0x48u || reg == 0x19u ||
           reg == 0x1au;
}

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return cycles / per_us;
}

static void logf_head(mm_u64 t, const char *what)
{
    fprintf(g.log, "t_us=%-10llu %-5s", (unsigned long long)to_us(t), what);
}

static mm_u16 get16(mm_u32 reg)
{
    return (mm_u16)(((mm_u16)g.r[reg] << 8) | g.r[reg + 1u]);
}

static void put16(mm_u32 reg, mm_u16 v)
{
    g.r[reg] = (mm_u8)(v >> 8);
    g.r[reg + 1u] = (mm_u8)v;
}

/* OTG drives the net only with nothing else sourcing it */
static mm_bool otg_active(void)
{
    return ((g.r[0x12] & 0x40u) && mm_rp2350_vbus_source(MM_RP2350_VBUS_TEST) == 0u &&
            mm_rp2350_vbus_source(MM_RP2350_VBUS_PARTNER) == 0u) ? MM_TRUE : MM_FALSE;
}

static mm_bool vbus_present(void)
{
    return (mm_rp2350_vbus_mv() > 3500u && !otg_active()) ? MM_TRUE : MM_FALSE;
}

/* what EN_OTG asks the converter for: VOTG, or 0 */
static mm_u32 otg_out(void)
{
    return (g.r[0x12] & 0x40u) ? ((mm_u32)get16(0x0b) & 0x7ffu) * 10u + 2800u : 0u;
}

/* the charger's own outputs to the VBUS net */
static void drive_vbus(void)
{
    mm_rp2350_vbus_set_pulldown((g.r[0x16] & 0x08u) ? MM_TRUE : MM_FALSE);
    mm_rp2350_vbus_set_source(MM_RP2350_VBUS_OTG, g.otg_short ? 0u : otg_out());
}

/* the input current limit: IINDPM, and the ILIM_HIZ pin's with EN_EXTILIM */
static mm_u32 input_limit(void)
{
    mm_u32 ma = (mm_u32)get16(0x06) * 10u;
    if ((g.r[0x14] & 0x02u) && g.ilim_ma != 0u && g.ilim_ma < ma) ma = g.ilim_ma;
    return ma;
}

static mm_bool charging(void)
{
    mm_bool present = vbus_present();
    mm_bool en_chg = (g.r[0x0f] & 0x20u) ? MM_TRUE : MM_FALSE;
    mm_bool hiz = (g.r[0x0f] & 0x04u) ? MM_TRUE : MM_FALSE;
    return (present && en_chg && !hiz) ? MM_TRUE : MM_FALSE;
}

/* Status and ADC registers from the inputs; flags for what changed, and an
 * INT pulse when an unmasked flag is new. */
static void refresh(mm_u64 t)
{
    mm_u8 old0 = g.r[0x1b], old1 = g.r[0x1c];
    mm_u32 vbus_mv = mm_rp2350_vbus_mv();
    mm_bool present = vbus_present();
    mm_bool otg = otg_active();
    mm_u32 vreg = (mm_u32)get16(0x01) * 10u;
    mm_u32 chg = 0u;
    mm_u8 new_flags0, new_flags1, unmasked;

    if (charging()) chg = (g.vbat_mv + 20u >= vreg) ? 7u : 3u;
    g.r[0x1b] = (mm_u8)((present ? 0x01u : 0u) | (present ? 0x02u : 0u) | (present ? 0x08u : 0u));
    g.r[0x1c] = (mm_u8)((chg << 5) | ((otg ? 7u : (present ? 5u : 0u)) << 1));

    new_flags0 = (mm_u8)(old0 ^ g.r[0x1b]);
    new_flags1 = 0u;
    if ((old1 ^ g.r[0x1c]) & 0xe0u) new_flags1 |= 0x80u; /* CHG_FLAG */
    if ((old1 ^ g.r[0x1c]) & 0x1eu) new_flags1 |= 0x10u; /* VBUS_FLAG */
    g.r[0x22] |= new_flags0;
    g.r[0x23] |= new_flags1;
    unmasked = (mm_u8)((new_flags0 & ~g.r[0x28]) | (new_flags1 & ~g.r[0x29]));

    if (g.r[0x2e] & 0x80u) { /* ADC_EN */
        mm_u32 ichg = (mm_u32)get16(0x03) * 10u;
        mm_u32 iindpm = input_limit();
        mm_u32 vsysmin = 2500u + 250u * (g.r[0x00] & 0x3fu);
        mm_i32 ibat = (chg == 3u) ? (mm_i32)ichg : (chg == 7u ? 0 : -(mm_i32)g.load_ma);
        mm_u32 ibus = 0u;
        if (present && vbus_mv != 0u) {
            ibus = (mm_u32)(((mm_u64)(ibat > 0 ? (mm_u32)ibat : 0u) + g.load_ma) * g.vbat_mv / vbus_mv);
            if (ibus > iindpm) ibus = iindpm;
        }
        put16(0x31, (mm_u16)ibus);
        put16(0x33, (mm_u16)(mm_i16)ibat);
        put16(0x35, (mm_u16)vbus_mv);
        put16(0x37, (mm_u16)vbus_mv);
        put16(0x39, 0u);
        put16(0x3b, (mm_u16)g.vbat_mv);
        put16(0x3d, (mm_u16)(g.vbat_mv > vsysmin ? g.vbat_mv : vsysmin));
        put16(0x3f, 512u); /* 50 % */
        put16(0x41, (mm_u16)(mm_i16)(g.tdie_c * 2));
    }

    /* what the board may draw from VBUS at most: the input current limit
     * while VBUS is there and the input is not in HIZ (a write in progress
     * is not looked at: IINDPM is one value of two bytes); with EN_EXTILIM
     * the ILIM_HIZ pin limits it too, a resistor on the board (not here) */
    if (!g.drive)
        mm_trace_sink(t, (vbus_present() && !(g.r[0x0f] & 0x04u)) ? input_limit() : 0u,
                            (g.r[0x14] & 0x02u) ? MM_TRUE : MM_FALSE);
    /* and what it puts on VBUS itself (OTG), apart from the partner's */
    mm_trace_otg(t, otg_out());
    mm_trace_pulldown(t, (g.r[0x16] & 0x08u) ? MM_TRUE : MM_FALSE);

    if ((g.r[0x1b] != old0 || g.r[0x1c] != old1) && g.log != 0) {
        logf_head(t, "STAT");
        fprintf(g.log, " REG1B=0x%02x REG1C=0x%02x (vbus %lu mV, vbat %lu mV, %s)\n", (unsigned)g.r[0x1b],
                (unsigned)g.r[0x1c], (unsigned long)vbus_mv, (unsigned long)g.vbat_mv,
                chg == 3u ? "charging" : chg == 7u ? "charge done" : "not charging");
    }
    if (unmasked != 0u) {
        g.n_int++;
        logf_head(t, "INT");
        fprintf(g.log, " pulse, flags 0x22=0x%02x 0x23=0x%02x\n", (unsigned)g.r[0x22], (unsigned)g.r[0x23]);
        /* open drain on the Main Expander's P0_2, latched there */
        (void)mm_rp2350_pcal6416_set_inputs(BOARD_EXP_MAIN, BOARD_BIT(BOARD_MAIN_BQ25798_INTN), 0u);
        (void)mm_rp2350_pcal6416_set_inputs(BOARD_EXP_MAIN, BOARD_BIT(BOARD_MAIN_BQ25798_INTN),
                                            BOARD_BIT(BOARD_MAIN_BQ25798_INTN));
    }
    if (g.log != 0) fflush(g.log);
}

static void power_on(void)
{
    memcpy(g.r, k_por, sizeof(g.r));
    drive_vbus();
}

static void on_vbus(void *ctx, mm_u64 t, mm_u32 mv)
{
    (void)ctx; (void)mv;
    refresh(t);
}

static void load_env(void)
{
    const char *v = getenv("M33MU_BQ25798");
    const char *p;
    mm_u32 vbus_mv = 0u;
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    g.bus = BOARD_BUS_MAIN;
    g.addr = BOARD_ADDR_CHARGER;
    g.vbat_mv = 7600u;
    g.leak_mv = 0u;
    g.leak_kohm = 11u;
    g.ilim_ma = 440u;
    g.load_ma = 0u;
    g.tdie_c = 30;
    if ((p = getenv("M33MU_BQ25798_BUS")) != 0 && p[0] != '\0') (void)mm_rp2350_i2c_bus_by_name(p, &g.bus);
    if ((p = getenv("M33MU_BQ25798_ADDR")) != 0 && p[0] != '\0') g.addr = (mm_u32)strtoul(p, 0, 0) & 0x7fu;
    if ((p = getenv("M33MU_BQ25798_VBUS")) != 0 && p[0] != '\0') vbus_mv = (mm_u32)strtoul(p, 0, 0);
    if ((p = getenv("M33MU_BQ25798_VBAT")) != 0 && p[0] != '\0') g.vbat_mv = (mm_u32)strtoul(p, 0, 0);
    if ((p = getenv("M33MU_BQ25798_ILIM_MA")) != 0 && p[0] != '\0') g.ilim_ma = (mm_u32)strtoul(p, 0, 0);
    p = getenv("M33MU_BQ25798_LOG");
    if (p != 0 && p[0] != '\0' && strcmp(p, "-") != 0) g.log = fopen(p, "w");
    if (g.log == 0) g.log = stdout;
    power_on();
    mm_rp2350_vbus_set_source(MM_RP2350_VBUS_TEST, vbus_mv);
    mm_rp2350_vbus_listen(on_vbus, 0);
    fprintf(g.log, "# BQ25798 behavioural model (emulated, not silicon): addr=0x%02x vbus=%lu mV vbat=%lu mV; "
                   "t_us = emulated time since reset\n",
            (unsigned)g.addr, (unsigned long)vbus_mv, (unsigned long)g.vbat_mv);
    fflush(g.log);
    printf("[BQ25798] model on: addr=0x%02x vbus=%lu mV vbat=%lu mV\n", (unsigned)g.addr, (unsigned long)vbus_mv,
           (unsigned long)g.vbat_mv);
}

/* ---- the device on its bus ---- */

static mm_bool dev_start(void *ctx, mm_u64 t, mm_u8 addr7, mm_bool read)
{
    (void)ctx; (void)addr7;
    if (g.pd_nack > 0u && (g.r[0x16] & 0x08u)) {
        g.pd_nack--;
        logf_head(t, "NACK");
        fprintf(g.log, " address refused (pd_nack)\n");
        return MM_FALSE;
    }
    g.addressed = 1u;
    g.rw = read ? 1u : 0u;
    g.nbytes = 0u;
    g.first = g.ptr;
    refresh(t);
    return MM_TRUE;
}

static mm_bool dev_write(void *ctx, mm_u64 t, mm_u8 b)
{
    (void)ctx;
    if (g.nbytes++ == 0u) {
        g.ptr = b;
        g.first = b;
        return MM_TRUE;
    }
    if (g.nack_left != 0u && g.ptr == g.nack_reg) {
        g.nack_left--;
        logf_head(t, "NACK");
        fprintf(g.log, " write to 0x%02x refused (nack_write)\n", (unsigned)g.ptr);
        return MM_FALSE;
    }
    if (g.ptr < NREG) {
        mm_u32 reg = g.ptr;
        if (!read_only(reg)) {
            g.r[reg] = b;
            if (reg == 0x09u && (b & 0x40u)) { /* REG_RST */
                g.n_rst++;
                logf_head(t, "RST");
                fprintf(g.log, " registers back to their power-on values\n");
                power_on();
            }
            if (reg == 0x10u) g.r[0x10] &= (mm_u8)~0x08u; /* WD_RST reads back 0 */
            g.drive = MM_TRUE; /* at the stop: VOTG is one value of two bytes */
            refresh(t);
        }
    }
    g.ptr++;
    return MM_TRUE;
}

static mm_u8 dev_read(void *ctx, mm_u64 t)
{
    mm_u8 v;
    (void)ctx; (void)t;
    if (g.ptr >= NREG) {
        g.ptr++;
        return 0u;
    }
    v = g.r[g.ptr];
    if (g.ptr >= 0x22u && g.ptr <= 0x27u) g.r[g.ptr] = 0u; /* flags clear on read */
    if (g.nbytes < sizeof(g.seen)) g.seen[g.nbytes] = v;
    g.ptr++;
    g.nbytes++;
    return v;
}

static void dev_stop(void *ctx, mm_u64 t, mm_bool restart)
{
    (void)ctx; (void)restart;
    if (g.drive) {
        g.drive = MM_FALSE;
        drive_vbus();
        refresh(t);
    }
    if (!g.addressed) return;
    g.addressed = 0u;
    if (g.rw && g.nbytes != 0u) {
        mm_u32 i;
        g.n_rd++;
        logf_head(t, "RD");
        fprintf(g.log, " reg=0x%02x bytes=%lu:", (unsigned)g.first, (unsigned long)g.nbytes);
        for (i = 0; i < g.nbytes && i < sizeof(g.seen); ++i) fprintf(g.log, " %02x", (unsigned)g.seen[i]);
        fprintf(g.log, "%s\n", (g.first >= 0x22u && g.first <= 0x27u) ? "  (flags, cleared by the read)" : "");
    } else if (!g.rw && g.nbytes > 1u) {
        mm_u32 i;
        g.n_wr++;
        logf_head(t, "WR");
        fprintf(g.log, " reg=0x%02x bytes=%lu:", (unsigned)g.first, (unsigned long)(g.nbytes - 1u));
        for (i = 0; i + 1u < g.nbytes && i < 8u && g.first + i < NREG; ++i) fprintf(g.log, " %02x", (unsigned)g.r[g.first + i]);
        fprintf(g.log, "%s\n", read_only(g.first) ? "  IGNORED (read-only)" : "");
    }
    fflush(g.log);
}

static mm_bool dev_set(void *ctx, const char *name, const char *value, char *err, size_t err_len)
{
    char *end = 0;
    long v = strtol(value, &end, 0);
    (void)ctx;
    if (strcmp(name, "nack_write") == 0) {
        if (end == value || *end != ':' || v < 0 || v >= NREG) {
            snprintf(err, err_len, "nack_write wants <reg>:<count>");
            return MM_FALSE;
        }
        g.nack_reg = (mm_u8)v;
        g.nack_left = (mm_u32)strtoul(end + 1, 0, 0);
        return MM_TRUE;
    }
    if (end == value || *end != '\0') {
        snprintf(err, err_len, "BQ25798: value must be a number");
        return MM_FALSE;
    }
    if (strcmp(name, "vbus") == 0 && v >= 0) mm_rp2350_vbus_set_source(MM_RP2350_VBUS_TEST, (mm_u32)v);
    else if (strcmp(name, "vbus_leak") == 0 && v >= 0) {
        g.leak_mv = (mm_u32)v;
        mm_rp2350_vbus_set_leak(g.leak_mv, g.leak_kohm);
    } else if (strcmp(name, "vbus_leak_kohm") == 0 && v >= 0) {
        g.leak_kohm = (mm_u32)v;
        mm_rp2350_vbus_set_leak(g.leak_mv, g.leak_kohm);
    }
    else if (strcmp(name, "vbat") == 0 && v >= 0) g.vbat_mv = (mm_u32)v;
    else if (strcmp(name, "load") == 0 && v >= 0) g.load_ma = (mm_u32)v;
    else if (strcmp(name, "ilim") == 0 && v >= 0) g.ilim_ma = (mm_u32)v;
    else if (strcmp(name, "tdie") == 0) g.tdie_c = (mm_i32)v;
    else if (strcmp(name, "otg_short") == 0 && (v == 0 || v == 1)) {
        g.otg_short = v ? MM_TRUE : MM_FALSE;
        drive_vbus();
    } else if (strcmp(name, "pd_nack") == 0 && v >= 0) g.pd_nack = (mm_u32)v;
    else {
        snprintf(err, err_len,
                 "BQ25798: inputs are vbus <mV>, vbat <mV>, load <mA>, tdie <C>, otg_short 0|1, pd_nack <n>, nack_write <reg>:<n>");
        return MM_FALSE;
    }
    logf_head(mm_rp2350_now_cycles(), "SET");
    fprintf(g.log, " %s=%ld\n", name, v);
    refresh(mm_rp2350_now_cycles());
    return MM_TRUE;
}

static const struct mm_rp2350_i2c_dev_ops k_ops = {dev_start, dev_write, dev_read, 0, dev_stop, 0, dev_set};

void mm_rp2350_bq25798_attach(void)
{
    if (g.enabled < 0) load_env();
    if (!g.enabled) return;
    if (!mm_rp2350_i2c_attach(g.bus, (mm_u8)g.addr, "BQ25798", &k_ops, 0)) g.enabled = 0;
}

void mm_rp2350_bq25798_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[BQ25798] reg_writes=%llu reg_reads=%llu int_pulses=%llu resets=%llu\n",
            (unsigned long long)g.n_wr, (unsigned long long)g.n_rd, (unsigned long long)g.n_int,
            (unsigned long long)g.n_rst);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}

void mm_rp2350_bq25798_power_cycle(void)
{
    if (g.enabled <= 0) return;
    power_on();
    logf_head(mm_rp2350_now_cycles(), "POWER");
    fprintf(g.log, " cycled: registers back to their power-on values\n");
    fflush(g.log);
}
