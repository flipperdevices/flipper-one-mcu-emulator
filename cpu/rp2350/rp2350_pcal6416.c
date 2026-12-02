/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Behavioural model of an NXP PCAL6416A 16-bit I2C I/O expander, as devices
 * in the I2C device table (rp2350_i2c_dev.h).  It exists to capture what a
 * firmware's PCAL6416 driver puts on the bus and to answer plausibly; it is
 * NOT a model of the silicon.
 *
 * Two instances, the Flipper One expanders, each off unless its variable is
 * set:
 *   M33MU_PCAL6416=1         Control Expander: I2C0, 0x20, INT GPIO46, RESET GPIO43,
 *                            EXT 0xffff
 *   M33MU_PCAL6416_MAIN=1    Main Expander: PIO bus, 0x20, INT GPIO39, RESET GPIO38,
 *                            EXT 0x007f (inputs idle high, outputs read low)
 * and for each, with the same prefix:
 *   _LOG=<file>    register access log ("-" or unset: stdout)
 *   _BUS=0|1|pio   I2C0, I2C1 or the PIO bus
 *   _ADDR=0x20     7-bit address (ADDR pin low; 0x21 = high)
 *   _EXT=          level each port pin sees from outside while it is high
 *                  impedance (bit 8 + n = P1_n), at the start; tests change it
 *                  during a run (mm_rp2350_pcal6416_set_inputs)
 *   _INT=46        GPIO the INT output is wired to (-1: none)
 *   _RESET=43      GPIO that drives RESET (-1: none)
 *
 * Bus side: byte level, from the bus the device is attached to; the device
 * ACKs its own address and every byte written to it.
 *
 * Register side (PCAL6416A product data sheet Rev. 7.1, 30 August 2022,
 * sections 7.3 to 7.8, 8.1 and 8.2):
 *   write: first byte = command byte (register pointer), every further byte
 *          goes to the pointed register; the pointer then moves to the other
 *          register of the pair (00/01, 02/03 ... 4C/4D), so two data bytes
 *          fill a 16-bit pair, port 0 first when the command byte is even.
 *   read:  the pointed register, then the other one of the pair, and so on;
 *          the pointer is kept between transfers.
 *   00h/01h Input port     R, pin levels XOR Polarity inversion.  A pin
 *                          configured as output reads what it drives; any
 *                          other pin reads EXT.  A latched pin with a change
 *                          pending reads the level it changed to.
 *   02h/03h Output port    R/W, power-on FFh; reads back what was written
 *   04h/05h Polarity inv.  R/W, power-on 00h
 *   06h/07h Configuration  R/W, power-on FFh (1 = input)
 *   40h-43h Drive strength R/W, power-on FFh; stored only
 *   44h/45h Input latch    R/W, power-on 00h (1 = latched)
 *   46h/47h Pull enable    R/W, power-on 00h; stored only
 *   48h/49h Pull select    R/W, power-on FFh; stored only
 *   4Ah/4Bh Interrupt mask R/W, power-on FFh (1 = masked)
 *   4Ch/4Dh Interrupt stat R, pending and unmasked sources
 *   4Fh     Output config  R/W, power-on 00h, bit 0/1 = port 0/1 open drain
 *                          (an open-drain output only drives low); not part
 *                          of a pair, the pointer stays
 *   INT: a non-latched input pin is a pending source while its level differs
 *        from the Input port register content (the level at the last read of
 *        that port, or at reset); a latched input pin becomes one when its
 *        level changes, keeps the level it changed to, and stays pending,
 *        even if the level goes back, until its port is read (data sheet
 *        8.4: going back before the read does not clear it).  INT is low
 *        while a pending source is unmasked; reading the port clears it, and
 *        a latched pin that went back before the read raises nothing more.
 *   RESET: low restores the power-on register values and the device does not
 *        answer while it is low.  The pin is sampled when the bus addresses
 *        the device, when its inputs change and when the MCU reads its GPIO
 *        inputs.
 *
 * Not modelled: pull-up/pull-down resistors (46h-49h only store; EXT is the
 * level), drive strength, port pin timing (tv(Q), tv(INT), trst(INT)), level
 * translation and the two supplies, the reset pulse width.  Registers the
 * data sheet does not list (08h-3Fh, 4Eh, 50h and up) read FFh and ignore
 * writes; the data sheet does not say what the part does there.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_pcal6416.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_pads.h"
#include "rp2350/rp2350_timers.h"

struct pcal6416 {
    const char *name;
    const char *prefix;  /* environment variable prefix */
    int enabled;
    FILE *log;
    mm_u32 addr;
    mm_u32 bus;
    int int_pin;
    int reset_pin;
    mm_u16 ext_default;
    mm_u16 ext;
    /* registers, [0] = port 0, [1] = port 1 */
    mm_u8 out[2];
    mm_u8 pol[2];
    mm_u8 cfg[2];
    mm_u8 drv[4];
    mm_u8 latch[2];
    mm_u8 pue[2];
    mm_u8 pud[2];
    mm_u8 mask[2];
    mm_u8 odcfg;
    mm_u8 in_reg[2]; /* Input port register content, for the interrupt compare */
    mm_u16 lat_pend; /* latched pins with a change not read yet */
    mm_u16 lat_val;  /* the level they changed to */
    mm_u8 ptr;
    mm_u8 in_reset;
    mm_u8 int_low;
    /* transfer in progress */
    mm_u8 addressed;
    mm_u8 rw;
    mm_u8 xfer_reg;    /* register the first data byte went to / came from */
    mm_u32 n_data;     /* data bytes moved, the command byte not counted */
    mm_u32 n_wr_bytes; /* bytes received in a write transfer, command byte included */
    mm_u8 data[4];
    mm_u16 was;
    mm_u64 t_last;
    /* counters */
    mm_u64 n_match;
    mm_u64 n_wr;
    mm_u64 n_out_wr;
    mm_u64 n_rd;
    mm_u64 n_in_rd;
    mm_u64 n_int;
    mm_u64 n_reset;
    mm_u64 n_ext;
    mm_u16 last_out;
    /* who wants to know the outputs */
    mm_rp2350_pcal6416_fn out_fn[4];
    void *out_ctx[4];
    mm_u32 n_out_fn;
    mm_u16 out_high; /* what they were told last */
};

#define N_PCAL 2u

static struct pcal6416 g_dev[N_PCAL] = {
    {.name = "Control", .prefix = "M33MU_PCAL6416", .enabled = -1,
     .addr = 0x20u, .bus = MM_RP2350_I2C_BUS0, .int_pin = 46, .reset_pin = 43, .ext_default = 0xffffu},
    /* P0_0..P0_6 are fault, interrupt and power-good inputs, idle high; the
     * other pins are outputs that read low until the firmware drives them
     * (it reads them back at start and treats high host rails as a running
     * host) */
    {.name = "Main", .prefix = "M33MU_PCAL6416_MAIN", .enabled = -1,
     .addr = 0x20u, .bus = MM_RP2350_I2C_PIO, .int_pin = 39, .reset_pin = 38, .ext_default = 0x007fu},
};

static const char *const k_bus_name[MM_RP2350_I2C_BUSES] = {"I2C0", "I2C1", "PIO bus"};

static mm_bool reg_paired(mm_u32 reg)
{
    return (reg <= 0x07u || (reg >= 0x40u && reg <= 0x4du)) ? MM_TRUE : MM_FALSE;
}

static mm_bool reg_exists(mm_u32 reg)
{
    return (reg_paired(reg) || reg == 0x4fu) ? MM_TRUE : MM_FALSE;
}

static mm_bool reg_read_only(mm_u32 reg)
{
    return (reg <= 0x01u || reg == 0x4cu || reg == 0x4du) ? MM_TRUE : MM_FALSE;
}

static const char *reg_name(mm_u32 reg)
{
    if (reg == 0x4fu) return "OUTPUT_CONFIG";
    if (!reg_paired(reg)) return "(none)";
    switch (reg & 0xfeu) {
    case 0x00u: return "INPUT";
    case 0x02u: return "OUTPUT";
    case 0x04u: return "POLARITY";
    case 0x06u: return "CONFIG";
    case 0x40u: return "DRIVE_P0";
    case 0x42u: return "DRIVE_P1";
    case 0x44u: return "INPUT_LATCH";
    case 0x46u: return "PULL_ENABLE";
    case 0x48u: return "PULL_SELECT";
    case 0x4au: return "INT_MASK";
    default: return "INT_STATUS";
    }
}

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return cycles / per_us;
}

static void logf_head(struct pcal6416 *d, mm_u64 t, const char *what)
{
    fprintf(d->log, "t_us=%-10llu %-5s", (unsigned long long)to_us(t), what);
}

static mm_u16 u16(const mm_u8 r[2])
{
    return (mm_u16)(((mm_u16)r[1] << 8) | r[0]);
}

/* Pins the device drives, and the level on all 16 pins. */
static mm_u16 pins_driven(const struct pcal6416 *d)
{
    return (mm_u16)~u16(d->cfg);
}

static mm_u16 pin_levels(const struct pcal6416 *d)
{
    mm_u16 outputs = pins_driven(d);
    mm_u16 out = u16(d->out);
    mm_u16 od = (mm_u16)(((d->odcfg & 1u) ? 0x00ffu : 0u) | ((d->odcfg & 2u) ? 0xff00u : 0u));
    mm_u16 low = (mm_u16)(outputs & ~out);
    mm_u16 high = (mm_u16)(outputs & out & ~od);
    return (mm_u16)((d->ext | high) & ~low);
}

static mm_u16 input_now(const struct pcal6416 *d)
{
    return (mm_u16)(pin_levels(d) ^ u16(d->pol));
}

/* What the Input port registers read: latched changes win. */
static mm_u16 input_reg(const struct pcal6416 *d)
{
    return (mm_u16)((input_now(d) & ~d->lat_pend) | (d->lat_val & d->lat_pend));
}

static mm_u16 int_status(const struct pcal6416 *d)
{
    mm_u16 inputs = u16(d->cfg);
    mm_u16 latched = (mm_u16)(u16(d->latch) & inputs);
    mm_u16 live = (mm_u16)((input_now(d) ^ u16(d->in_reg)) & inputs & ~latched);
    mm_u16 pending = (mm_u16)(live | (d->lat_pend & latched));
    return (mm_u16)(pending & ~u16(d->mask));
}

static void update_int(struct pcal6416 *d, mm_u64 t)
{
    mm_u16 st = int_status(d);
    mm_u8 low = (st != 0u) ? 1u : 0u;
    if (low == d->int_low) return;
    d->int_low = low;
    if (low) d->n_int++;
    logf_head(d, t, "INT");
    if (low) fprintf(d->log, " asserted (low), status=0x%04x\n", (unsigned)st);
    else fprintf(d->log, " released (high)\n");
    fflush(d->log);
}

/* A latched input pin whose level moved off the Input register content
 * keeps the new level until its port is read. */
static void sample_inputs(struct pcal6416 *d, mm_u64 t)
{
    mm_u16 latched = (mm_u16)(u16(d->latch) & u16(d->cfg));
    mm_u16 now = input_now(d);
    mm_u16 changed = (mm_u16)((now ^ u16(d->in_reg)) & latched & ~d->lat_pend);
    d->lat_pend = (mm_u16)((d->lat_pend | changed) & latched);
    d->lat_val = (mm_u16)((d->lat_val & ~changed) | (now & changed));
    update_int(d, t);
}

/* the pins driven high; undriven pins read low (pulled down on the board) */
static mm_u16 driven_high(const struct pcal6416 *d)
{
    return (mm_u16)(pin_levels(d) & pins_driven(d));
}

static void outputs_changed(struct pcal6416 *d, mm_u64 t)
{
    mm_u16 now = driven_high(d);
    mm_u32 i;
    if (now == d->out_high) return;
    d->out_high = now;
    for (i = 0; i < d->n_out_fn; i++) d->out_fn[i](d->out_ctx[i], t, now);
}

static void power_on(struct pcal6416 *d)
{
    mm_u16 in;
    memset(d->out, 0xff, sizeof(d->out));
    memset(d->pol, 0x00, sizeof(d->pol));
    memset(d->cfg, 0xff, sizeof(d->cfg));
    memset(d->drv, 0xff, sizeof(d->drv));
    memset(d->latch, 0x00, sizeof(d->latch));
    memset(d->pue, 0x00, sizeof(d->pue));
    memset(d->pud, 0xff, sizeof(d->pud));
    memset(d->mask, 0xff, sizeof(d->mask));
    d->odcfg = 0u;
    d->ptr = 0u;
    d->lat_pend = 0u;
    d->lat_val = 0u;
    in = input_now(d);
    d->in_reg[0] = (mm_u8)(in & 0xffu);
    d->in_reg[1] = (mm_u8)(in >> 8);
    d->int_low = 0u;
    d->addressed = 0u;
    d->n_data = 0u;
    d->n_wr_bytes = 0u;
}

static mm_u8 *reg_store(struct pcal6416 *d, mm_u32 reg)
{
    switch (reg) {
    case 0x02u: case 0x03u: return &d->out[reg & 1u];
    case 0x04u: case 0x05u: return &d->pol[reg & 1u];
    case 0x06u: case 0x07u: return &d->cfg[reg & 1u];
    case 0x40u: case 0x41u: case 0x42u: case 0x43u: return &d->drv[reg & 3u];
    case 0x44u: case 0x45u: return &d->latch[reg & 1u];
    case 0x46u: case 0x47u: return &d->pue[reg & 1u];
    case 0x48u: case 0x49u: return &d->pud[reg & 1u];
    case 0x4au: case 0x4bu: return &d->mask[reg & 1u];
    case 0x4fu: return &d->odcfg;
    default: break;
    }
    return 0;
}

static mm_u8 reg_get(struct pcal6416 *d, mm_u32 reg)
{
    const mm_u8 *p;
    if (reg <= 0x01u) return (mm_u8)(input_reg(d) >> (8u * reg));
    if (reg == 0x4cu || reg == 0x4du) return (mm_u8)(int_status(d) >> (8u * (reg & 1u)));
    p = reg_store(d, reg);
    return (p != 0) ? *p : 0xffu;
}

/* The pair a register belongs to as one value, port 1 in the high byte. */
static mm_u16 pair16(struct pcal6416 *d, mm_u32 reg)
{
    if (!reg_paired(reg)) return reg_get(d, reg);
    return (mm_u16)(((mm_u16)reg_get(d, reg | 1u) << 8) | reg_get(d, reg & ~1u));
}

static const char *env(const struct pcal6416 *d, const char *suffix)
{
    char name[64];
    snprintf(name, sizeof(name), "%s%s", d->prefix, suffix);
    return getenv(name);
}

static void load_env(struct pcal6416 *d)
{
    const char *v = env(d, "");
    const char *p;
    d->enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!d->enabled) return;
    d->ext = d->ext_default;
    if ((p = env(d, "_ADDR")) != 0 && p[0] != '\0') d->addr = (mm_u32)strtoul(p, 0, 0) & 0x7fu;
    if ((p = env(d, "_BUS")) != 0 && p[0] != '\0') {
        d->bus = (strcmp(p, "pio") == 0 || strcmp(p, "PIO") == 0) ? MM_RP2350_I2C_PIO
                                                                  : (mm_u32)strtoul(p, 0, 0) % MM_RP2350_I2C_BUSES;
    }
    if ((p = env(d, "_EXT")) != 0 && p[0] != '\0') d->ext = (mm_u16)strtoul(p, 0, 0);
    if ((p = env(d, "_INT")) != 0 && p[0] != '\0') d->int_pin = (int)strtol(p, 0, 0);
    if ((p = env(d, "_RESET")) != 0 && p[0] != '\0') d->reset_pin = (int)strtol(p, 0, 0);
    if (d->int_pin > 47) d->int_pin = -1;
    if (d->reset_pin > 47) d->reset_pin = -1;
    p = env(d, "_LOG");
    if (p != 0 && p[0] != '\0' && strcmp(p, "-") != 0) d->log = fopen(p, "w");
    if (d->log == 0) d->log = stdout;
    power_on(d);
    fprintf(d->log, "# PCAL6416A behavioural model (emulated, not silicon), %s Expander: bus=%s addr=0x%02x "
                    "INT=GPIO%d RESET=GPIO%d ext=0x%04x; t_us = emulated time since reset; 16-bit values are "
                    "port 1 << 8 | port 0\n",
            d->name, k_bus_name[d->bus], (unsigned)d->addr, d->int_pin, d->reset_pin, (unsigned)d->ext);
    fflush(d->log);
    printf("[PCAL6416] %s Expander model on: bus=%s addr=0x%02x INT=GPIO%d RESET=GPIO%d ext=0x%04x\n",
           d->name, k_bus_name[d->bus], (unsigned)d->addr, d->int_pin, d->reset_pin, (unsigned)d->ext);
}

/* RESET follows its line: low resets the registers, held low keeps the part
 * off the bus.  The firmware drives it as an open-drain output (OEOVER =
 * invert, OUTOVER = low) against the board's pull-up. */
static void reset_changed(void *ctx, mm_u64 t, mm_u64 changed, mm_u64 level)
{
    struct pcal6416 *d = (struct pcal6416 *)ctx;
    mm_u8 low = (level & (1ull << d->reset_pin)) == 0u ? 1u : 0u;
    (void)changed;
    if (low == d->in_reset) return;
    d->in_reset = low;
    logf_head(d, t, "RESET");
    if (low) {
        d->n_reset++;
        power_on(d);
        fprintf(d->log, " low: registers back to their power-on values\n");
        outputs_changed(d, t);
    } else {
        fprintf(d->log, " released\n");
    }
    fflush(d->log);
}

static void print_data(struct pcal6416 *d)
{
    mm_u32 i;
    fprintf(d->log, " bytes=%lu data=", (unsigned long)d->n_data);
    for (i = 0; i < d->n_data && i < sizeof(d->data); ++i) fprintf(d->log, "%s%02x", i ? " " : "", (unsigned)d->data[i]);
    if (d->n_data > sizeof(d->data)) fprintf(d->log, " ...");
}

/* Close the bookkeeping of the transfer that a STOP or a new START ends. */
static void end_xfer(struct pcal6416 *d)
{
    if (d->addressed) {
        if (d->rw) {
            if (d->n_data != 0u) {
                d->n_rd++;
                if (d->xfer_reg <= 0x01u) d->n_in_rd++;
                logf_head(d, d->t_last, "RD");
                fprintf(d->log, " reg=0x%02x %-13s", (unsigned)d->xfer_reg, reg_name(d->xfer_reg));
                print_data(d);
                if (d->n_data >= 2u && reg_paired(d->xfer_reg)) {
                    mm_u8 lo = (d->xfer_reg & 1u) ? d->data[1] : d->data[0];
                    mm_u8 hi = (d->xfer_reg & 1u) ? d->data[0] : d->data[1];
                    fprintf(d->log, " val=0x%04x", (unsigned)(((mm_u16)hi << 8) | lo));
                } else {
                    fprintf(d->log, " val=0x%02x", (unsigned)d->data[0]);
                }
                fprintf(d->log, "%s\n", reg_exists(d->xfer_reg) ? "" : "  (no such register)");
            }
        } else if (d->n_wr_bytes == 0u) {
            logf_head(d, d->t_last, "PROBE");
            fprintf(d->log, " address ACKed, no data\n");
        } else if (d->n_data == 0u) {
            logf_head(d, d->t_last, "PTR");
            fprintf(d->log, " reg=0x%02x %s%s\n", (unsigned)d->ptr, reg_name(d->ptr),
                    reg_exists(d->ptr) ? "" : "  (no such register)");
        } else {
            mm_u16 now = pair16(d, d->xfer_reg);
            d->n_wr++;
            logf_head(d, d->t_last, "WR");
            fprintf(d->log, " reg=0x%02x %-13s", (unsigned)d->xfer_reg, reg_name(d->xfer_reg));
            print_data(d);
            if (!reg_exists(d->xfer_reg)) {
                fprintf(d->log, "  IGNORED (no such register)\n");
            } else if (reg_read_only(d->xfer_reg)) {
                fprintf(d->log, "  IGNORED (read-only register)\n");
            } else {
                fprintf(d->log, " val=0x%04x was=0x%04x%s", (unsigned)now, (unsigned)d->was,
                        (now == d->was) ? " (unchanged)" : "");
                if ((d->xfer_reg & 0xfeu) == 0x02u || (d->xfer_reg & 0xfeu) == 0x06u) {
                    fprintf(d->log, "  pins driven: 0x%04x of outputs 0x%04x",
                            (unsigned)(pin_levels(d) & pins_driven(d)), (unsigned)pins_driven(d));
                }
                fprintf(d->log, "\n");
                if ((d->xfer_reg & 0xfeu) == 0x02u) {
                    d->n_out_wr++;
                    d->last_out = u16(d->out);
                }
                outputs_changed(d, d->t_last);
            }
        }
        fflush(d->log);
    }
    d->addressed = 0u;
    d->n_data = 0u;
    d->n_wr_bytes = 0u;
}

/* ---- the device on its bus ---- */

static mm_bool dev_start(void *ctx, mm_u64 t, mm_u8 addr7, mm_bool read)
{
    struct pcal6416 *d = (struct pcal6416 *)ctx;
    (void)addr7;
    end_xfer(d);
    if (d->in_reset) return MM_FALSE;
    d->n_match++;
    d->addressed = 1u;
    d->rw = read ? 1u : 0u;
    d->t_last = t;
    return MM_TRUE;
}

static mm_bool dev_write(void *ctx, mm_u64 t, mm_u8 byte)
{
    struct pcal6416 *d = (struct pcal6416 *)ctx;
    if (!d->addressed || d->rw) return MM_FALSE;
    d->t_last = t;
    if (d->n_wr_bytes == 0u) {
        d->ptr = byte;
    } else {
        mm_u8 *p = reg_store(d, d->ptr);
        if (d->n_data == 0u) {
            d->xfer_reg = d->ptr;
            d->was = pair16(d, d->ptr);
        }
        if (d->n_data < sizeof(d->data)) d->data[d->n_data] = byte;
        d->n_data++;
        if (p != 0) *p = (d->ptr == 0x4fu) ? (mm_u8)(byte & 0x03u) : byte;
        if (reg_paired(d->ptr)) d->ptr ^= 1u;
        sample_inputs(d, t); /* configuration, polarity or latch may have moved */
    }
    d->n_wr_bytes++;
    return MM_TRUE;
}

static mm_u8 dev_read(void *ctx, mm_u64 t)
{
    struct pcal6416 *d = (struct pcal6416 *)ctx;
    mm_u8 v;
    if (!d->addressed || !d->rw) return 0xffu;
    d->t_last = t;
    v = reg_get(d, d->ptr);
    if (d->ptr <= 0x01u) {
        /* reading a port clears its interrupt and its latched changes; a
         * latched pin that went back meanwhile is not a new change: the
         * compare starts again from the level it is at now */
        mm_u8 pend = (mm_u8)(d->lat_pend >> (8u * d->ptr));
        mm_u8 now = (mm_u8)(input_now(d) >> (8u * d->ptr));
        d->in_reg[d->ptr] = (mm_u8)((v & ~pend) | (now & pend));
        d->lat_pend = (mm_u16)(d->lat_pend & ~(0xffu << (8u * d->ptr)));
    }
    if (d->n_data == 0u) d->xfer_reg = d->ptr;
    if (d->n_data < sizeof(d->data)) d->data[d->n_data] = v;
    d->n_data++;
    if (reg_paired(d->ptr)) d->ptr ^= 1u;
    sample_inputs(d, t);
    return v;
}

static void dev_stop(void *ctx, mm_u64 t, mm_bool restart)
{
    (void)t;
    (void)restart;
    end_xfer((struct pcal6416 *)ctx);
}

/* INT (open drain with its pull-up) */
static void dev_pads(void *ctx, mm_u64 *high, mm_u64 *low)
{
    struct pcal6416 *d = (struct pcal6416 *)ctx;
    if (d->int_pin < 0) return;
    if (d->int_low) {
        if (low != 0) *low |= 1ull << d->int_pin;
    } else {
        if (high != 0) *high |= 1ull << d->int_pin;
    }
}

static mm_bool set_inputs(struct pcal6416 *d, mm_u16 mask, mm_u16 level);

/* `ext <value16>`: every port pin; `p<port>_<bit> 0|1`: one pin */
static mm_bool dev_set(void *ctx, const char *name, const char *value, char *err, size_t err_len)
{
    struct pcal6416 *d = (struct pcal6416 *)ctx;
    char *end = 0;
    unsigned long v = strtoul(value, &end, 0);
    unsigned port, bit;
    if (end == value || *end != '\0') {
        snprintf(err, err_len, "%s: value must be a number", d->name);
        return MM_FALSE;
    }
    if (strcmp(name, "ext") == 0) {
        if (v > 0xffffu) {
            snprintf(err, err_len, "%s: ext is 16 bits", d->name);
            return MM_FALSE;
        }
        return set_inputs(d, 0xffffu, (mm_u16)v);
    }
    if (sscanf(name, "p%u_%u", &port, &bit) == 2 && port < 2u && bit < 8u && v <= 1u) {
        mm_u16 m = (mm_u16)(1u << (8u * port + bit));
        return set_inputs(d, m, v ? m : 0u);
    }
    snprintf(err, err_len, "%s: inputs are `ext <0..0xffff>` and `p<0|1>_<0..7> <0|1>`", d->name);
    return MM_FALSE;
}

static const struct mm_rp2350_i2c_dev_ops k_dev_ops = {dev_start, dev_write, dev_read, 0, dev_stop, dev_pads, dev_set};

void mm_rp2350_pcal6416_attach(void)
{
    mm_u32 i;
    for (i = 0; i < N_PCAL; ++i) {
        struct pcal6416 *d = &g_dev[i];
        if (d->enabled < 0) load_env(d);
        if (!d->enabled) continue;
        if (!mm_rp2350_i2c_attach(d->bus, (mm_u8)d->addr, d->name, &k_dev_ops, d)) {
            d->enabled = 0;
            continue;
        }
        if (d->reset_pin >= 0) mm_rp2350_pads_watch(1ull << d->reset_pin, reset_changed, d);
    }
}

static mm_bool set_inputs(struct pcal6416 *d, mm_u16 mask, mm_u16 level)
{
    mm_u16 ext = (mm_u16)((d->ext & ~mask) | (level & mask));
    mm_u64 t;
    if (ext == d->ext) return MM_TRUE;
    t = mm_rp2350_now_cycles();
    logf_head(d, t, "EXT");
    fprintf(d->log, " pins 0x%04x -> 0x%04x\n", (unsigned)d->ext, (unsigned)ext);
    d->ext = ext;
    d->n_ext++;
    sample_inputs(d, t);
    fflush(d->log);
    return MM_TRUE;
}

mm_bool mm_rp2350_pcal6416_listen(mm_u32 bus, mm_u8 addr7, mm_rp2350_pcal6416_fn fn, void *ctx)
{
    mm_u32 i;
    for (i = 0; i < N_PCAL; i++) {
        struct pcal6416 *d = &g_dev[i];
        if (d->enabled <= 0 || d->bus != bus || d->addr != addr7 || d->n_out_fn >= 4u) continue;
        d->out_fn[d->n_out_fn] = fn;
        d->out_ctx[d->n_out_fn] = ctx;
        d->n_out_fn++;
        return MM_TRUE;
    }
    return MM_FALSE;
}

mm_u16 mm_rp2350_pcal6416_driven_high(mm_u32 bus, mm_u8 addr7)
{
    mm_u32 i;
    for (i = 0; i < N_PCAL; i++)
        if (g_dev[i].enabled > 0 && g_dev[i].bus == bus && g_dev[i].addr == addr7) return driven_high(&g_dev[i]);
    return 0u;
}

mm_bool mm_rp2350_pcal6416_set_inputs(mm_u32 bus, mm_u8 addr7, mm_u16 mask, mm_u16 level)
{
    mm_u32 i;
    for (i = 0; i < N_PCAL; ++i) {
        struct pcal6416 *d = &g_dev[i];
        if (d->enabled <= 0 || d->bus != bus || d->addr != addr7) continue;
        return set_inputs(d, mask, level);
    }
    return MM_FALSE;
}

void mm_rp2350_pcal6416_stats(void)
{
    mm_u32 i;
    for (i = 0; i < N_PCAL; ++i) {
        struct pcal6416 *d = &g_dev[i];
        if (d->enabled <= 0) continue;
        fprintf(stderr, "[PCAL6416] %s: addressed=%llu reg_writes=%llu (output=%llu, last=0x%04x) "
                        "reg_reads=%llu (input=%llu) int_asserted=%llu resets=%llu input_changes=%llu\n",
                d->name, (unsigned long long)d->n_match,
                (unsigned long long)d->n_wr, (unsigned long long)d->n_out_wr, (unsigned)d->last_out,
                (unsigned long long)d->n_rd, (unsigned long long)d->n_in_rd, (unsigned long long)d->n_int,
                (unsigned long long)d->n_reset, (unsigned long long)d->n_ext);
        if (d->log != 0 && d->log != stdout) fflush(d->log);
    }
}

void mm_rp2350_pcal6416_power_cycle(void)
{
    mm_u64 t = mm_rp2350_now_cycles();
    mm_u32 i;
    for (i = 0; i < N_PCAL; ++i) {
        struct pcal6416 *d = &g_dev[i];
        if (d->enabled <= 0) continue;
        d->n_reset++;
        power_on(d);
        logf_head(d, t, "POWER");
        fprintf(d->log, " cycled: registers back to their power-on values\n");
        outputs_changed(d, t);
        fflush(d->log);
    }
}
