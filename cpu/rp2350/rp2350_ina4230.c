/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Behavioural model of TI INA4230 4-channel current/power monitors, as
 * devices in the I2C device table (the Flipper One main bus has five).  The
 * register file is the chip's; the measurements come from inputs a test sets,
 * and are "converted" at once: no conversion time, no averaging, no noise, no
 * energy accumulation (ENERGY reads 0), no alert limits or ALERT pin.
 *
 * Environment:
 *   M33MU_INA4230=1           enable (default: off)
 *   M33MU_INA4230_BUS=pio     i2c0, i2c1 or pio
 *   M33MU_INA4230_ADDRS=0x40,0x41,0x43,0x44,0x46   7-bit addresses (up to 8)
 *   M33MU_INA4230_LOG=<file>  register log ("-" or unset: stdout)
 * Inputs a test sets during a run (`monitor dev pio 0x40 set ...`), per
 * channel n = 1..4, all 0 at the start:
 *   ch<n>_vbus <mV>      bus voltage
 *   ch<n>_vshunt <uV>    voltage across the shunt, signed (+ is current in)
 *
 * Registers (16-bit, MSB first; a write is the pointer then two bytes, a read
 * returns the register the pointer is at, which does not advance):
 *   ch*8 + 0  SHUNT_VOLTAGE  2.5 uV/LSB, 625 nV/LSB when the channel's RANGE
 *                            bit is set; saturates at +-0x7fff
 *   ch*8 + 1  BUS_VOLTAGE    1.6 mV/LSB
 *   ch*8 + 2  CURRENT        SHUNT_VOLTAGE * SHUNT_CAL / 2048
 *   ch*8 + 3  POWER          CURRENT * BUS_VOLTAGE / 20000 (32 current LSBs)
 *   ch*8 + 4  ENERGY         0
 *   ch*8 + 5  CALIBRATION    SHUNT_CAL, 15 bits
 *   ch*8 + 6/7 ALERT_LIMIT/ALERT_CONFIG  stored, no effect
 *   0x20 CONFIG1  POR 0xf127; MODE 000/100 is shutdown, the results hold;
 *        continuous modes convert on every read, triggered modes once per
 *        CONFIG1 write; only the ACTIVE_CHANNEL channels convert; MODE picks
 *        shunt, bus or both
 *   0x21 CONFIG2  RANGE per channel; RST resets every register; ACC_RST
 *        self-clears
 *   0x22 FLAGS    CVRF set by a conversion, cleared by reading FLAGS or
 *        writing CONFIG1; OVF when CURRENT or POWER saturated
 *   0x7e MANUFACTURER_ID 0x5449 ("TI")
 * Other registers read 0 and ignore writes.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_ina4230.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_timers.h"

#define MAX_DEV 8u
#define NCH 4u
#define REG_CONFIG1 0x20u
#define REG_CONFIG2 0x21u
#define REG_FLAGS 0x22u
#define REG_MANUF 0x7eu
#define CONFIG1_POR 0xf127u
#define FLAG_CVRF 0x0080u
#define FLAG_OVF 0x0040u

struct ina4230 {
    mm_u8 addr;
    char name[16];
    /* inputs */
    mm_i32 vbus_mv[NCH];
    mm_i32 vshunt_uv[NCH];
    /* registers */
    mm_u16 ch[NCH][8];
    mm_u16 config1;
    mm_u16 config2;
    mm_u16 flags;
    /* transfer */
    mm_u8 ptr;
    mm_u8 rw;
    mm_u8 addressed;
    mm_u32 nbytes;
    mm_u8 wbuf[2];
    mm_u64 n_rd;
    mm_u64 n_wr;
};

static struct {
    int enabled;
    FILE *log;
    mm_u32 bus;
    mm_u32 count;
    struct ina4230 dev[MAX_DEV];
} g = {.enabled = -1};

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return cycles / per_us;
}

static mm_i32 clamp16(mm_i64 v, mm_bool *sat)
{
    if (v > 32767) { *sat = MM_TRUE; return 32767; }
    if (v < -32768) { *sat = MM_TRUE; return -32768; }
    return (mm_i32)v;
}

static void por(struct ina4230 *d)
{
    memset(d->ch, 0, sizeof(d->ch));
    d->config1 = CONFIG1_POR;
    d->config2 = 0u;
    d->flags = 0u;
}

/* One conversion round over the active channels, for the quantities MODE
 * measures. */
static void convert(struct ina4230 *d)
{
    mm_u32 mode = d->config1 & 7u;
    mm_bool shunt = (mode & 1u) ? MM_TRUE : MM_FALSE;
    mm_bool bus = (mode & 2u) ? MM_TRUE : MM_FALSE;
    mm_bool sat = MM_FALSE;
    mm_u32 c;

    if ((mode & 3u) == 0u) return; /* shutdown */
    for (c = 0; c < NCH; c++) {
        mm_u16 *r = d->ch[c];
        mm_i32 cur;
        mm_i64 pwr;
        mm_bool dummy = MM_FALSE;
        if ((d->config1 & (1u << (12u + c))) == 0u) continue;
        if (shunt) {
            /* uV to LSBs: 2.5 uV, or 0.625 uV in the low range */
            mm_i64 lsb = (d->config2 & (1u << c)) ? (mm_i64)d->vshunt_uv[c] * 8 / 5
                                                  : (mm_i64)d->vshunt_uv[c] * 2 / 5;
            r[0] = (mm_u16)(mm_i16)clamp16(lsb, &dummy);
        }
        if (bus) {
            mm_i64 lsb = (mm_i64)d->vbus_mv[c] * 5 / 8; /* 1.6 mV */
            r[1] = (mm_u16)(mm_i16)clamp16(lsb < 0 ? 0 : lsb, &dummy);
        }
        cur = clamp16((mm_i64)(mm_i16)r[0] * (mm_i64)(r[5] & 0x7fffu) / 2048, &sat);
        r[2] = (mm_u16)(mm_i16)cur;
        pwr = (cur < 0 ? -(mm_i64)cur : (mm_i64)cur) * (mm_i64)(mm_i16)r[1] / 20000;
        if (pwr > 0xffff) { pwr = 0xffff; sat = MM_TRUE; }
        r[3] = (mm_u16)pwr;
    }
    d->flags = (mm_u16)((d->flags & ~FLAG_OVF) | FLAG_CVRF | (sat ? FLAG_OVF : 0u));
}

static mm_u16 reg_read(struct ina4230 *d, mm_u8 reg)
{
    mm_u32 mode = d->config1 & 7u;
    mm_u16 v;
    if (reg < NCH * 8u) {
        if ((mode & 4u) != 0u && (reg & 7u) <= 3u) convert(d); /* continuous */
        return d->ch[reg >> 3][reg & 7u];
    }
    switch (reg) {
    case REG_CONFIG1: return d->config1;
    case REG_CONFIG2: return d->config2;
    case REG_FLAGS:
        if ((mode & 4u) != 0u) convert(d);
        v = d->flags;
        d->flags &= (mm_u16)~FLAG_CVRF;
        return v;
    case REG_MANUF: return 0x5449u;
    default: return 0u;
    }
}

static void reg_write(struct ina4230 *d, mm_u8 reg, mm_u16 v)
{
    if (reg < NCH * 8u) {
        mm_u32 i = reg & 7u;
        if (i == 5u) d->ch[reg >> 3][5] = v & 0x7fffu;
        else if (i == 6u) d->ch[reg >> 3][6] = v;
        else if (i == 7u) d->ch[reg >> 3][7] = v & 0x001fu;
        return;
    }
    if (reg == REG_CONFIG1) {
        d->config1 = v;
        d->flags &= (mm_u16)~FLAG_CVRF;
        if ((v & 4u) == 0u) convert(d); /* a trigger */
    } else if (reg == REG_CONFIG2) {
        if (v & 0x8000u) { por(d); return; }
        d->config2 = v & 0x00ffu; /* ACC_RST self-clears, energy is 0 anyway */
    }
}

static struct ina4230 *find(mm_u8 addr7)
{
    mm_u32 i;
    for (i = 0; i < g.count; i++)
        if (g.dev[i].addr == addr7) return &g.dev[i];
    return 0;
}

static void load_env(void)
{
    const char *v = getenv("M33MU_INA4230");
    const char *p;
    const char *addrs = BOARD_ADDRS_RAIL_MONITORS;
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    g.bus = BOARD_BUS_MAIN;
    if ((p = getenv("M33MU_INA4230_BUS")) != 0 && p[0] != '\0') (void)mm_rp2350_i2c_bus_by_name(p, &g.bus);
    if ((p = getenv("M33MU_INA4230_ADDRS")) != 0 && p[0] != '\0') addrs = p;
    p = addrs;
    while (*p != '\0' && g.count < MAX_DEV) {
        char *end = 0;
        unsigned long a = strtoul(p, &end, 0);
        if (end == p) break;
        g.dev[g.count].addr = (mm_u8)(a & 0x7fu);
        por(&g.dev[g.count]);
        g.count++;
        p = end;
        while (*p == ',' || *p == ' ') p++;
    }
    p = getenv("M33MU_INA4230_LOG");
    if (p != 0 && p[0] != '\0' && strcmp(p, "-") != 0) g.log = fopen(p, "w");
    if (g.log == 0) g.log = stdout;
    fprintf(g.log, "# INA4230 behavioural model (emulated, not silicon): %lu devices; "
                   "t_us = emulated time since reset\n", (unsigned long)g.count);
    fflush(g.log);
    printf("[INA4230] model on: %s\n", addrs);
}

static mm_bool dev_start(void *ctx, mm_u64 t, mm_u8 addr7, mm_bool read)
{
    struct ina4230 *d = (struct ina4230 *)ctx;
    (void)t; (void)addr7;
    d->addressed = 1u;
    d->rw = read ? 1u : 0u;
    d->nbytes = 0u;
    return MM_TRUE;
}

static mm_bool dev_write(void *ctx, mm_u64 t, mm_u8 b)
{
    struct ina4230 *d = (struct ina4230 *)ctx;
    (void)t;
    if (d->nbytes == 0u) d->ptr = b;
    else if (d->nbytes <= 2u) d->wbuf[d->nbytes - 1u] = b;
    d->nbytes++;
    return MM_TRUE;
}

static mm_u8 dev_read(void *ctx, mm_u64 t)
{
    struct ina4230 *d = (struct ina4230 *)ctx;
    (void)t;
    /* the register is read on the first byte; the bytes after MSB, LSB repeat */
    if ((d->nbytes & 1u) == 0u) {
        mm_u16 v = reg_read(d, d->ptr);
        d->wbuf[0] = (mm_u8)(v >> 8);
        d->wbuf[1] = (mm_u8)v;
    }
    return d->wbuf[d->nbytes++ & 1u];
}

static void dev_stop(void *ctx, mm_u64 t, mm_bool restart)
{
    struct ina4230 *d = (struct ina4230 *)ctx;
    (void)restart;
    if (!d->addressed) return;
    d->addressed = 0u;
    if (d->rw) {
        if (d->nbytes == 0u) return;
        d->n_rd++;
        fprintf(g.log, "t_us=%-10llu 0x%02x RD reg=0x%02x val=0x%02x%02x\n", (unsigned long long)to_us(t),
                (unsigned)d->addr, (unsigned)d->ptr, (unsigned)d->wbuf[0], (unsigned)d->wbuf[1]);
    } else {
        if (d->nbytes < 3u) return; /* pointer only */
        d->n_wr++;
        reg_write(d, d->ptr, (mm_u16)(((mm_u16)d->wbuf[0] << 8) | d->wbuf[1]));
        fprintf(g.log, "t_us=%-10llu 0x%02x WR reg=0x%02x val=0x%02x%02x\n", (unsigned long long)to_us(t),
                (unsigned)d->addr, (unsigned)d->ptr, (unsigned)d->wbuf[0], (unsigned)d->wbuf[1]);
    }
    fflush(g.log);
}

static mm_bool dev_set(void *ctx, const char *name, const char *value, char *err, size_t err_len)
{
    struct ina4230 *d = (struct ina4230 *)ctx;
    char *end = 0;
    long v = strtol(value, &end, 0);
    unsigned c = 0;
    char what[8];
    if (end == value || *end != '\0') {
        snprintf(err, err_len, "INA4230: value must be a number");
        return MM_FALSE;
    }
    if (sscanf(name, "ch%u_%7s", &c, what) != 2 || c < 1u || c > NCH ||
        (strcmp(what, "vbus") != 0 && strcmp(what, "vshunt") != 0) ||
        (strcmp(what, "vbus") == 0 && v < 0)) {
        snprintf(err, err_len, "INA4230: inputs are ch<1..4>_vbus <mV>, ch<1..4>_vshunt <uV>");
        return MM_FALSE;
    }
    if (strcmp(what, "vbus") == 0) d->vbus_mv[c - 1u] = (mm_i32)v;
    else d->vshunt_uv[c - 1u] = (mm_i32)v;
    fprintf(g.log, "t_us=%-10llu 0x%02x SET   %s=%ld\n", (unsigned long long)to_us(mm_rp2350_now_cycles()),
            (unsigned)d->addr, name, v);
    fflush(g.log);
    return MM_TRUE;
}

static const struct mm_rp2350_i2c_dev_ops k_ops = {dev_start, dev_write, dev_read, 0, dev_stop, 0, dev_set};

void mm_rp2350_ina4230_attach(void)
{
    mm_u32 i;
    if (g.enabled < 0) load_env();
    if (!g.enabled) return;
    for (i = 0; i < g.count; i++) {
        struct ina4230 *d = &g.dev[i];
        if (find(d->addr) != d) continue; /* listed twice */
        snprintf(d->name, sizeof(d->name), "INA4230");
        (void)mm_rp2350_i2c_attach(g.bus, d->addr, d->name, &k_ops, d);
    }
}

void mm_rp2350_ina4230_stats(void)
{
    mm_u32 i;
    if (g.enabled <= 0) return;
    for (i = 0; i < g.count; i++)
        fprintf(stderr, "[INA4230] 0x%02x reads=%llu writes=%llu\n", (unsigned)g.dev[i].addr,
                (unsigned long long)g.dev[i].n_rd, (unsigned long long)g.dev[i].n_wr);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}

void mm_rp2350_ina4230_power_cycle(void)
{
    mm_u32 i;
    if (g.enabled <= 0) return;
    for (i = 0; i < g.count; i++) por(&g.dev[i]);
}
