/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Behavioural model of a TI BQ28Z620 battery fuel gauge, as a device in the
 * I2C device table (the Flipper One main bus).  It answers the standard
 * commands with values made from a few inputs a test sets; it is NOT a model
 * of the gauge: no Impedance Track, no data flash, no ManufacturerAccess
 * subcommands (0x3E/0x40 read 0), no sealing, no time passing.
 *
 * Environment:
 *   M33MU_BQ28Z620=1          enable (default: off)
 *   M33MU_BQ28Z620_BUS=pio    i2c0, i2c1 or pio
 *   M33MU_BQ28Z620_ADDR=0x55  7-bit address
 *   M33MU_BQ28Z620_LOG=<file> command log ("-" or unset: stdout)
 *   M33MU_BQ28Z620_SOC=80     state of charge at the start, %
 * Inputs a test sets during a run (`monitor dev pio 0x55 set ...`):
 *   soc <%>  voltage <mV>  current <mA, + charging, - discharging>
 *   temp <C>  fcc <mAh>  cycles <n>  soh <%>
 *
 * Commands: a write of the command byte, then a read of bytes from there on,
 * little-endian 16-bit values (BQ28Z620 technical reference, standard
 * commands 0x00-0x3D):
 *   0x00 ControlStatus     0
 *   0x02 AtRate, 0x04 AtRateTimeToEmpty   0, 65535
 *   0x06 Temperature 0.1 K, 0x28 InternalTemperature (the same)
 *   0x08 Voltage mV        0x0C Current mA   0x14 AverageCurrent (the same)
 *   0x0A BatteryStatus     INIT, DSG while current <= 0, FC at 100 %, FD at 0 %
 *   0x10 RemainingCapacity FCC * SOC / 100      0x12 FullChargeCapacity
 *   0x16 AverageTimeToEmpty, 0x1C StandbyTimeToEmpty, 0x20 MaxLoadTimeToEmpty:
 *        minutes from the remaining capacity and that current, 65535 while
 *        charging
 *   0x18 AverageTimeToFull: minutes to FCC at the charge current, 65535 when
 *        not charging
 *   0x1A StandbyCurrent -10 mA  0x1E MaxLoadCurrent -1000 mA
 *   0x22 AveragePower, 10 mW units (as the firmware reads it)
 *   0x2A CycleCount  0x2C RelativeStateOfCharge %  0x2E StateOfHealth %
 *   0x30 ChargingVoltage 8400 mV  0x32 ChargingCurrent (2000 mA below 100 %)
 *   0x3C DesignCapacity 3100 mAh
 * Writes after the command byte are taken and ignored.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_bq28z620.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_timers.h"

#define NREG 0x80u

static struct {
    int enabled;
    FILE *log;
    mm_u32 bus;
    mm_u32 addr;
    /* inputs */
    mm_u32 soc;
    mm_u32 voltage_mv;
    mm_i32 current_ma;
    mm_i32 temp_c;
    mm_u32 fcc_mah;
    mm_u32 cycles;
    mm_u32 soh;
    /* the command space as the master reads it */
    mm_u8 r[NREG];
    /* transfer */
    mm_u8 ptr;
    mm_u8 cmd;
    mm_u8 rw;
    mm_u8 addressed;
    mm_u32 nbytes;
    mm_u64 n_rd;
} g = {.enabled = -1};

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return cycles / per_us;
}

static void put16(mm_u32 cmd, mm_u16 v)
{
    g.r[cmd] = (mm_u8)v;
    g.r[cmd + 1u] = (mm_u8)(v >> 8);
}

static mm_u16 minutes(mm_u32 mah, mm_i32 ma)
{
    mm_u32 m;
    if (ma <= 0) return 65535u;
    m = mah * 60u / (mm_u32)ma;
    return (mm_u16)(m > 65534u ? 65534u : m);
}

static void refresh(void)
{
    mm_u32 rem = g.fcc_mah * g.soc / 100u;
    mm_bool chg = (g.current_ma > 0) ? MM_TRUE : MM_FALSE;
    mm_u16 status = 0x0080u; /* INIT */
    mm_i32 pwr = (mm_i32)((mm_i64)g.current_ma * (mm_i64)g.voltage_mv / 1000 / 10);
    mm_u16 kelvin = (mm_u16)((g.temp_c * 10) + 2731);

    if (!chg) status |= 0x0040u;              /* DSG */
    if (g.soc >= 100u) status |= 0x0020u;     /* FC */
    if (g.soc == 0u) status |= 0x0010u;       /* FD */
    memset(g.r, 0, sizeof(g.r));
    put16(0x00, 0u);
    put16(0x02, 0u);
    put16(0x04, 65535u);
    put16(0x06, kelvin);
    put16(0x08, (mm_u16)g.voltage_mv);
    put16(0x0a, status);
    put16(0x0c, (mm_u16)(mm_i16)g.current_ma);
    put16(0x10, (mm_u16)rem);
    put16(0x12, (mm_u16)g.fcc_mah);
    put16(0x14, (mm_u16)(mm_i16)g.current_ma);
    put16(0x16, chg ? 65535u : minutes(rem, -g.current_ma));
    put16(0x18, chg ? minutes(g.fcc_mah - rem, g.current_ma) : 65535u);
    put16(0x1a, (mm_u16)(mm_i16)-10);
    put16(0x1c, minutes(rem, 10));
    put16(0x1e, (mm_u16)(mm_i16)-1000);
    put16(0x20, minutes(rem, 1000));
    put16(0x22, (mm_u16)(mm_i16)pwr);
    put16(0x28, kelvin);
    put16(0x2a, (mm_u16)g.cycles);
    put16(0x2c, (mm_u16)g.soc);
    put16(0x2e, (mm_u16)g.soh);
    put16(0x30, 8400u);
    put16(0x32, g.soc < 100u ? 2000u : 0u);
    put16(0x3c, 3100u);
}

static void load_env(void)
{
    const char *v = getenv("M33MU_BQ28Z620");
    const char *p;
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    g.bus = BOARD_BUS_MAIN;
    g.addr = BOARD_ADDR_GAUGE;
    g.soc = 80u;
    g.voltage_mv = 7600u;
    g.current_ma = -300;
    g.temp_c = 25;
    g.fcc_mah = 3000u;
    g.cycles = 10u;
    g.soh = 97u;
    if ((p = getenv("M33MU_BQ28Z620_BUS")) != 0 && p[0] != '\0') (void)mm_rp2350_i2c_bus_by_name(p, &g.bus);
    if ((p = getenv("M33MU_BQ28Z620_ADDR")) != 0 && p[0] != '\0') g.addr = (mm_u32)strtoul(p, 0, 0) & 0x7fu;
    if ((p = getenv("M33MU_BQ28Z620_SOC")) != 0 && p[0] != '\0') g.soc = (mm_u32)strtoul(p, 0, 0) % 101u;
    p = getenv("M33MU_BQ28Z620_LOG");
    if (p != 0 && p[0] != '\0' && strcmp(p, "-") != 0) g.log = fopen(p, "w");
    if (g.log == 0) g.log = stdout;
    refresh();
    fprintf(g.log, "# BQ28Z620 behavioural model (emulated, not silicon): addr=0x%02x soc=%lu%%; "
                   "t_us = emulated time since reset\n", (unsigned)g.addr, (unsigned long)g.soc);
    fflush(g.log);
    printf("[BQ28Z620] model on: addr=0x%02x soc=%lu%%\n", (unsigned)g.addr, (unsigned long)g.soc);
}

static mm_bool dev_start(void *ctx, mm_u64 t, mm_u8 addr7, mm_bool read)
{
    (void)ctx; (void)t; (void)addr7;
    g.addressed = 1u;
    g.rw = read ? 1u : 0u;
    g.nbytes = 0u;
    return MM_TRUE;
}

static mm_bool dev_write(void *ctx, mm_u64 t, mm_u8 b)
{
    (void)ctx; (void)t;
    if (g.nbytes++ == 0u) {
        g.ptr = b;
        g.cmd = b;
    }
    return MM_TRUE;
}

static mm_u8 dev_read(void *ctx, mm_u64 t)
{
    mm_u8 v;
    (void)ctx; (void)t;
    v = (g.ptr < NREG) ? g.r[g.ptr] : 0u;
    g.ptr++;
    g.nbytes++;
    return v;
}

static void dev_stop(void *ctx, mm_u64 t, mm_bool restart)
{
    (void)ctx; (void)restart;
    if (!g.addressed) return;
    g.addressed = 0u;
    if (g.rw && g.nbytes != 0u) {
        g.n_rd++;
        fprintf(g.log, "t_us=%-10llu RD    cmd=0x%02x bytes=%lu val=0x%04x\n", (unsigned long long)to_us(t),
                (unsigned)g.cmd, (unsigned long)g.nbytes,
                (unsigned)(g.cmd + 1u < NREG ? ((mm_u32)g.r[g.cmd] | ((mm_u32)g.r[g.cmd + 1u] << 8)) : 0u));
        fflush(g.log);
    }
}

static mm_bool dev_set(void *ctx, const char *name, const char *value, char *err, size_t err_len)
{
    char *end = 0;
    long v = strtol(value, &end, 0);
    (void)ctx;
    if (end == value || *end != '\0') {
        snprintf(err, err_len, "BQ28Z620: value must be a number");
        return MM_FALSE;
    }
    if (strcmp(name, "soc") == 0 && v >= 0 && v <= 100) g.soc = (mm_u32)v;
    else if (strcmp(name, "voltage") == 0 && v >= 0) g.voltage_mv = (mm_u32)v;
    else if (strcmp(name, "current") == 0) g.current_ma = (mm_i32)v;
    else if (strcmp(name, "temp") == 0) g.temp_c = (mm_i32)v;
    else if (strcmp(name, "fcc") == 0 && v > 0) g.fcc_mah = (mm_u32)v;
    else if (strcmp(name, "cycles") == 0 && v >= 0) g.cycles = (mm_u32)v;
    else if (strcmp(name, "soh") == 0 && v >= 0 && v <= 100) g.soh = (mm_u32)v;
    else {
        snprintf(err, err_len, "BQ28Z620: inputs are soc <0..100>, voltage <mV>, current <mA>, temp <C>, "
                               "fcc <mAh>, cycles <n>, soh <0..100>");
        return MM_FALSE;
    }
    fprintf(g.log, "t_us=%-10llu SET   %s=%ld\n", (unsigned long long)to_us(mm_rp2350_now_cycles()), name, v);
    fflush(g.log);
    refresh();
    return MM_TRUE;
}

static const struct mm_rp2350_i2c_dev_ops k_ops = {dev_start, dev_write, dev_read, 0, dev_stop, 0, dev_set};

void mm_rp2350_bq28z620_attach(void)
{
    if (g.enabled < 0) load_env();
    if (!g.enabled) return;
    if (!mm_rp2350_i2c_attach(g.bus, (mm_u8)g.addr, "BQ28Z620", &k_ops, 0)) g.enabled = 0;
}

void mm_rp2350_bq28z620_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[BQ28Z620] reads=%llu soc=%lu%%\n", (unsigned long long)g.n_rd, (unsigned long)g.soc);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}

void mm_rp2350_bq28z620_power_cycle(void)
{
    if (g.enabled <= 0) return;
    g.ptr = 0u;
    g.addressed = 0u;
    g.nbytes = 0u;
}
