/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Behavioural model of a TI DRV2605L haptic driver, as a device in the I2C
 * device table (on Flipper One: the control bus, I2C0, EN on GPIO7).  It keeps
 * the register file, plays the waveform sequencer in internal trigger mode
 * for a nominal time and runs auto-calibration and diagnostics with fixed
 * results.  Not modelled: the drive signal and the actuator, the effect
 * library's real effect lengths, RTP, audio-to-vibe, PWM/analog input, the
 * IN/TRIG pin (external trigger modes start nothing), OTP programming,
 * over-current and over-temperature.
 *
 * Environment:
 *   M33MU_DRV2605L=1          enable (default: off)
 *   M33MU_DRV2605L_BUS=i2c0   i2c0, i2c1 or pio
 *   M33MU_DRV2605L_ADDR=0x5a  7-bit address
 *   M33MU_DRV2605L_EN=7       GPIO that drives EN (-1: always enabled)
 *   M33MU_DRV2605L_LOG=<file> log of plays, calibrations and writes
 *                             ("-" or unset: stdout)
 * Inputs a test sets during a run (`monitor dev i2c0 0x5a set ...`):
 *   fail 0|1     auto-calibration and diagnostics end with DIAG_RESULT set
 *   vdd <mV>     supply the VBAT register reports (default 3300)
 *
 * Behaviour:
 *   - Registers 0x00-0x22 start at their datasheet reset values; STATUS
 *     DEVICE_ID is 7 (DRV2605L).  A write of MODE bit 7 (DEV_RESET) restores
 *     them and self-clears.  The register pointer auto-increments on reads and
 *     writes.
 *   - EN low (the pad not driven high) is shutdown: the device still ACKs, as
 *     the datasheet and TI's setup guide say, but writes are not stored and
 *     reads return 0xff; the registers keep their values; a playing effect or
 *     a calibration stops.  EN is looked at on every access to the device,
 *     so the end of an effect or a stop by EN low is logged at the next access
 *     (the end with the time it ended).
 *   - GO = 1 in MODE 0 (internal trigger) with STANDBY clear plays WAV_SEQ0..7
 *     up to the first 0: an effect slot takes 100 ms, a wait slot (bit 7 set)
 *     its value x 10 ms.  GO reads 1 until the sequence ends, then 0.  GO = 0
 *     stops it.
 *   - GO = 1 in MODE 7 (auto-calibration) reads 1 for the AUTO_CAL_TIME of
 *     CONTROL4 (250, 350, 600 or 1100 ms), then A_CAL_COMP = 0x06,
 *     A_CAL_BEMF = 0x8f, LRA_RESONANCE_PERIOD = 0x3a (about 175 Hz) and
 *     DIAG_RESULT from `fail`.  MODE 6 (diagnostics) takes 100 ms and sets
 *     only DIAG_RESULT.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_drv2605l.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_pads.h"
#include "rp2350/rp2350_timers.h"

#define NREG 0x23u
#define REG_STATUS 0x00u
#define REG_MODE 0x01u
#define REG_SEQ0 0x04u
#define REG_GO 0x0cu
#define REG_ACAL_COMP 0x18u
#define REG_ACAL_BEMF 0x19u
#define REG_CONTROL4 0x1eu
#define REG_VBAT 0x21u
#define REG_LRA_PERIOD 0x22u
#define STATUS_DIAG 0x08u

enum { IDLE = 0, PLAYING, CALIBRATING, DIAGNOSING };

static const mm_u8 k_por[NREG] = {
    0xe0, 0x40, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, /* 0x00 */
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x08 */
    0x00, 0x05, 0x19, 0xff, 0x19, 0xff, 0x3e, 0x8c, /* 0x10 */
    0x0c, 0x6c, 0x36, 0x93, 0xf5, 0xa0, 0x20, 0x80, /* 0x18 */
    0x33, 0x00, 0x00                                /* 0x20 */
};

static struct {
    int enabled;
    FILE *log;
    mm_u32 bus;
    mm_u32 addr;
    int en_pin;
    /* inputs */
    mm_u8 fail;
    mm_u32 vdd_mv;
    /* state */
    mm_u8 r[NREG];
    mm_u8 en;
    mm_u8 en_line; /* the EN line's level, from its watcher */
    int busy;
    mm_u64 busy_until;
    /* transfer */
    mm_u8 ptr;
    mm_u8 rw;
    mm_u8 addressed;
    mm_u32 nbytes;
    /* stats */
    mm_u64 n_play;
    mm_u64 n_cal;
    mm_u64 n_dropped;
} g = {.enabled = -1};

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return cycles / per_us;
}

static mm_u64 ms_to_cycles(mm_u32 ms)
{
    return (mm_u64)ms * (mm_rp2350_cpu_hz() / 1000ull);
}

static void por(void)
{
    memcpy(g.r, k_por, sizeof(g.r));
    g.r[REG_VBAT] = (mm_u8)(g.vdd_mv * 255u / 5600u > 255u ? 255u : g.vdd_mv * 255u / 5600u);
    g.busy = IDLE;
}

static mm_u8 en_high(void)
{
    return g.en_pin < 0 ? 1u : g.en_line;
}

static void finish(mm_u64 t, const char *why)
{
    const char *what = g.busy == PLAYING ? "PLAY" : g.busy == CALIBRATING ? "CAL" : "DIAG";
    if (g.busy == IDLE) return;
    if (g.busy == CALIBRATING && strcmp(why, "done") == 0) {
        g.r[REG_ACAL_COMP] = 0x06u;
        g.r[REG_ACAL_BEMF] = 0x8fu;
        g.r[REG_LRA_PERIOD] = 0x3au;
    }
    if (g.busy != PLAYING && strcmp(why, "done") == 0) {
        g.r[REG_STATUS] = (mm_u8)((g.r[REG_STATUS] & ~STATUS_DIAG) | (g.fail ? STATUS_DIAG : 0u));
        fprintf(g.log, "t_us=%-10llu %-5s %s, %s\n", (unsigned long long)to_us(t), what, why,
                g.fail ? "failed" : "ok");
    } else {
        fprintf(g.log, "t_us=%-10llu %-5s %s\n", (unsigned long long)to_us(t), what, why);
    }
    fflush(g.log);
    g.r[REG_GO] = 0u;
    g.busy = IDLE;
}

/* Brings the model to time t: EN, and the end of what GO started. */
static void advance(mm_u64 t)
{
    mm_u8 en = en_high();
    if (g.busy != IDLE && t >= g.busy_until) finish(g.busy_until, "done");
    if (en != g.en) {
        g.en = en;
        if (!en) finish(t, "stopped by EN low");
    }
}

/* EN changed: a stop by EN low ends what GO started then and there */
static void en_changed(void *ctx, mm_u64 t, mm_u64 changed, mm_u64 level)
{
    (void)ctx;
    (void)changed;
    g.en_line = (level & (1ull << g.en_pin)) != 0u ? 1u : 0u;
    advance(t);
}

static void go(mm_u64 t)
{
    mm_u32 mode = g.r[REG_MODE] & 7u;
    mm_u32 ms = 0u, i;
    char seq[64];
    size_t n = 0;

    if ((g.r[REG_MODE] & 0x40u) != 0u) {
        fprintf(g.log, "t_us=%-10llu GO    ignored in standby\n", (unsigned long long)to_us(t));
        g.r[REG_GO] = 0u;
        return;
    }
    if (mode == 0u) {
        seq[0] = '\0';
        for (i = 0; i < 8u && g.r[REG_SEQ0 + i] != 0u; i++) {
            mm_u8 s = g.r[REG_SEQ0 + i];
            ms += (s & 0x80u) ? (mm_u32)(s & 0x7fu) * 10u : 100u;
            n += (size_t)snprintf(seq + n, sizeof(seq) - n, "%s%s%u", i ? "," : "", (s & 0x80u) ? "w" : "",
                                  (unsigned)(s & 0x7fu));
            if (n >= sizeof(seq)) n = sizeof(seq) - 1u;
        }
        g.n_play++;
        g.busy = PLAYING;
        fprintf(g.log, "t_us=%-10llu PLAY  effect=%u seq=%s lib=%u ms=%lu\n", (unsigned long long)to_us(t),
                (unsigned)g.r[REG_SEQ0], seq, (unsigned)(g.r[0x03] & 7u), (unsigned long)ms);
    } else if (mode == 7u) {
        static const mm_u32 k_cal_ms[4] = {250u, 350u, 600u, 1100u};
        ms = k_cal_ms[(g.r[REG_CONTROL4] >> 4) & 3u];
        g.n_cal++;
        g.busy = CALIBRATING;
        fprintf(g.log, "t_us=%-10llu CAL   start, rated=0x%02x clamp=0x%02x feedback=0x%02x ms=%lu\n",
                (unsigned long long)to_us(t), (unsigned)g.r[0x16], (unsigned)g.r[0x17], (unsigned)g.r[0x1a],
                (unsigned long)ms);
    } else if (mode == 6u) {
        ms = 100u;
        g.busy = DIAGNOSING;
        fprintf(g.log, "t_us=%-10llu DIAG  start\n", (unsigned long long)to_us(t));
    } else {
        fprintf(g.log, "t_us=%-10llu GO    in mode %lu: not modelled, nothing starts\n",
                (unsigned long long)to_us(t), (unsigned long)mode);
        fflush(g.log);
        return;
    }
    fflush(g.log);
    g.busy_until = t + ms_to_cycles(ms);
    if (ms == 0u) finish(t, "done");
}

static void reg_write(mm_u64 t, mm_u8 reg, mm_u8 v)
{
    if (reg >= NREG || reg == REG_STATUS || reg == REG_VBAT || reg == REG_LRA_PERIOD) return;
    if (reg == REG_MODE && (v & 0x80u) != 0u) {
        finish(t, "stopped by reset");
        por();
        fprintf(g.log, "t_us=%-10llu RESET registers back to their reset values\n", (unsigned long long)to_us(t));
        fflush(g.log);
        return;
    }
    if (reg == REG_GO) {
        v &= 1u;
        if (v && !g.r[REG_GO]) {
            g.r[REG_GO] = 1u;
            go(t);
        } else if (!v && g.r[REG_GO]) {
            finish(t, "stopped by GO = 0");
        }
        return;
    }
    if (reg == REG_MODE && g.busy != IDLE && (v & 0x40u) != 0u) finish(t, "stopped by standby");
    g.r[reg] = v;
}

static void load_env(void)
{
    const char *v = getenv("M33MU_DRV2605L");
    const char *p;
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    g.bus = BOARD_BUS_CONTROL;
    g.addr = BOARD_ADDR_HAPTIC;
    g.en_pin = BOARD_GPIO_HAPTIC_EN;
    g.vdd_mv = 3300u;
    if ((p = getenv("M33MU_DRV2605L_BUS")) != 0 && p[0] != '\0') (void)mm_rp2350_i2c_bus_by_name(p, &g.bus);
    if ((p = getenv("M33MU_DRV2605L_ADDR")) != 0 && p[0] != '\0') g.addr = (mm_u32)strtoul(p, 0, 0) & 0x7fu;
    if ((p = getenv("M33MU_DRV2605L_EN")) != 0 && p[0] != '\0') g.en_pin = (int)strtol(p, 0, 0);
    if (g.en_pin > 47) g.en_pin = -1;
    p = getenv("M33MU_DRV2605L_LOG");
    if (p != 0 && p[0] != '\0' && strcmp(p, "-") != 0) g.log = fopen(p, "w");
    if (g.log == 0) g.log = stdout;
    por();
    fprintf(g.log, "# DRV2605L behavioural model (emulated, not silicon): bus=%s addr=0x%02x EN=GPIO%d; "
                   "t_us = emulated time since reset\n", g.bus == MM_RP2350_I2C_BUS0 ? "i2c0" :
                   g.bus == MM_RP2350_I2C_BUS1 ? "i2c1" : "pio", (unsigned)g.addr, g.en_pin);
    fflush(g.log);
    printf("[DRV2605L] model on: addr=0x%02x EN=GPIO%d\n", (unsigned)g.addr, g.en_pin);
    if (g.en_pin >= 0) mm_rp2350_pads_watch(1ull << g.en_pin, en_changed, 0);
}

static mm_bool dev_start(void *ctx, mm_u64 t, mm_u8 addr7, mm_bool read)
{
    (void)ctx; (void)addr7;
    advance(t);
    g.addressed = 1u;
    g.rw = read ? 1u : 0u;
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
    advance(t);
    if (!g.en) {
        g.n_dropped++;
    } else {
        fprintf(g.log, "t_us=%-10llu WR    reg=0x%02x val=0x%02x\n", (unsigned long long)to_us(t), (unsigned)g.ptr,
                (unsigned)b);
        fflush(g.log);
        reg_write(t, g.ptr, b);
    }
    g.ptr++;
    return MM_TRUE;
}

static mm_u8 dev_read(void *ctx, mm_u64 t)
{
    mm_u8 v;
    (void)ctx;
    advance(t);
    g.nbytes++;
    if (!g.en) v = 0xffu;
    else v = (g.ptr < NREG) ? g.r[g.ptr] : 0u;
    g.ptr++;
    return v;
}

static void dev_stop(void *ctx, mm_u64 t, mm_bool restart)
{
    (void)ctx; (void)t; (void)restart;
    g.addressed = 0u;
}

static mm_bool dev_set(void *ctx, const char *name, const char *value, char *err, size_t err_len)
{
    char *end = 0;
    long v = strtol(value, &end, 0);
    (void)ctx;
    advance(mm_rp2350_now_cycles()); /* what ended before this goes into the log first */
    if (end == value || *end != '\0') {
        snprintf(err, err_len, "DRV2605L: value must be a number");
        return MM_FALSE;
    }
    if (strcmp(name, "fail") == 0 && (v == 0 || v == 1)) {
        g.fail = (mm_u8)v;
    } else if (strcmp(name, "vdd") == 0 && v >= 0 && v <= 5600) {
        g.vdd_mv = (mm_u32)v;
        g.r[REG_VBAT] = (mm_u8)(g.vdd_mv * 255u / 5600u);
    } else {
        snprintf(err, err_len, "DRV2605L: inputs are fail <0|1>, vdd <mV, 0..5600>");
        return MM_FALSE;
    }
    fprintf(g.log, "t_us=%-10llu SET   %s=%ld\n", (unsigned long long)to_us(mm_rp2350_now_cycles()), name, v);
    fflush(g.log);
    return MM_TRUE;
}

static const struct mm_rp2350_i2c_dev_ops k_ops = {dev_start, dev_write, dev_read, 0, dev_stop, 0, dev_set};

void mm_rp2350_drv2605l_attach(void)
{
    if (g.enabled < 0) load_env();
    if (!g.enabled) return;
    if (!mm_rp2350_i2c_attach(g.bus, (mm_u8)g.addr, "DRV2605L", &k_ops, 0)) g.enabled = 0;
}

void mm_rp2350_drv2605l_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[DRV2605L] plays=%llu calibrations=%llu writes_dropped_en_low=%llu\n",
            (unsigned long long)g.n_play, (unsigned long long)g.n_cal, (unsigned long long)g.n_dropped);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}

void mm_rp2350_drv2605l_power_cycle(void)
{
    if (g.enabled <= 0) return;
    por();
}
