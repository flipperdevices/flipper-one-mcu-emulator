/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * I2C device table per bus and the pad-level front end of the PIO bus.
 * See rp2350_i2c_dev.h.
 *
 * PIO bus front end (pad level, so it works with a PIO bit-banged master):
 *   M33MU_PIO_I2C_SDA=22, M33MU_PIO_I2C_SCL=23   pads of the bus
 *   (M33MU_INA219_SDA / _SCL are read when these are not set)
 * START/STOP/repeated START detection, the address byte, ACK from the
 * addressed device for the address and for each byte written, read data
 * shifted out MSB first, the master's ACK/NAK after each byte read.  The
 * front end reacts on the step after an edge, which stands in for the SDA
 * hold time; no clock stretching, no bus time-out, no general call.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_ina219.h"
#include "rp2350/rp2350_pcal6416.h"
#include "rp2350/rp2350_bq25798.h"
#include "rp2350/rp2350_bq28z620.h"
#include "rp2350/rp2350_ina4230.h"
#include "rp2350/rp2350_drv2605l.h"
#include "rp2350/rp2350_fusb302.h"
#include "rp2350/rp2350_upports.h"
#include "rp2350/rp2350_iqs7211e.h"
#include "rp2350/rp2350_ws2812.h"
#include "rp2350/rp2350_pwm.h"
#include "rp2350/rp2350_jack.h"
#include "rp2350/rp2350_host.h"
#include "rp2350/rp2350_usbhost.h"
#include "rp2350/rp2350_timers.h"

#define DEVS_PER_BUS 16u

struct i2c_dev {
    mm_u8 addr;
    const char *name;
    const struct mm_rp2350_i2c_dev_ops *ops;
    void *ctx;
};

struct i2c_bus {
    struct i2c_dev dev[DEVS_PER_BUS];
    mm_u32 n;
    int cur;            /* device in the current transfer, -1: none */
    mm_u64 n_start;
    mm_u64 n_other;     /* addresses nobody answered */
};

static struct i2c_bus g_bus[MM_RP2350_I2C_BUSES] = {{.cur = -1}, {.cur = -1}, {.cur = -1}};
static const char *const k_bus_name[MM_RP2350_I2C_BUSES] = {"I2C0", "I2C1", "PIO bus"};

mm_bool mm_rp2350_i2c_attach(mm_u32 bus, mm_u8 addr7, const char *name,
                             const struct mm_rp2350_i2c_dev_ops *ops, void *ctx)
{
    struct i2c_bus *b;
    mm_u32 i;
    if (bus >= MM_RP2350_I2C_BUSES || ops == 0) return MM_FALSE;
    b = &g_bus[bus];
    for (i = 0; i < b->n; ++i) {
        if (b->dev[i].addr == (addr7 & 0x7fu)) {
            printf("[I2C] %s: 0x%02x is taken by %s, %s not attached\n", k_bus_name[bus],
                   (unsigned)addr7, b->dev[i].name, name);
            return MM_FALSE;
        }
    }
    if (b->n >= DEVS_PER_BUS) return MM_FALSE;
    b->dev[b->n].addr = (mm_u8)(addr7 & 0x7fu);
    b->dev[b->n].name = name;
    b->dev[b->n].ops = ops;
    b->dev[b->n].ctx = ctx;
    b->n++;
    return MM_TRUE;
}

mm_bool mm_rp2350_i2c_has_devices(mm_u32 bus)
{
    mm_rp2350_i2c_devices_init();
    return (bus < MM_RP2350_I2C_BUSES && g_bus[bus].n != 0u) ? MM_TRUE : MM_FALSE;
}

void mm_rp2350_i2c_devices_init(void)
{
    static mm_bool done = MM_FALSE;
    if (done) return;
    done = MM_TRUE;
    mm_rp2350_pcal6416_attach();
    mm_rp2350_ina219_attach();
    mm_rp2350_bq25798_attach();
    mm_rp2350_bq28z620_attach();
    mm_rp2350_ina4230_attach();
    mm_rp2350_drv2605l_attach();
    mm_rp2350_fusb302_attach();
    mm_rp2350_upports_attach();
    mm_rp2350_iqs7211e_attach();
    mm_rp2350_ws2812_attach(); /* not on a bus: its power is on the Control Expander */
    mm_rp2350_pwm_attach();    /* not on a bus either: the Power LED and the backlight */
    mm_rp2350_jack_attach();   /* the 3.5 mm jack: a GPIO and an ADC channel */
    mm_rp2350_host_attach();   /* the host CPU: after the expander and the jack */
    mm_rp2350_usbhost_attach_expander(); /* USB2.0_SEL */
}

static struct i2c_dev *cur_dev(mm_u32 bus)
{
    struct i2c_bus *b = &g_bus[bus];
    return (b->cur >= 0) ? &b->dev[b->cur] : 0;
}

void mm_rp2350_i2c_stop(mm_u32 bus, mm_u64 t)
{
    struct i2c_dev *d;
    if (bus >= MM_RP2350_I2C_BUSES) return;
    d = cur_dev(bus);
    if (d != 0 && d->ops->stop != 0) d->ops->stop(d->ctx, t, MM_FALSE);
    g_bus[bus].cur = -1;
}

mm_bool mm_rp2350_i2c_start(mm_u32 bus, mm_u64 t, mm_u8 addr7, mm_bool read)
{
    struct i2c_bus *b;
    struct i2c_dev *d;
    mm_u32 i;
    if (bus >= MM_RP2350_I2C_BUSES) return MM_FALSE;
    b = &g_bus[bus];
    d = cur_dev(bus);
    if (d != 0 && d->ops->stop != 0) d->ops->stop(d->ctx, t, MM_TRUE); /* repeated START */
    b->cur = -1;
    b->n_start++;
    for (i = 0; i < b->n; ++i) {
        if (b->dev[i].addr != (addr7 & 0x7fu)) continue;
        if (b->dev[i].ops->start(b->dev[i].ctx, t, (mm_u8)(addr7 & 0x7fu), read)) {
            b->cur = (int)i;
            return MM_TRUE;
        }
        return MM_FALSE;
    }
    b->n_other++;
    return MM_FALSE;
}

mm_bool mm_rp2350_i2c_write(mm_u32 bus, mm_u64 t, mm_u8 byte)
{
    struct i2c_dev *d;
    if (bus >= MM_RP2350_I2C_BUSES) return MM_FALSE;
    d = cur_dev(bus);
    if (d == 0 || d->ops->write == 0) return MM_FALSE;
    return d->ops->write(d->ctx, t, byte);
}

mm_u8 mm_rp2350_i2c_read(mm_u32 bus, mm_u64 t)
{
    struct i2c_dev *d;
    if (bus >= MM_RP2350_I2C_BUSES) return 0xffu;
    d = cur_dev(bus);
    if (d == 0 || d->ops->read == 0) return 0xffu;
    return d->ops->read(d->ctx, t);
}

void mm_rp2350_i2c_read_ack(mm_u32 bus, mm_u64 t, mm_bool ack)
{
    struct i2c_dev *d;
    if (bus >= MM_RP2350_I2C_BUSES) return;
    d = cur_dev(bus);
    if (d != 0 && d->ops->read_ack != 0) d->ops->read_ack(d->ctx, t, ack);
}

/* ------------------------------------------------------------------ */
/* PIO bus: the pad-level front end */

enum { ST_IDLE = 0, ST_ADDR, ST_ACK_ADDR, ST_RX, ST_ACK_RX, ST_TX, ST_TX_ACK, ST_DONE };

static struct {
    int ready;          /* 0: pins not read yet */
    mm_u32 sda_pin;
    mm_u32 scl_pin;
    mm_u8 st;
    mm_u8 scl_prev;
    mm_u8 sda_prev;
    mm_u8 sda_low;
    mm_u8 nbits;
    mm_u8 shift;
    mm_u8 rw;
    mm_u8 master_ack;
    mm_u8 txbyte;
} g_pads;

static mm_u32 env_pin(const char *name, const char *fallback, mm_u32 def)
{
    const char *v = getenv(name);
    if (v == 0 || v[0] == '\0') v = getenv(fallback);
    if (v == 0 || v[0] == '\0') return def;
    return (mm_u32)strtoul(v, 0, 0) % 48u;
}

static void pads_init(void)
{
    g_pads.sda_pin = env_pin("M33MU_PIO_I2C_SDA", "M33MU_INA219_SDA", 22u);
    g_pads.scl_pin = env_pin("M33MU_PIO_I2C_SCL", "M33MU_INA219_SCL", 23u);
    g_pads.scl_prev = 1u;
    g_pads.sda_prev = 1u;
    g_pads.ready = 1;
}

static void drive_bit(mm_u32 bit)
{
    g_pads.sda_low = bit ? 0u : 1u;
}

static void on_scl_rise(mm_u32 sda)
{
    switch (g_pads.st) {
    case ST_ADDR:
    case ST_RX:
        g_pads.shift = (mm_u8)((g_pads.shift << 1) | (sda & 1u));
        if (g_pads.nbits < 8u) g_pads.nbits++;
        break;
    case ST_TX_ACK:
        g_pads.master_ack = sda ? 0u : 1u;
        break;
    default:
        break;
    }
}

static void on_scl_fall(mm_u64 t)
{
    switch (g_pads.st) {
    case ST_ADDR:
        if (g_pads.nbits == 8u) {
            g_pads.rw = g_pads.shift & 1u;
            if (mm_rp2350_i2c_start(MM_RP2350_I2C_PIO, t, (mm_u8)(g_pads.shift >> 1), g_pads.rw ? MM_TRUE : MM_FALSE)) {
                g_pads.sda_low = 1u; /* ACK */
                g_pads.st = ST_ACK_ADDR;
            } else {
                g_pads.st = ST_DONE;
            }
        }
        break;
    case ST_ACK_ADDR:
        if (g_pads.rw) {
            g_pads.txbyte = mm_rp2350_i2c_read(MM_RP2350_I2C_PIO, t);
            drive_bit((g_pads.txbyte >> 7) & 1u);
            g_pads.nbits = 1u;
            g_pads.st = ST_TX;
        } else {
            g_pads.sda_low = 0u;
            g_pads.nbits = 0u;
            g_pads.shift = 0u;
            g_pads.st = ST_RX;
        }
        break;
    case ST_RX:
        if (g_pads.nbits == 8u) {
            if (mm_rp2350_i2c_write(MM_RP2350_I2C_PIO, t, g_pads.shift)) {
                g_pads.sda_low = 1u; /* ACK */
                g_pads.st = ST_ACK_RX;
            } else {
                g_pads.sda_low = 0u; /* NAK: the master ends the transfer */
                g_pads.st = ST_DONE;
            }
        }
        break;
    case ST_ACK_RX:
        g_pads.sda_low = 0u;
        g_pads.nbits = 0u;
        g_pads.shift = 0u;
        g_pads.st = ST_RX;
        break;
    case ST_TX:
        if (g_pads.nbits < 8u) {
            drive_bit((g_pads.txbyte >> (7u - g_pads.nbits)) & 1u);
            g_pads.nbits++;
        } else {
            g_pads.sda_low = 0u; /* release for the master's ACK/NAK */
            g_pads.master_ack = 0u;
            g_pads.st = ST_TX_ACK;
        }
        break;
    case ST_TX_ACK:
        mm_rp2350_i2c_read_ack(MM_RP2350_I2C_PIO, t, g_pads.master_ack ? MM_TRUE : MM_FALSE);
        if (g_pads.master_ack) {
            g_pads.txbyte = mm_rp2350_i2c_read(MM_RP2350_I2C_PIO, t);
            drive_bit((g_pads.txbyte >> 7) & 1u);
            g_pads.nbits = 1u;
            g_pads.st = ST_TX;
        } else {
            g_pads.st = ST_DONE; /* NAK: wait for STOP or a new START */
        }
        break;
    default:
        break;
    }
}

mm_u64 mm_rp2350_i2c_pio_pads(mm_u64 levels)
{
    mm_u8 scl;
    mm_u8 sda;
    mm_u64 t;

    if (!g_pads.ready) pads_init();
    t = mm_rp2350_now_cycles();
    scl = (mm_u8)((levels >> g_pads.scl_pin) & 1u);
    sda = (mm_u8)((levels >> g_pads.sda_pin) & 1u);
    if (scl != g_pads.scl_prev) {
        if (scl) on_scl_rise(sda);
        else on_scl_fall(t);
    } else if (scl && sda != g_pads.sda_prev) {
        g_pads.sda_low = 0u;
        if (!sda) { /* START or repeated START: the next address byte decides */
            g_pads.nbits = 0u;
            g_pads.shift = 0u;
            g_pads.st = ST_ADDR;
        } else {    /* STOP */
            mm_rp2350_i2c_stop(MM_RP2350_I2C_PIO, t);
            g_pads.st = ST_IDLE;
        }
    }
    g_pads.scl_prev = scl;
    g_pads.sda_prev = sda;
    return g_pads.sda_low ? (1ull << g_pads.sda_pin) : 0u;
}

mm_bool mm_rp2350_i2c_dev_pads(mm_u64 *high, mm_u64 *low)
{
    mm_bool any = MM_FALSE;
    mm_u32 i, k;
    mm_rp2350_i2c_devices_init();
    for (i = 0; i < MM_RP2350_I2C_BUSES; ++i) {
        for (k = 0; k < g_bus[i].n; ++k) {
            const struct i2c_dev *d = &g_bus[i].dev[k];
            if (d->ops->pads == 0) continue;
            d->ops->pads(d->ctx, high, low);
            any = MM_TRUE;
        }
    }
    return any;
}

mm_bool mm_rp2350_i2c_dev_get(mm_u32 bus, mm_u32 i, mm_u8 *addr7, const char **name)
{
    mm_rp2350_i2c_devices_init();
    if (bus >= MM_RP2350_I2C_BUSES || i >= g_bus[bus].n) return MM_FALSE;
    if (addr7 != 0) *addr7 = g_bus[bus].dev[i].addr;
    if (name != 0) *name = g_bus[bus].dev[i].name;
    return MM_TRUE;
}

mm_bool mm_rp2350_i2c_dev_set(mm_u32 bus, mm_u8 addr7, const char *name, const char *value,
                              char *err, size_t err_len)
{
    mm_u32 i;
    mm_rp2350_i2c_devices_init();
    if (bus >= MM_RP2350_I2C_BUSES) {
        snprintf(err, err_len, "no such bus");
        return MM_FALSE;
    }
    for (i = 0; i < g_bus[bus].n; ++i) {
        const struct i2c_dev *d = &g_bus[bus].dev[i];
        if (d->addr != (addr7 & 0x7fu)) continue;
        if (d->ops->set == 0) {
            snprintf(err, err_len, "%s has no inputs to set", d->name);
            return MM_FALSE;
        }
        return d->ops->set(d->ctx, name, value, err, err_len);
    }
    snprintf(err, err_len, "no device at 0x%02x on %s", (unsigned)addr7, k_bus_name[bus]);
    return MM_FALSE;
}

mm_bool mm_rp2350_i2c_bus_by_name(const char *name, mm_u32 *bus)
{
    if (strcmp(name, "i2c0") == 0) *bus = MM_RP2350_I2C_BUS0;
    else if (strcmp(name, "i2c1") == 0) *bus = MM_RP2350_I2C_BUS1;
    else if (strcmp(name, "pio") == 0) *bus = MM_RP2350_I2C_PIO;
    else return MM_FALSE;
    return MM_TRUE;
}

void mm_rp2350_i2c_dev_stats(void)
{
    mm_u32 i;
    for (i = 0; i < MM_RP2350_I2C_BUSES; ++i) {
        if (g_bus[i].n == 0u) continue;
        fprintf(stderr, "[I2C] %s devices: starts=%llu unanswered_addr=%llu\n", k_bus_name[i],
                (unsigned long long)g_bus[i].n_start, (unsigned long long)g_bus[i].n_other);
    }
}
