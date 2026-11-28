/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_I2C_DEV_H
#define M33MU_CPU_RP2350_I2C_DEV_H

#include "m33mu/types.h"

/*
 * I2C device models on the Flipper One buses, dispatched by address.
 *
 * Two kinds of master drive a bus: the DW_apb_i2c engine in rp2350_extra.c
 * (I2C0, I2C1) and a pad-level decoder for a PIO bit-banged bus
 * (rp2350_i2c_dev.c, the main bus on GPIO22/23).  Both turn what they see
 * into the byte-level events below; a device attached to a bus at an address
 * gets them when the master addresses it.  `t` is the time of the event in
 * system clock cycles (mm_rp2350_now_cycles() time base).
 */

enum {
    MM_RP2350_I2C_BUS0 = 0,  /* DW_apb_i2c I2C0 */
    MM_RP2350_I2C_BUS1 = 1,  /* DW_apb_i2c I2C1 */
    MM_RP2350_I2C_PIO = 2,   /* PIO bit-banged bus, decoded from the pads */
    MM_RP2350_I2C_BUSES = 3
};

struct mm_rp2350_i2c_dev_ops {
    /* START or repeated START with the device's address: MM_TRUE to ACK */
    mm_bool (*start)(void *ctx, mm_u64 t, mm_u8 addr7, mm_bool read);
    /* one byte from the master: MM_TRUE to ACK */
    mm_bool (*write)(void *ctx, mm_u64 t, mm_u8 byte);
    /* one byte to the master */
    mm_u8 (*read)(void *ctx, mm_u64 t);
    /* the master's ACK (MM_TRUE) or NAK after a byte read; may be 0 */
    void (*read_ack)(void *ctx, mm_u64 t, mm_bool ack);
    /* the transfer ends: STOP, or a repeated START (restart) */
    void (*stop)(void *ctx, mm_u64 t, mm_bool restart);
    /* pins the device presents to the MCU besides the bus (INT, ...), bit n =
     * GPIOn: *high pulled up unless the MCU drives the pin, *low pulled low;
     * also where a device samples its input pins (RESET); may be 0 */
    void (*pads)(void *ctx, mm_u64 *high, mm_u64 *low);
    /* a physical input set by a test (`monitor dev ... set <name> <value>`):
     * MM_TRUE when taken; otherwise err says why; may be 0 */
    mm_bool (*set)(void *ctx, const char *name, const char *value, char *err, size_t err_len);
};

/* Attach a device at addr7 on a bus; MM_FALSE when the address is taken. */
mm_bool mm_rp2350_i2c_attach(mm_u32 bus, mm_u8 addr7, const char *name,
                             const struct mm_rp2350_i2c_dev_ops *ops, void *ctx);

/* MM_TRUE when a device is attached to the bus. */
mm_bool mm_rp2350_i2c_has_devices(mm_u32 bus);

/* Attach the device models the environment turns on (once). */
void mm_rp2350_i2c_devices_init(void);

/* Master side, for the bus front ends. */
mm_bool mm_rp2350_i2c_start(mm_u32 bus, mm_u64 t, mm_u8 addr7, mm_bool read);
mm_bool mm_rp2350_i2c_write(mm_u32 bus, mm_u64 t, mm_u8 byte);
mm_u8 mm_rp2350_i2c_read(mm_u32 bus, mm_u64 t);
void mm_rp2350_i2c_read_ack(mm_u32 bus, mm_u64 t, mm_bool ack);
void mm_rp2350_i2c_stop(mm_u32 bus, mm_u64 t);

/*
 * PIO bus front end: called with the pad levels the PIO sees after each
 * state machine cycle; returns the pads the devices pull low (bit n =
 * GPIOn).  The devices react one step after an edge (their hold time).
 */
mm_u64 mm_rp2350_i2c_pio_pads(mm_u64 levels);

/* The pins of every attached device (ops.pads), OR-ed together; MM_FALSE when
 * no device has any. */
mm_bool mm_rp2350_i2c_dev_pads(mm_u64 *high, mm_u64 *low);

/* Device `i` of a bus: MM_FALSE past the last one. */
mm_bool mm_rp2350_i2c_dev_get(mm_u32 bus, mm_u32 i, mm_u8 *addr7, const char **name);

/* Set a physical input of the device at bus/addr7, see ops.set; err says why
 * when it returns MM_FALSE. */
mm_bool mm_rp2350_i2c_dev_set(mm_u32 bus, mm_u8 addr7, const char *name, const char *value,
                              char *err, size_t err_len);

/* Bus by name: "i2c0", "i2c1", "pio"; MM_FALSE when unknown. */
mm_bool mm_rp2350_i2c_bus_by_name(const char *name, mm_u32 *bus);

/* Counters, printed in the exit report. */
void mm_rp2350_i2c_dev_stats(void);

/* GDB monitor commands of the device models (rp2350_monitor.c). */
void mm_rp2350_monitor_register(void);

#endif /* M33MU_CPU_RP2350_I2C_DEV_H */
