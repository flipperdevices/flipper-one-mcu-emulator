/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_PCAL6416_H
#define M33MU_CPU_RP2350_PCAL6416_H

#include "m33mu/types.h"

/*
 * Behavioural models of the NXP PCAL6416A 16-bit I/O expanders of the Flipper
 * One (Control Expander on I2C0, Main Expander on the PIO bus), as devices in
 * the I2C device table.  Off unless M33MU_PCAL6416 / M33MU_PCAL6416_MAIN is
 * set, see rp2350_pcal6416.c for what is and is not modelled.
 */

/* Attach the expanders the environment turns on to their buses. */
void mm_rp2350_pcal6416_attach(void);

/*
 * Set the level the outside world drives on port pins (bit 8 + n = P1_n):
 * pins in mask take their bit from level.  MM_FALSE when no expander is at
 * that bus and address.  INT follows at once (latched pins keep the change).
 */
mm_bool mm_rp2350_pcal6416_set_inputs(mm_u32 bus, mm_u8 addr7, mm_u16 mask, mm_u16 level);

/*
 * Other models that follow the expander's outputs: fn gets the pins driven
 * high (bit 8 + n = P1_n) whenever that changes, by a write or a reset.
 * Pins not driven count as low: the Flipper One pulls its enable lines down.
 */
typedef void (*mm_rp2350_pcal6416_fn)(void *ctx, mm_u64 t, mm_u16 high);
mm_bool mm_rp2350_pcal6416_listen(mm_u32 bus, mm_u8 addr7, mm_rp2350_pcal6416_fn fn, void *ctx);
mm_u16 mm_rp2350_pcal6416_driven_high(mm_u32 bus, mm_u8 addr7);

/* Counters, printed in the exit report. */
void mm_rp2350_pcal6416_stats(void);

/* the board loses power and gets it back (rp2350_models.h) */
void mm_rp2350_pcal6416_power_cycle(void);

#endif /* M33MU_CPU_RP2350_PCAL6416_H */
