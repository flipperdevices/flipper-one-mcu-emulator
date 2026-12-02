/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_INA219_H
#define M33MU_CPU_RP2350_INA219_H

#include "m33mu/types.h"

/*
 * An optional behavioural model of a TI INA219 as a device on the Flipper One
 * main bus (the PIO bit-banged bus, rp2350_i2c_dev.c), with plain register
 * files at more addresses.  Off unless M33MU_INA219 is set, see
 * rp2350_ina219.c for what is and is not modelled.
 */

/* MM_TRUE when M33MU_INA219 is set to something other than "" or "0". */
mm_bool mm_rp2350_ina219_enabled(void);

/* Attach the INA219 and the M33MU_INA219_EXTRA register files to the PIO bus. */
void mm_rp2350_ina219_attach(void);

/* Counters, printed in the exit report. */
void mm_rp2350_ina219_stats(void);

/* the board loses power and gets it back (rp2350_models.h) */
void mm_rp2350_ina219_power_cycle(void);

#endif /* M33MU_CPU_RP2350_INA219_H */
