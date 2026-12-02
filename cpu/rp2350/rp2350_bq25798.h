/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_BQ25798_H
#define M33MU_CPU_RP2350_BQ25798_H

#include "m33mu/types.h"

/* TI BQ25798 charger model on the Flipper One main bus; off unless
 * M33MU_BQ25798 is set.  See rp2350_bq25798.c. */
void mm_rp2350_bq25798_attach(void);
void mm_rp2350_bq25798_stats(void);

/* the board loses power and gets it back (rp2350_models.h) */
void mm_rp2350_bq25798_power_cycle(void);

#endif /* M33MU_CPU_RP2350_BQ25798_H */
