/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_INA4230_H
#define M33MU_CPU_RP2350_INA4230_H

#include "m33mu/types.h"

/* TI INA4230 4-channel power monitor models on the Flipper One main bus; off
 * unless M33MU_INA4230 is set.  See rp2350_ina4230.c. */
void mm_rp2350_ina4230_attach(void);
void mm_rp2350_ina4230_stats(void);

/* the board loses power and gets it back (rp2350_models.h) */
void mm_rp2350_ina4230_power_cycle(void);

#endif /* M33MU_CPU_RP2350_INA4230_H */
