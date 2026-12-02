/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_FUSB302_H
#define M33MU_CPU_RP2350_FUSB302_H

#include "m33mu/types.h"

/* onsemi FUSB302B USB Type-C/PD port controller model on the Flipper One
 * main bus; off unless M33MU_FUSB302 is set.  See rp2350_fusb302.c. */
void mm_rp2350_fusb302_attach(void);
void mm_rp2350_fusb302_stats(void);

/* the board loses power and gets it back (rp2350_models.h) */
void mm_rp2350_fusb302_power_cycle(void);

#endif /* M33MU_CPU_RP2350_FUSB302_H */
