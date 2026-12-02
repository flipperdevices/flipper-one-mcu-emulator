/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_IQS7211E_H
#define M33MU_CPU_RP2350_IQS7211E_H

#include "m33mu/types.h"

/* Azoteq IQS7211E trackpad controller model on the Flipper One control bus;
 * off unless M33MU_IQS7211E is set.  See rp2350_iqs7211e.c. */
void mm_rp2350_iqs7211e_attach(void);
void mm_rp2350_iqs7211e_stats(void);

/* the board loses power and gets it back (rp2350_models.h) */
void mm_rp2350_iqs7211e_power_cycle(void);

#endif /* M33MU_CPU_RP2350_IQS7211E_H */
