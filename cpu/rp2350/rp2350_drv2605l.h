/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_DRV2605L_H
#define M33MU_CPU_RP2350_DRV2605L_H

#include "m33mu/types.h"

/* TI DRV2605L haptic driver model on the Flipper One control bus; off unless
 * M33MU_DRV2605L is set.  See rp2350_drv2605l.c. */
void mm_rp2350_drv2605l_attach(void);
void mm_rp2350_drv2605l_stats(void);

/* the board loses power and gets it back (rp2350_models.h) */
void mm_rp2350_drv2605l_power_cycle(void);

#endif /* M33MU_CPU_RP2350_DRV2605L_H */
