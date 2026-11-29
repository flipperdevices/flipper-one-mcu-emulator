/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_UPPORTS_H
#define M33MU_CPU_RP2350_UPPORTS_H

#include "m33mu/types.h"

/* The Flipper One upper USB ports: the HD3SS3220 mux of the upper Type-C and
 * the power switches of both upper ports, on the VCC5V0_DEVICE rail; off
 * unless M33MU_HD3SS3220 is set.  See rp2350_upports.c. */
void mm_rp2350_upports_attach(void);
void mm_rp2350_upports_stats(void);

#endif /* M33MU_CPU_RP2350_UPPORTS_H */
