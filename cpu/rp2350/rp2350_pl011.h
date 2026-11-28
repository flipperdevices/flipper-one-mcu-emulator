/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_PL011_H
#define M33MU_CPU_RP2350_PL011_H

#include "m33mu/types.h"

void mm_rp2350_pl011_tick(mm_u64 cycles);
/* Cycles until the UARTs next move a character, (mm_u64)-1 when they are
 * idle (an RX line with nothing from the host counts as idle). */
mm_u64 mm_rp2350_pl011_next_event(void);
void mm_rp2350_pl011_stats(void);
void mm_rp2350_exit_report(void);

#endif
