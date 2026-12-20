/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_TRACE_H
#define M33MU_CPU_RP2350_TRACE_H

#include "m33mu/types.h"
#include "rp2350/rp2350_pd.h"

/* The wire trace, M33MU_PD_TRACE=<file>: what a tester on the cable sees,
 * one JSON object a line, times in us. Its sources (the cable, the charger)
 * report here; an event repeating the last one of its kind is left out. */

/* opens the file M33MU_PD_TRACE names, once; VBUS goes in from then on */
void mm_trace_open(void);
/* a frame or reset signal on the CC wire: from "uut" or "partner", start
 * and end, the bytes as sent, whether the receiver's CRC matches and
 * whether the other side was on the wire too */
void mm_trace_frame(mm_u64 t0, mm_u64 t1, const char *from, const struct mm_pd_frame *f, mm_bool overlap);
/* the terminations of both ends on CC1, CC2 (names), our VCONN switches
 * (bit 0 CC1, bit 1 CC2) and whether the partner sources VCONN */
void mm_trace_cc(mm_u64 t, const char *const ours[2], const char *const theirs[2], int vconn, mm_bool partner_vconn);
/* the most the board may draw from VBUS (mA), as its charger is set, and
 * whether its ILIM pin limits it as well (EN_EXTILIM) */
void mm_trace_sink(mm_u64 t, mm_u32 ma, mm_bool ilim);
/* what the charger puts on VBUS itself (OTG), mV */
void mm_trace_otg(mm_u64 t, mm_u32 mv);
/* the charger's VBUS pull-down, on a change */
void mm_trace_pulldown(mm_u64 t, mm_bool on);
/* BIST Carrier Mode 2 starts or stops */
void mm_trace_bist(mm_u64 t, mm_bool on);

#endif /* M33MU_CPU_RP2350_TRACE_H */
