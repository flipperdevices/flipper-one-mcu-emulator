/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_PADS_H
#define M33MU_CPU_RP2350_PADS_H

#include "m33mu/types.h"

/* The level of each GPIO line (bit n = GPIOn), from what the MCU drives on
 * it and what the board's parts do to it.  See rp2350_pads.c. */

/* How a part acts on its lines:
 *   OPEN_DRAIN  pulls low and wins over every other driver, the MCU's too;
 *               its highs are a pull-up, which any driver beats
 *   STRONG      drives low or high where the MCU does not drive */
enum mm_rp2350_pad_kind { MM_RP2350_PAD_OPEN_DRAIN, MM_RP2350_PAD_STRONG };

/* A part that sets its lines when they change.  Returns an id for _set. */
int mm_rp2350_pads_driver(const char *name, enum mm_rp2350_pad_kind kind);
/* the lines in mask: those in high high, the others low */
void mm_rp2350_pads_set(int id, mm_u64 mask, mm_u64 high);
/* the lines in mask let go */
void mm_rp2350_pads_release(int id, mm_u64 mask);
/* what a driver holds: lines it drives (valid) and high among them */
void mm_rp2350_pads_get(int id, mm_u64 *high, mm_u64 *valid);

/* A part whose lines depend on time: asked at every sample. */
typedef void (*mm_rp2350_pad_fn)(void *ctx, mm_u64 *high, mm_u64 *low);
void mm_rp2350_pads_source(const char *name, enum mm_rp2350_pad_kind kind, mm_rp2350_pad_fn fn, void *ctx);

/* The MCU's drive: the PIO block or SIO a line's function selects, IO_BANK0
 * overrides applied, pads with OD or ISO set left out. */
void mm_rp2350_pads_mcu(mm_u64 *oe, mm_u64 *out);

/* Line levels for the MCU's drive given (oe, out). */
mm_u64 mm_rp2350_pads_resolve(mm_u64 oe, mm_u64 out);
/* Line levels now. */
mm_u64 mm_rp2350_pads_levels(void);

/* A model that acts when lines in mask change level: fn gets the time, the
 * lines that changed and the levels of all watched lines.  The first call
 * after a model registers reports every watched line, changed or not.  A change only a
 * source makes (mm_rp2350_pads_source) is not reported. */
typedef void (*mm_rp2350_pad_watch_fn)(void *ctx, mm_u64 t, mm_u64 changed, mm_u64 level);
void mm_rp2350_pads_watch(mm_u64 mask, mm_rp2350_pad_watch_fn fn, void *ctx);
/* Something that moves line levels was written: the MCU's GPIO, pad or
 * PIO state.  Calls the watchers whose lines changed. */
void mm_rp2350_pads_changed(void);

#endif
