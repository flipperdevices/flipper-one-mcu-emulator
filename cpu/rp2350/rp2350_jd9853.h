/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_JD9853_H
#define M33MU_CPU_RP2350_JD9853_H

#include "m33mu/types.h"

/*
 * The tearing-effect (TE) output of the Flipper One JD9853 display panel: a
 * pulse at the panel's frame rate on one GPIO, timed by virtual time.  Off
 * unless M33MU_JD9853 is set, see rp2350_jd9853.c.
 */

/* MM_TRUE when M33MU_JD9853 is set to something other than "" or "0". */
mm_bool mm_rp2350_jd9853_enabled(void);

/* OR the TE level at the current virtual time into high or low (bit n =
 * GPIOn).  Nothing when the model is off. */
void mm_rp2350_jd9853_pads(mm_u64 *high, mm_u64 *low);

/* Cycles until the next TE edge, (mm_u64)-1 when the model is off. */
mm_u64 mm_rp2350_jd9853_next_event(void);

/* Rising edges since the previous call; lets the GPIO interrupt model
 * latch an edge it did not sample in between. */
mm_u64 mm_rp2350_jd9853_take_rises(void);

/* The GPIO the TE line is wired to, -1 when the model is off. */
int mm_rp2350_jd9853_te_pin(void);

/* A word the firmware put in the HSTX FIFO (frame capture, M33MU_JD9853_FRAME). */
void mm_rp2350_jd9853_hstx_word(mm_u32 word);

/* SIO GPIO outputs were written (chip select may have moved). */
void mm_rp2350_jd9853_sio_written(void);

/* Frames written to M33MU_JD9853_FRAME so far. */
mm_u64 mm_rp2350_jd9853_frames(void);

#endif
