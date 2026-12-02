/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_JACK_H
#define M33MU_CPU_RP2350_JACK_H

#include <stddef.h>
#include "m33mu/types.h"

/* The 3.5 mm audio jack of Flipper One: plug detect and the headset key;
 * off unless M33MU_JACK is set.  See rp2350_jack.c. */
void mm_rp2350_jack_attach(void);
void mm_rp2350_jack_stats(void);
/* `jack <input> <value>` from the monitor; MM_FALSE with err set on a bad one. */
mm_bool mm_rp2350_jack_set(const char *name, const char *value, char *err, size_t err_len);
/* `jack` from the monitor: the state; MM_FALSE when off. */
mm_bool mm_rp2350_jack_state(char *out, size_t out_len);
/* `jack [<input> <value>]` from the monitor (rp2350_models.h) */
int mm_rp2350_jack_monitor(const char *args, char *out, size_t out_len);

#endif /* M33MU_CPU_RP2350_JACK_H */
