/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_WS2812_H
#define M33MU_CPU_RP2350_WS2812_H

#include <stddef.h>
#include "m33mu/types.h"

/* WS2812-type RGB LED chains on PIO-driven pads (Flipper One status LEDs);
 * off unless M33MU_WS2812 is set.  See rp2350_ws2812.c. */
void mm_rp2350_ws2812_attach(void);
void mm_rp2350_ws2812_stats(void);
/* The `ws2812` monitor command: one line per chain; MM_FALSE when off. */
mm_bool mm_rp2350_ws2812_state(char *out, size_t out_len);
/* `ws2812` from the monitor (rp2350_models.h) */
int mm_rp2350_ws2812_monitor(const char *args, char *out, size_t out_len);

#endif /* M33MU_CPU_RP2350_WS2812_H */
