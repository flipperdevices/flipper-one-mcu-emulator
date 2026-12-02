/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_HOST_H
#define M33MU_CPU_RP2350_HOST_H

#include <stddef.h>
#include "m33mu/types.h"

/* The host CPU (RK3576 running Linux) as the MCU sees it: its power from the
 * Main Expander, the flipper-one-mcu driver on I2C1; off unless M33MU_HOST
 * is set.  See rp2350_host.c. */
void mm_rp2350_host_attach(void);
void mm_rp2350_host_stats(void);
/* `host <input> [<value>]` from the monitor; MM_FALSE with err set on a bad one. */
mm_bool mm_rp2350_host_set(const char *name, const char *value, char *err, size_t err_len);
/* `host` from the monitor: the state; MM_FALSE when off. */
mm_bool mm_rp2350_host_state(char *out, size_t out_len);
/* `host [<input> [<value>]]` from the monitor (rp2350_models.h) */
int mm_rp2350_host_monitor(const char *args, char *out, size_t out_len);

#endif /* M33MU_CPU_RP2350_HOST_H */
