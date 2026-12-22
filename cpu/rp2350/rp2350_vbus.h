/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_VBUS_H
#define M33MU_CPU_RP2350_VBUS_H

#include "m33mu/types.h"

/* The VBUS net of the Flipper One USB-C port, shared by the device models:
 * the charger (rp2350_bq25798.c) sources it in OTG mode and discharges it,
 * the Type-C partner (rp2350_typec.c) or a test sources it from outside, the
 * charger and the port controller (rp2350_fusb302.c) see its level. */
enum mm_rp2350_vbus_src {
    MM_RP2350_VBUS_TEST = 0,    /* set by a test, the charger's `vbus` input */
    MM_RP2350_VBUS_PARTNER = 1, /* the Type-C partner */
    MM_RP2350_VBUS_OTG = 2,     /* our charger in OTG mode */
    MM_RP2350_VBUS_NSRC = 3
};

typedef void (*mm_rp2350_vbus_fn)(void *ctx, mm_u64 t, mm_u32 mv);

/* A source drives the net to mv (0: off).  The net follows the highest
 * source at once going up; going down it decays (rp2350_vbus.c). */
void mm_rp2350_vbus_set_source(enum mm_rp2350_vbus_src src, mm_u32 mv);
mm_u32 mm_rp2350_vbus_source(enum mm_rp2350_vbus_src src);
/* The charger's VBUS pull-down (6 kOhm). */
void mm_rp2350_vbus_set_pulldown(mm_bool on);
/* A weak source on the net, as a sink's leakage onto an open VBUS: mv open
 * (0: none) behind kohm, so the charger's pull-down divides it down. */
void mm_rp2350_vbus_set_leak(mm_u32 mv, mm_u32 kohm);
/* The level now, mV. */
mm_u32 mm_rp2350_vbus_mv(void);
/* Called with the new level whenever it changes. */
void mm_rp2350_vbus_listen(mm_rp2350_vbus_fn fn, void *ctx);

#endif /* M33MU_CPU_RP2350_VBUS_H */
