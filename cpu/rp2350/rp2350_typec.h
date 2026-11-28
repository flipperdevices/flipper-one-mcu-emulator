/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_TYPEC_H
#define M33MU_CPU_RP2350_TYPEC_H

#include <stddef.h>
#include <stdio.h>
#include "m33mu/types.h"

/* The USB-C cable and the device on its far end (the partner), independent
 * of the port controller model that sits on our side (rp2350_fusb302.c).
 * See rp2350_typec.c. */

/* A termination on one CC wire. */
enum mm_typec_term {
    MM_TYPEC_OPEN = 0,
    MM_TYPEC_RD,     /* 5.1 kOhm pull-down: a sink */
    MM_TYPEC_RA,     /* about 1 kOhm: a powered cable's VCONN pin */
    MM_TYPEC_RP_DEF, /* pull-up, default USB power (80 uA) */
    MM_TYPEC_RP_1A5, /* pull-up, 1.5 A (180 uA) */
    MM_TYPEC_RP_3A0  /* pull-up, 3.0 A (330 uA) */
};

/* Called by the port controller when what it presents changes. */
void mm_typec_local(mm_u64 t, enum mm_typec_term cc1, enum mm_typec_term cc2);
/* What the far end presents on our CC pin (1 or 2). */
enum mm_typec_term mm_typec_remote(int cc);
/* Voltage on our CC pin (1 or 2), mV, from both ends' terminations. */
mm_u32 mm_typec_cc_mv(int cc);

/* The port controller's callback for changes on the far end. */
typedef void (*mm_typec_fn)(void *ctx, mm_u64 t);
void mm_typec_listen(mm_typec_fn fn, void *ctx);

/* Log of the partner's actions; NULL: none. */
void mm_typec_set_log(FILE *log);

/* Partner and cable settings (`monitor dev pio 0x22 set ...` through the
 * port controller model): returns MM_FALSE with a message for an unknown
 * name or a bad value. */
mm_bool mm_typec_set(const char *name, const char *value, char *err, size_t err_len);

#endif /* M33MU_CPU_RP2350_TYPEC_H */
