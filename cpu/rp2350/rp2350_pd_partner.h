/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_PD_PARTNER_H
#define M33MU_CPU_RP2350_PD_PARTNER_H

#include <stddef.h>
#include <stdio.h>
#include "m33mu/types.h"
#include "rp2350/rp2350_pd.h"

/* The USB PD side of the partner on the far end of the cable; the Type-C
 * side is rp2350_typec.c, which drives these.  See rp2350_pd_partner.c. */

enum { MM_PD_ROLE_NONE = 0, MM_PD_ROLE_SRC = 1, MM_PD_ROLE_SNK = 2 };

/* Attached (and VBUS up, as a source) or not. */
void mm_pd_partner_role(mm_u64 t, int role);
/* One of our frames reached it. */
void mm_pd_partner_rx(mm_u64 t, const struct mm_pd_frame *f);
/* One of its frames has left the wire. */
void mm_pd_partner_sent(mm_u64 t, const struct mm_pd_frame *f);
/* The manual tester set VBUS itself: a Hard Reset's VBUS cycle stops. */
void mm_pd_partner_vbus_taken(mm_u64 t);
void mm_pd_partner_set_log(FILE *log);
/* One of our frames reached the cable plug (SOP', Cable_Reset), powered. */
void mm_pd_cable_rx(mm_u64 t, const struct mm_pd_frame *f);
/* The partner, as a source, supplies VCONN to the cable. */
mm_bool mm_pd_partner_vconn(void);
mm_bool mm_pd_partner_set(const char *name, const char *value, char *err, size_t err_len);

#endif /* M33MU_CPU_RP2350_PD_PARTNER_H */
