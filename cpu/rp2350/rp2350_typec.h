/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_TYPEC_H
#define M33MU_CPU_RP2350_TYPEC_H

#include <stddef.h>
#include <stdio.h>
#include "m33mu/types.h"
#include "rp2350/rp2350_pd.h"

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
/* Our VCONN switches: bit 0 on CC1, bit 1 on CC2. */
void mm_typec_local_vconn(mm_u64 t, int mask);
/* The e-marker of the cable has VCONN (ours, or the partner's as a source). */
mm_bool mm_typec_cable_powered(void);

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
/* Plug a USB host (a PC: a source with data on the USB 2.0 pins) or pull
 * it out; `set partner` puts in a partner without data. */
void mm_typec_plug_host(mm_u64 t, mm_bool on);
/* The partner is a USB host, so USB 2.0 has a host at the far end. */
mm_bool mm_typec_partner_host(void);
/* the board lost power and got it back: the partner starts afresh */
void mm_typec_power_cycle(mm_u64 t);

/* PD frames on the CC wire (half duplex, timed: mm_pd_frame_us).
 * The port controller registers for the partner's frames: start is MM_TRUE
 * when one begins on the wire, MM_FALSE when it has ended (f->crc_ok is
 * MM_FALSE when it was talked over). */
typedef void (*mm_typec_pd_fn)(void *ctx, mm_u64 t, const struct mm_pd_frame *f, mm_bool start);
void mm_typec_pd_chip(mm_typec_pd_fn fn, void *ctx);
/* Our frame on our CC pin cc (1 or 2) from t; returns when it ends. */
mm_u64 mm_typec_pd_chip_send(mm_u64 t, int cc, const struct mm_pd_frame *f);
/* A frame of the partner's is on the wire at t. */
mm_bool mm_typec_pd_busy(mm_u64 t);
/* One of ours is. */
mm_bool mm_typec_pd_chip_busy(mm_u64 t);
/* Ours, on the wire now, is garbage (the chip's FIFO was written meanwhile). */
void mm_typec_pd_chip_corrupt(void);
/* Our pin (1 or 2) the partner's CC is on; 0 with nothing plugged. */
int mm_typec_pd_partner_cc(void);
/* The partner's side: queue a frame; drop the queued ones. */
void mm_typec_pd_partner_send(mm_u64 t, const struct mm_pd_frame *f);
void mm_typec_pd_partner_flush(mm_bool keep_goodcrc);
/* The PD partner during a PR_Swap: no detach while on; it turns into a
 * source (Rp, VBUS its own) or a sink (Rd) without detaching. */
void mm_typec_hold(mm_u64 t, mm_bool on);
void mm_typec_partner_become(mm_u64 t, int role);
/* The PD partner's VCONN changed (a VCONN_Swap, a Hard Reset). */
void mm_typec_partner_vconn(mm_u64 t);
/* the most the board may draw from VBUS now (mA), as its charger is set, and
 * whether its ILIM pin limits it as well (EN_EXTILIM): an event in the trace
 * when it changes */
void mm_typec_trace_sink(mm_u64 t, mm_u32 ma, mm_bool ilim);
/* the trace's otg event: what the charger puts on VBUS itself, mV */
void mm_typec_trace_otg(mm_u64 t, mm_u32 mv);
/* the chip's BIST Carrier Mode 2 starts or stops: an event in the trace */
void mm_typec_bist_carrier(mm_u64 t, mm_bool on);

#endif /* M33MU_CPU_RP2350_TYPEC_H */
