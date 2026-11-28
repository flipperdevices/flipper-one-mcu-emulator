/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_SCHED_H
#define M33MU_CPU_RP2350_SCHED_H

#include "m33mu/types.h"

/* Events of the device models in emulated time: a model arms an event for a
 * cycle count (mm_rp2350_now_cycles), and its callback runs once that time is
 * reached, also while the core sleeps (the sleep ends at the earliest armed
 * event).  The model owns the event structure; nothing is allocated. */
typedef void (*mm_rp2350_ev_fn)(void *ctx, mm_u64 at);

struct mm_rp2350_ev {
    mm_rp2350_ev_fn fn;
    void *ctx;
    mm_u64 at;
    mm_bool armed;
    mm_bool listed;
};

void mm_rp2350_ev_init(struct mm_rp2350_ev *ev, mm_rp2350_ev_fn fn, void *ctx);
/* (Re)arms ev for cycle `at`; an earlier arming is replaced. */
void mm_rp2350_ev_arm(struct mm_rp2350_ev *ev, mm_u64 at);
/* Arms ev `us` microseconds of emulated time after now. */
void mm_rp2350_ev_arm_us(struct mm_rp2350_ev *ev, mm_u64 us);
void mm_rp2350_ev_cancel(struct mm_rp2350_ev *ev);
mm_u64 mm_rp2350_us_to_cycles(mm_u64 us);

/* Runs the callbacks that are due (from mm_rp2350_extra_tick). */
void mm_rp2350_ev_run(void);
/* Cycles until the earliest armed event, (mm_u64)-1 with none. */
mm_u64 mm_rp2350_ev_next(void);

#endif /* M33MU_CPU_RP2350_SCHED_H */
