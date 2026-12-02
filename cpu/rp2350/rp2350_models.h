/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_MODELS_H
#define M33MU_CPU_RP2350_MODELS_H

#include <stddef.h>
#include "m33mu/types.h"

/* A model of a part of the board around the MCU.  Each is one entry of the
 * table in rp2350_models.c; a model that its variable leaves off attaches
 * nothing and its hooks do nothing. */
struct mm_rp2350_model {
    const char *name;
    /* attach to the buses and pins it hangs on; once, in table order */
    void (*attach)(void);
    /* `monitor <monitor> [args]`: 1 done (out holds the reply), -1 error
     * (out holds it); args is what follows the name */
    const char *monitor;
    int (*monitor_fn)(const char *args, char *out, size_t out_len);
    /* counters at exit, to stdout (m33mu.log) */
    void (*stats)(void);
    /* the board loses power and gets it back (`monitor power-cycle`): the
     * part's registers go back to their power-on values; what a test set
     * from outside (a plugged charger, a finger) stays.  0 for a model that
     * follows other models' outputs (the Main Expander's rails) */
    void (*power_cycle)(void);
};

void mm_rp2350_models_attach(void);
void mm_rp2350_models_stats(void);
/* 0 when no model owns the command */
int mm_rp2350_models_monitor(const char *cmd, char *out, size_t out_len);
void mm_rp2350_models_power_cycle(void);

#endif
