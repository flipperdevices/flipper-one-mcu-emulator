/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_PWM_H
#define M33MU_CPU_RP2350_PWM_H

#include <stddef.h>
#include "m33mu/types.h"

/* PWM outputs and what hangs on them on Flipper One (the Power LED, the
 * display backlight driver); off unless M33MU_PWM is set.  See
 * rp2350_pwm.c. */
void mm_rp2350_pwm_attach(void);
void mm_rp2350_pwm_stats(void);
/* a PWM register was written (rp2350_extra.c) */
void mm_rp2350_pwm_written(void);
/* SIO outputs, IO_BANK0 or PADS_BANK0 were written (rp2350_mmio.c) */
void mm_rp2350_pwm_gpio_written(void);
/* the PWM registers, kept by the register stub in rp2350_extra.c */
const mm_u32 *mm_rp2350_pwm_regs(void);
/* The `pwm` monitor command; MM_FALSE when off. */
mm_bool mm_rp2350_pwm_state(char *out, size_t out_len);
/* `pwm` from the monitor (rp2350_models.h) */
int mm_rp2350_pwm_monitor(const char *args, char *out, size_t out_len);

#endif /* M33MU_CPU_RP2350_PWM_H */
