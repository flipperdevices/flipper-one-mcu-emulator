/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_ADC_H
#define M33MU_CPU_RP2350_ADC_H

#include <stddef.h>
#include "m33mu/types.h"

/* The SAR ADC inputs.  The register block stays in the stub of
 * rp2350_extra.c; a conversion asks this file for the input voltage.
 * Channels 0-7 are GPIO40-47 (RP2350B), 8 the temperature sensor. */
#define MM_RP2350_ADC_CHANNELS 9u

/* A device model's voltage on a channel at emulated time t, in mV. */
typedef mm_u32 (*mm_rp2350_adc_fn)(void *ctx, mm_u64 t);

/* Drive a channel from a model (fn 0: let it go). */
void mm_rp2350_adc_source(mm_u32 ch, mm_rp2350_adc_fn fn, void *ctx);
/* A fixed voltage from outside (the `adc` monitor command); mv < 0 lets it go. */
void mm_rp2350_adc_set_mv(mm_u32 ch, int mv);
/* A 12-bit conversion of a channel now: 3.3 V full scale; an input nothing
 * drives reads 0, the temperature sensor 27 C (0.706 V). */
mm_u32 mm_rp2350_adc_convert(mm_u32 ch);
/* The `adc` monitor command: each channel's voltage and source. */
void mm_rp2350_adc_state(char *out, size_t out_len);

#endif /* M33MU_CPU_RP2350_ADC_H */
