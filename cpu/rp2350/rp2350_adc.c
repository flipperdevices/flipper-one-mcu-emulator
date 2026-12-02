/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Inputs of the SAR ADC: what voltage a conversion sees on each channel.
 * A device model drives a channel with a callback (mm_rp2350_adc_source),
 * a test with a fixed value (`adc <ch> <mV>`).  The register block itself is
 * the stub in rp2350_extra.c: CS.READY always set, RESULT and FIFO give a
 * conversion of CS.AINSEL now.  Not modelled: the conversion time, the
 * FIFO filling by itself (START_MANY, round robin), DMA, interrupts, noise,
 * the input's source impedance.
 */
#include <stdio.h>
#include "rp2350/rp2350_adc.h"
#include "rp2350/rp2350_timers.h"

#define VREF_MV 3300u
#define TEMP_MV 706u /* 27 C: 0.706 V (RP2350 data sheet) */
#define NONE_CODE 0x7ffu /* a channel nothing drives reads mid-scale */

static struct {
    mm_rp2350_adc_fn fn[MM_RP2350_ADC_CHANNELS];
    void *ctx[MM_RP2350_ADC_CHANNELS];
    int fixed_mv[MM_RP2350_ADC_CHANNELS]; /* -1: none */
    mm_bool init;
} g;

static void init(void)
{
    mm_u32 i;
    if (g.init) return;
    for (i = 0; i < MM_RP2350_ADC_CHANNELS; ++i) g.fixed_mv[i] = -1;
    g.init = MM_TRUE;
}

void mm_rp2350_adc_source(mm_u32 ch, mm_rp2350_adc_fn fn, void *ctx)
{
    init();
    if (ch >= MM_RP2350_ADC_CHANNELS) return;
    g.fn[ch] = fn;
    g.ctx[ch] = ctx;
}

void mm_rp2350_adc_set_mv(mm_u32 ch, int mv)
{
    init();
    if (ch >= MM_RP2350_ADC_CHANNELS) return;
    g.fixed_mv[ch] = mv;
}

static mm_u32 channel_mv(mm_u32 ch, const char **src)
{
    init();
    if (g.fixed_mv[ch] >= 0) {
        *src = "set";
        return (mm_u32)g.fixed_mv[ch];
    }
    if (g.fn[ch] != 0) {
        *src = "model";
        return g.fn[ch](g.ctx[ch], mm_rp2350_now_cycles());
    }
    if (ch == 8u) {
        *src = "temp";
        return TEMP_MV;
    }
    *src = "none";
    return (NONE_CODE * VREF_MV) / 4096u;
}

mm_u32 mm_rp2350_adc_convert(mm_u32 ch)
{
    const char *src;
    mm_u32 mv;
    if (ch >= MM_RP2350_ADC_CHANNELS) return 0u;
    mv = channel_mv(ch, &src);
    if (src[0] == 'n') return NONE_CODE;
    if (mv >= VREF_MV) return 0xfffu;
    return (mv * 4096u) / VREF_MV;
}

void mm_rp2350_adc_state(char *out, size_t out_len)
{
    size_t pos = 0;
    mm_u32 ch;
    out[0] = '\0';
    for (ch = 0; ch < MM_RP2350_ADC_CHANNELS; ++ch) {
        const char *src;
        mm_u32 mv = channel_mv(ch, &src);
        int w = snprintf(out + pos, out_len - pos, "%u %u %s\n", (unsigned)ch, (unsigned)mv, src);
        if (w < 0 || (size_t)w >= out_len - pos) return;
        pos += (size_t)w;
    }
}
