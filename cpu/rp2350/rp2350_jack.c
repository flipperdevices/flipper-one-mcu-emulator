/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * The 3.5 mm audio jack of Flipper One (J1, SJ-43504, CTIA: tip L, ring R,
 * ring G, sleeve M) as the MCU sees it.
 *
 * Plug detect, HP_DETECT_2350 on GPIO45: the jack's normally closed contact
 * ties it to the R line (R70 10k to GND) against R65 220k to VCC3V3_CONTROL,
 * so it is low (0.14 V) without a plug and high once a plug opens the
 * contact.  It works without the host.
 *
 * Headset key, HP_KEY_2350 on GPIO47 (ADC channel 7): HP_MIC, the sleeve,
 * gets MICBIAS of the NAU88C22 codec through R71 2.2k and reaches the pin
 * through R68 100k / C73 100 nF (tau 10 ms).  The codec belongs to the host
 * (I2C6, VCCA_3V3_S0): MICBIAS is a model input, 0 until a test sets it (the
 * host off, or Linux has not enabled it).  On HP_MIC:
 *   no plug              MICBIAS (nothing loads it)
 *   headphones (3 pole)  0 (the sleeve is their ground)
 *   headset              MICBIAS x R / (2.2k + R), R the microphone's DC
 *                        resistance, in parallel with a pressed key's
 *                        resistance (A 0, B 240, C 470, D 135 ohm)
 * Not modelled: the codec and its own detect input (HP_DETECT), audio,
 * contact bounce (a test toggles the plug itself), the ADC input current.
 *
 * Environment:
 *   M33MU_JACK=1               enable (default: off)
 *   M33MU_JACK_DETECT=45       GPIO of HP_DETECT_2350
 *   M33MU_JACK_KEY_CH=7        ADC channel of HP_KEY_2350
 *   M33MU_JACK_LOG=<file>      log ("-" or unset: stdout)
 * Inputs (`monitor jack <input> <value>`):
 *   plug none|headphones|headset
 *   key none|a|b|c|d
 *   micbias <mV>               the codec's MICBIAS (0: off)
 *   mic_ohm <ohm>              the headset microphone's DC resistance (2200)
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_jack.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_adc.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_timers.h"

#define R_BIAS 2200.0
#define TAU_US 10000.0 /* R68 100k x C73 100 nF */

enum plug { PLUG_NONE, PLUG_HEADPHONES, PLUG_HEADSET };
static const char *const k_plug[] = {"none", "headphones", "headset"};
static const char *const k_key[] = {"none", "a", "b", "c", "d"};
static const double k_key_ohm[] = {-1.0, 0.0, 240.0, 470.0, 135.0};

static struct {
    int enabled;
    mm_bool decided;
    FILE *log;
    int detect_pin;
    mm_u32 key_ch;
    enum plug plug;
    int key;
    double micbias_mv;
    double mic_ohm;
    /* the RC filter: v0 at t0 going to the target */
    double v0;
    mm_u64 t0;
    mm_u64 n_changes;
} g;

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    return per_us ? cycles / per_us : cycles;
}

static double hp_mic_mv(void)
{
    double r;
    switch (g.plug) {
    case PLUG_NONE: return g.micbias_mv;
    case PLUG_HEADPHONES: return 0.0;
    default: break;
    }
    r = g.mic_ohm;
    if (g.key > 0) {
        double k = k_key_ohm[g.key];
        r = (k <= 0.0) ? 0.0 : (r * k) / (r + k);
    }
    return g.micbias_mv * r / (R_BIAS + r);
}

static double pin_mv(mm_u64 t)
{
    double dt = (double)to_us(t - g.t0);
    double target = hp_mic_mv();
    return target + (g.v0 - target) * exp(-dt / TAU_US);
}

static mm_u32 key_source(void *ctx, mm_u64 t)
{
    double v;
    (void)ctx;
    v = pin_mv(t);
    return v <= 0.0 ? 0u : (mm_u32)(v + 0.5);
}

/* something changes at t: the filter starts from where it is now */
static void restart_filter(mm_u64 t)
{
    g.v0 = pin_mv(t);
    g.t0 = t;
}

static void apply_detect(void)
{
    if (g.detect_pin >= 0) mm_rp2350_gpio_set_external((mm_u32)g.detect_pin, g.plug != PLUG_NONE ? 1 : 0);
}

mm_bool mm_rp2350_jack_set(const char *name, const char *value, char *err, size_t err_len)
{
    mm_u64 t = mm_rp2350_now_cycles();
    int i;
    if (g.enabled <= 0) {
        snprintf(err, err_len, "jack: the model is off (M33MU_JACK=1)");
        return MM_FALSE;
    }
    restart_filter(t);
    if (strcmp(name, "plug") == 0) {
        for (i = 0; i < 3; ++i) {
            if (strcmp(value, k_plug[i]) == 0) break;
        }
        if (i == 3) {
            snprintf(err, err_len, "jack plug: none, headphones, headset");
            return MM_FALSE;
        }
        g.plug = (enum plug)i;
        if (g.plug != PLUG_HEADSET) g.key = 0;
        apply_detect();
    } else if (strcmp(name, "key") == 0) {
        for (i = 0; i < 5; ++i) {
            if (strcmp(value, k_key[i]) == 0) break;
        }
        if (i == 5) {
            snprintf(err, err_len, "jack key: none, a, b, c, d");
            return MM_FALSE;
        }
        g.key = i;
    } else if (strcmp(name, "micbias") == 0) {
        g.micbias_mv = strtod(value, 0);
    } else if (strcmp(name, "mic_ohm") == 0) {
        g.mic_ohm = strtod(value, 0);
    } else {
        snprintf(err, err_len, "jack: inputs are plug, key, micbias, mic_ohm");
        return MM_FALSE;
    }
    g.n_changes++;
    fprintf(g.log, "t_us=%-10llu SET    %s=%s: detect %s, HP_MIC %.0f mV\n", (unsigned long long)to_us(t), name,
            value, g.plug != PLUG_NONE ? "high" : "low", hp_mic_mv());
    fflush(g.log);
    return MM_TRUE;
}

mm_bool mm_rp2350_jack_state(char *out, size_t out_len)
{
    if (g.enabled <= 0) return MM_FALSE;
    snprintf(out, out_len, "plug %s\nkey %s\nmicbias %.0f\nmic_ohm %.0f\nhp_mic_mv %.0f\nkey_pin_mv %.0f\n",
             k_plug[g.plug], k_key[g.key], g.micbias_mv, g.mic_ohm, hp_mic_mv(),
             pin_mv(mm_rp2350_now_cycles()));
    return MM_TRUE;
}

void mm_rp2350_jack_attach(void)
{
    const char *v;
    if (g.decided) return;
    g.decided = MM_TRUE;
    v = getenv("M33MU_JACK");
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    v = getenv("M33MU_JACK_LOG");
    if (v != 0 && v[0] != '\0' && strcmp(v, "-") != 0) g.log = fopen(v, "w");
    if (g.log == 0) g.log = stdout;
    g.detect_pin = BOARD_GPIO_HP_DETECT;
    if ((v = getenv("M33MU_JACK_DETECT")) != 0 && v[0] != '\0') g.detect_pin = (int)strtol(v, 0, 0);
    g.key_ch = 7u;
    if ((v = getenv("M33MU_JACK_KEY_CH")) != 0 && v[0] != '\0') g.key_ch = (mm_u32)strtoul(v, 0, 0);
    g.mic_ohm = 2200.0;
    g.plug = PLUG_NONE;
    apply_detect();
    mm_rp2350_adc_source(g.key_ch, key_source, 0);
    fprintf(g.log, "# 3.5 mm jack (emulated, not silicon): detect GPIO%d, key ADC%u; t_us = emulated time since reset\n",
            g.detect_pin, (unsigned)g.key_ch);
    fflush(g.log);
    printf("[JACK] 3.5 mm jack model on\n");
}

void mm_rp2350_jack_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[JACK] changes=%llu plug=%s\n", (unsigned long long)g.n_changes, k_plug[g.plug]);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}

int mm_rp2350_jack_monitor(const char *args, char *out, size_t out_len)
{
    char name[16], value[32];
    while (*args == ' ') args++;
    if (*args == '\0') {
        if (mm_rp2350_jack_state(out, out_len)) return 1;
        snprintf(out, out_len, "jack: the model is off (M33MU_JACK=1)");
        return -1;
    }
    if (sscanf(args, "%15s %31s", name, value) != 2) {
        snprintf(out, out_len, "jack [plug|key|micbias|mic_ohm <value>]");
        return -1;
    }
    if (!mm_rp2350_jack_set(name, value, out, out_len)) return -1;
    out[0] = '\0';
    return 1;
}
