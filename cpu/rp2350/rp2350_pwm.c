/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * PWM outputs and the parts of the Flipper One board on them.
 *
 * The PWM block keeps its registers in the register stub (rp2350_extra.c);
 * this model reads them on every PWM register write and every change of the
 * GPIO setup (SIO outputs, IO_BANK0, PADS_BANK0) and works out what each pin
 * it watches does: PWM (frequency, share of the time high), high, low, or
 * released (not driven).  A pin is a PWM output when its function select is
 * PWM; its slice and channel are as in pico-sdk (GPIO0-31: (n >> 1) & 7,
 * GPIO32-47: 8 + ((n >> 1) & 3); even pins A, odd B).  Per slice: CSR EN,
 * PH_CORRECT, A_INV, B_INV; DIV INT.FRAC (INT 0 = 256); TOP; CC.  A channel
 * is high while the counter is below its level, so the share is
 * min(level, TOP + 1) / (TOP + 1), inverted by A_INV/B_INV; a disabled slice
 * holds the level its counter stopped at (CTR < level).  Not modelled: the
 * DIVMODE gated and edge modes (logged), the EN register alias, interrupts,
 * DMA requests, the counter running.
 *
 * On the board:
 *   Power LED (NH-B1010RGBT-HF, common anode on 3.3 V): red through an
 *   NMOS whose gate GPIO10 has a 27k pull-up, so red is on while the pin is
 *   high or released; green (GPIO24) and blue (GPIO35, also DFU) are on while
 *   their pin is low.  Brightness 0-255 is the share of the time a colour
 *   is on.
 *   Display backlight: an STI9287CA boost LED driver, EN/PWM on GPIO13
 *   (100k pull-down).  EN high for more than 200 us turns it on, low for the
 *   shutdown time (32 ms; not in the data sheet we have) turns it off.  Low
 *   pulses shorter than M33MU_PWM_BL_GLITCH_NS do not break the 200 us (an
 *   assumption: the firmware's "100 %" start is 255/257 and the real board's
 *   backlight does come on).  PWM
 *   on EN dims it while on: ILED = 250 mV / 13 ohm x the share high.  A PWM
 *   share under 0.5 % (the data sheet's minimum) is logged.  GPIO6 feeds a
 *   filtered PWM into FB (analog dimming); the model only says whether it is
 *   driven.
 *
 * Environment:
 *   M33MU_PWM=1                   enable (default: off)
 *   M33MU_PWM_LOG=<file>          log ("-" or unset: stdout)
 *   M33MU_PWM_LED=10,24,35        GPIO of the Power LED's red, green, blue
 *   M33MU_PWM_BL_EN=13            GPIO of the backlight driver's EN/PWM
 *   M33MU_PWM_BL_FB=6             GPIO of the backlight FB dimming input
 *   M33MU_PWM_BL_OFF_MS=32        EN low time that shuts the driver down
 *   M33MU_PWM_BL_GLITCH_NS=1000   EN low pulses this short count as high
 * Monitor: `pwm` prints the Power LED, the backlight and each watched pin.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_pwm.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_timers.h"

#define FUNCSEL_PWM 4u
#define FUNCSEL_SIO 5u
#define SLICE_STRIDE 0x14u
#define CSR_EN 0x1u
#define CSR_PH_CORRECT 0x2u
#define CSR_A_INV 0x4u
#define CSR_B_INV 0x8u
#define CSR_DIVMODE 0x30u
#define BL_ON_US 200u
#define BL_MAX_MA 19.23 /* 250 mV / 13 ohm */

enum mode { M_RELEASED, M_LOW, M_HIGH, M_PWM };
static const char *const k_mode[] = {"released", "low", "high", "pwm"};

enum { P_R, P_G, P_B, P_BL_EN, P_BL_FB, P_COUNT };
static const char *const k_pin_name[P_COUNT] = {"led_red", "led_green", "led_blue", "backlight_en", "backlight_fb"};

struct pin_state {
    enum mode mode;
    double hz;   /* M_PWM */
    double high; /* share of the time high, 0..1 */
    mm_bool odd_mode;
};

enum bl { BL_OFF, BL_ON };

static struct {
    int enabled;
    mm_bool decided;
    FILE *log;
    int pin[P_COUNT];
    struct pin_state st[P_COUNT];
    mm_bool have;
    mm_u32 off_ms;
    mm_u32 glitch_ns;
    /* backlight driver */
    enum bl bl;
    mm_u64 bl_since; /* the EN level the timers below wait on began here */
    struct mm_rp2350_ev ev_on;
    struct mm_rp2350_ev ev_off;
    mm_u8 led[3];
    double bl_ma;
    mm_u64 n_changes;
} g;

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    return per_us ? cycles / per_us : cycles;
}

static void logf_head(mm_u64 t, const char *what)
{
    fprintf(g.log, "t_us=%-10llu %-9s", (unsigned long long)to_us(t), what);
}

static void sio_drive(int pin, mm_bool *driven, mm_bool *high)
{
    mm_u64 out, oe, bit = 1ull << pin;
    mm_rp2350_sio_drive(&oe, &out);
    *driven = (oe & bit) != 0u ? MM_TRUE : MM_FALSE;
    *high = (out & bit) != 0u ? MM_TRUE : MM_FALSE;
}

static struct pin_state pin_state(int pin)
{
    struct pin_state s;
    mm_u32 fs;
    memset(&s, 0, sizeof(s));
    s.mode = M_RELEASED;
    if (pin < 0 || pin > 47) return s;
    fs = mm_rp2350_gpio_funcsel((mm_u32)pin);
    if (fs == FUNCSEL_SIO) {
        mm_bool driven, high;
        sio_drive(pin, &driven, &high);
        if (driven) {
            s.mode = high ? M_HIGH : M_LOW;
            s.high = high ? 1.0 : 0.0;
        }
        return s;
    }
    if (fs == FUNCSEL_PWM) {
        const mm_u32 *r = mm_rp2350_pwm_regs();
        mm_u32 slice = pin < 32 ? ((mm_u32)pin >> 1) & 7u : 8u + (((mm_u32)pin >> 1) & 3u);
        mm_bool b = (pin & 1) != 0;
        mm_u32 csr, div, ctr, cc, top, level, idiv, fdiv;
        mm_bool inv;
        if (r == 0) return s;
        csr = r[slice * SLICE_STRIDE / 4u + 0u];
        div = r[slice * SLICE_STRIDE / 4u + 1u];
        ctr = r[slice * SLICE_STRIDE / 4u + 2u] & 0xffffu;
        cc = r[slice * SLICE_STRIDE / 4u + 3u];
        top = r[slice * SLICE_STRIDE / 4u + 4u] & 0xffffu;
        level = b ? (cc >> 16) & 0xffffu : cc & 0xffffu;
        inv = (csr & (b ? CSR_B_INV : CSR_A_INV)) != 0u ? MM_TRUE : MM_FALSE;
        s.odd_mode = (csr & CSR_DIVMODE) != 0u ? MM_TRUE : MM_FALSE;
        if ((csr & CSR_EN) == 0u) {
            mm_bool high = (ctr < level) != inv;
            s.mode = high ? M_HIGH : M_LOW;
            s.high = high ? 1.0 : 0.0;
            return s;
        }
        s.high = (double)(level > top + 1u ? top + 1u : level) / (double)(top + 1u);
        if (inv) s.high = 1.0 - s.high;
        if (s.high <= 0.0) {
            s.mode = M_LOW;
            s.high = 0.0;
        } else if (s.high >= 1.0) {
            s.mode = M_HIGH;
            s.high = 1.0;
        } else {
            idiv = (div >> 4) & 0xffu;
            fdiv = div & 0xfu;
            s.mode = M_PWM;
            s.hz = (double)mm_rp2350_cpu_hz() / ((idiv == 0u ? 256.0 : (double)idiv) + fdiv / 16.0) /
                   (double)(top + 1u) / ((csr & CSR_PH_CORRECT) != 0u ? 2.0 : 1.0);
        }
        return s;
    }
    return s; /* another function, or none: not this model's business */
}

static mm_bool same(const struct pin_state *a, const struct pin_state *b)
{
    return a->mode == b->mode && a->high == b->high && a->hz == b->hz && a->odd_mode == b->odd_mode;
}

static void log_pin(mm_u64 t, int i)
{
    const struct pin_state *s = &g.st[i];
    logf_head(t, "PIN");
    fprintf(g.log, " gpio%d %s: %s", g.pin[i], k_pin_name[i], k_mode[s->mode]);
    if (s->mode == M_PWM) fprintf(g.log, " %.1f Hz, %.2f %% high", s->hz, s->high * 100.0);
    if (s->odd_mode) fprintf(g.log, " (DIVMODE not free-running: not modelled)");
    fprintf(g.log, "\n");
}

static double bl_duty(void)
{
    const struct pin_state *s = &g.st[P_BL_EN];
    return s->mode == M_RELEASED ? 0.0 : s->high; /* pull-down */
}

static void bl_eval(mm_u64 t)
{
    double ma = g.bl == BL_ON ? BL_MAX_MA * bl_duty() : 0.0;
    if (ma == g.bl_ma) return;
    g.bl_ma = ma;
    logf_head(t, "BACKLIGHT");
    if (g.bl == BL_OFF) fprintf(g.log, " off\n");
    else {
        fprintf(g.log, " on, %.2f mA", ma);
        if (g.st[P_BL_EN].mode == M_PWM && g.st[P_BL_EN].high < 0.005)
            fprintf(g.log, " (PWM %.2f %% < 0.5 %%, the data sheet's minimum)", g.st[P_BL_EN].high * 100.0);
        if (g.st[P_BL_FB].mode != M_RELEASED) fprintf(g.log, "; FB dimming input driven (%s)", k_mode[g.st[P_BL_FB].mode]);
        fprintf(g.log, "\n");
    }
}

static void on_bl_on(void *ctx, mm_u64 at)
{
    (void)ctx;
    if (g.bl == BL_ON) return;
    g.bl = BL_ON;
    logf_head(at, "BACKLIGHT");
    fprintf(g.log, " EN high for %u us (low pulses under %u ns ignored): driver on\n", BL_ON_US,
            (unsigned)g.glitch_ns);
    g.bl_ma = -1.0;
    bl_eval(at);
    fflush(g.log);
}

static void on_bl_off(void *ctx, mm_u64 at)
{
    (void)ctx;
    if (g.bl == BL_OFF) return;
    g.bl = BL_OFF;
    logf_head(at, "BACKLIGHT");
    fprintf(g.log, " EN low for %u ms: driver shut down\n", (unsigned)g.off_ms);
    g.bl_ma = -1.0;
    bl_eval(at);
    fflush(g.log);
}

/* the EN level changed at t: start what it leads to */
static void bl_en_changed(mm_u64 t)
{
    double d = bl_duty();
    const struct pin_state *s = &g.st[P_BL_EN];
    mm_bool glitchy = s->mode == M_PWM && s->hz > 0.0 && (1.0 - s->high) / s->hz * 1e9 < (double)g.glitch_ns;
    mm_rp2350_ev_cancel(&g.ev_on);
    mm_rp2350_ev_cancel(&g.ev_off);
    g.bl_since = t;
    if ((d >= 1.0 || glitchy) && g.bl == BL_OFF) mm_rp2350_ev_arm(&g.ev_on, t + mm_rp2350_us_to_cycles(BL_ON_US));
    if (d <= 0.0 && g.bl == BL_ON) mm_rp2350_ev_arm(&g.ev_off, t + mm_rp2350_us_to_cycles((mm_u64)g.off_ms * 1000u));
}

static mm_u8 led_level(int i)
{
    const struct pin_state *s = &g.st[i];
    double on;
    if (i == P_R) on = s->mode == M_RELEASED ? 1.0 : s->high; /* gate pull-up */
    else on = s->mode == M_RELEASED ? 0.0 : 1.0 - s->high;    /* cathode to the pin */
    return (mm_u8)(on * 255.0 + 0.5);
}

static void update(mm_u64 t)
{
    int i;
    mm_bool en_changed = MM_FALSE;
    mm_u8 led[3];
    for (i = 0; i < P_COUNT; ++i) {
        struct pin_state s = pin_state(g.pin[i]);
        if (g.have && same(&s, &g.st[i])) continue;
        g.st[i] = s;
        g.n_changes++;
        log_pin(t, i);
        if (i == P_BL_EN) en_changed = MM_TRUE;
    }
    if (!g.have) en_changed = MM_TRUE;
    for (i = 0; i < 3; ++i) led[i] = led_level(i);
    if (!g.have || memcmp(led, g.led, sizeof(led)) != 0) {
        memcpy(g.led, led, sizeof(led));
        logf_head(t, "POWER_LED");
        fprintf(g.log, " %02x%02x%02x\n", led[0], led[1], led[2]);
    }
    g.have = MM_TRUE;
    if (en_changed) bl_en_changed(t);
    bl_eval(t);
    fflush(g.log);
}

void mm_rp2350_pwm_written(void)
{
    if (g.enabled > 0) update(mm_rp2350_now_cycles());
}

void mm_rp2350_pwm_gpio_written(void)
{
    if (g.enabled > 0) update(mm_rp2350_now_cycles());
}

mm_bool mm_rp2350_pwm_state(char *out, size_t out_len)
{
    size_t pos;
    int i, w;
    if (g.enabled <= 0) return MM_FALSE;
    update(mm_rp2350_now_cycles());
    w = snprintf(out, out_len, "power_led %02x%02x%02x\nbacklight %s %.2f\n", g.led[0], g.led[1], g.led[2],
                 g.bl == BL_ON ? "on" : "off", g.bl == BL_ON ? BL_MAX_MA * bl_duty() : 0.0);
    if (w < 0 || (size_t)w >= out_len) return MM_TRUE;
    pos = (size_t)w;
    for (i = 0; i < P_COUNT; ++i) {
        const struct pin_state *s = &g.st[i];
        w = snprintf(out + pos, out_len - pos, "gpio%d %s %s %.1f %.4f\n", g.pin[i], k_pin_name[i], k_mode[s->mode],
                     s->hz, s->high);
        if (w < 0 || (size_t)w >= out_len - pos) return MM_TRUE;
        pos += (size_t)w;
    }
    return MM_TRUE;
}

void mm_rp2350_pwm_attach(void)
{
    const char *v;
    if (g.decided) return;
    g.decided = MM_TRUE;
    v = getenv("M33MU_PWM");
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    v = getenv("M33MU_PWM_LOG");
    if (v != 0 && v[0] != '\0' && strcmp(v, "-") != 0) g.log = fopen(v, "w");
    if (g.log == 0) g.log = stdout;
    g.pin[P_R] = BOARD_GPIO_LED_RED;
    g.pin[P_G] = BOARD_GPIO_LED_GREEN;
    g.pin[P_B] = BOARD_GPIO_LED_BLUE;
    g.pin[P_BL_EN] = BOARD_GPIO_DISPLAY_BACKLIGHT_EN;
    g.pin[P_BL_FB] = BOARD_GPIO_DISPLAY_BACKLIGHT_PWM;
    if ((v = getenv("M33MU_PWM_LED")) != 0 && v[0] != '\0') {
        char *end;
        int k;
        for (k = 0; k < 3; ++k) {
            g.pin[k] = (int)strtol(v, &end, 0);
            if (*end != ',') break;
            v = end + 1;
        }
    }
    if ((v = getenv("M33MU_PWM_BL_EN")) != 0 && v[0] != '\0') g.pin[P_BL_EN] = (int)strtol(v, 0, 0);
    if ((v = getenv("M33MU_PWM_BL_FB")) != 0 && v[0] != '\0') g.pin[P_BL_FB] = (int)strtol(v, 0, 0);
    g.off_ms = 32u;
    if ((v = getenv("M33MU_PWM_BL_OFF_MS")) != 0 && v[0] != '\0') g.off_ms = (mm_u32)strtoul(v, 0, 0);
    g.glitch_ns = 1000u;
    if ((v = getenv("M33MU_PWM_BL_GLITCH_NS")) != 0 && v[0] != '\0') g.glitch_ns = (mm_u32)strtoul(v, 0, 0);
    g.bl = BL_OFF;
    g.bl_ma = 0.0;
    mm_rp2350_ev_init(&g.ev_on, on_bl_on, 0);
    mm_rp2350_ev_init(&g.ev_off, on_bl_off, 0);
    fprintf(g.log, "# PWM outputs (emulated, not silicon): Power LED gpio%d/%d/%d, backlight STI9287CA EN gpio%d, "
                   "FB gpio%d; LED colour rrggbb; t_us = emulated time since reset\n",
            g.pin[P_R], g.pin[P_G], g.pin[P_B], g.pin[P_BL_EN], g.pin[P_BL_FB]);
    update(mm_rp2350_now_cycles());
    printf("[PWM] Power LED and backlight model on\n");
}

void mm_rp2350_pwm_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[PWM] pin_changes=%llu backlight=%s\n", (unsigned long long)g.n_changes,
            g.bl == BL_ON ? "on" : "off");
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}

int mm_rp2350_pwm_monitor(const char *args, char *out, size_t out_len)
{
    while (*args == ' ') args++;
    if (*args != '\0') {
        snprintf(out, out_len, "pwm: no arguments");
        return -1;
    }
    if (mm_rp2350_pwm_state(out, out_len)) return 1;
    snprintf(out, out_len, "pwm: the model is off (M33MU_PWM=1)");
    return -1;
}
