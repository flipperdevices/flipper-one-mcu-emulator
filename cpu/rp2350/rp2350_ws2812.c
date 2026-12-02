/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Behavioural model of chains of WS2812-type RGB LEDs (on Flipper One: the
 * status LEDs, TZ-H1010-RGB or XL-1010RGBC-WS2812B, three chains on GPIO29,
 * 30 and 31).  It decodes the waveform a PIO state machine drives on the
 * pads: every edge comes with the emulated time of its system clock cycle
 * (mm_rp2350_pio_watch), a bit is 1 when the line is still high at the
 * strobe point after the rising edge, 24 bits per LED, G R B, most
 * significant bit first; the first 24 bits stay in the first LED, the next
 * go on to the second, and so on; bits past the last LED leave the chain.
 * A low level of at least the reset time latches what each LED got.
 *
 * Power: a chain works only while the LED boost converter is on (GPIO11,
 * LED_POWER_EN) and its load switch (MT9700, Control Expander P1_7, P1_6,
 * P1_5 for chains 1, 2, 3) is on.  Without power the LEDs are dark and
 * forget their colour; bits sent then are lost.
 *
 * Timing is checked against the XL-1010RGBC-WS2812B table (the TZ-H1010 data
 * sheet has none): T0H >= 0.3 us, T1H >= 0.9 us, T0L >= 0.9 us, T1L >=
 * 0.3 us, a bit >= 1.2 us, a low inside a frame < 20 us.  What breaks it is
 * logged once per frame; the data is decoded at the strobe point anyway.
 * Not modelled: brightness PWM of the LEDs, the supply ramp after power on,
 * the 3 V a disabled boost may pass through (below the 3.5 V minimum of
 * both parts), parasitic supply through DIN.
 *
 * Environment:
 *   M33MU_WS2812=1               enable (default: off)
 *   M33MU_WS2812_PINS=29,30,31   GPIO of DIN of each chain
 *   M33MU_WS2812_LEDS=4,6,6      LEDs in each chain
 *   M33MU_WS2812_PWR=11          GPIO of the boost enable (-1: always on)
 *   M33MU_WS2812_EXP_BITS=15,14,13  Control Expander outputs of the chains'
 *                                load switches (-1: always on)
 *   M33MU_WS2812_STROBE_NS=600   sampling point after the rising edge
 *   M33MU_WS2812_RESET_US=80     low time that latches
 *   M33MU_WS2812_LOG=<file>      log ("-" or unset: stdout)
 * Monitor: `ws2812` prints each chain: its number, GPIO, power and the colour
 * of every LED as rrggbb.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_ws2812.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_pads.h"
#include "rp2350/rp2350_pcal6416.h"
#include "rp2350/rp2350_pio.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_timers.h"

#define MAX_CHAINS 4
#define MAX_LEDS 32

enum { V_T0H, V_T1H, V_T0L, V_T1L, V_BIT, V_GAP, V_KINDS };
static const char *const k_vname[V_KINDS] = {"T0H", "T1H", "T0L", "T1L", "bit", "low"};
/* limits in ns: minimums except V_GAP, a maximum */
static const mm_u32 k_vlimit[V_KINDS] = {300u, 900u, 900u, 300u, 1200u, 20000u};

struct chain {
    int idx;
    int pin;
    int exp_bit;
    mm_u32 nleds;
    mm_u32 led[MAX_LEDS];  /* latched colour, 0xRRGGBB */
    mm_u32 rx[MAX_LEDS];   /* what each LED got in this frame, G R B */
    mm_bool level;
    mm_bool powered;
    mm_bool have_rise;
    mm_bool in_frame;
    mm_bool last_bit;
    mm_u64 t_rise;
    mm_u64 t_fall;
    mm_u32 bits;           /* bits in this frame */
    mm_u32 cur;
    mm_u32 lost;           /* bits sent without power in this frame */
    mm_u32 vcount[V_KINDS];
    mm_u32 vworst[V_KINDS];
    struct mm_rp2350_ev ev_latch;
};

static struct {
    int enabled;
    mm_bool decided;
    FILE *log;
    int pwr_pin;
    mm_bool pwr_line; /* the boost enable line's level, from its watcher */
    mm_bool exp_ok;
    mm_u16 exp_high;
    mm_u32 nchains;
    mm_u64 strobe_ns;
    mm_u64 reset_us;
    mm_u64 n_frames;
    mm_u64 n_edges;
    mm_u64 n_lost;
    mm_u64 n_violations;
    struct chain c[MAX_CHAINS];
} g;

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    return per_us ? cycles / per_us : cycles;
}

static mm_u32 to_ns(mm_u64 cycles)
{
    mm_u64 hz = mm_rp2350_cpu_hz();
    mm_u64 ns = hz ? cycles * 1000000000ull / hz : cycles;
    return ns > 0xffffffffull ? 0xffffffffu : (mm_u32)ns;
}

static void logf_head(mm_u64 t, const char *what)
{
    fprintf(g.log, "t_us=%-10llu %-7s", (unsigned long long)to_us(t), what);
}

static mm_bool boost_on(void)
{
    return g.pwr_pin < 0 ? MM_TRUE : g.pwr_line;
}

static mm_bool chain_power(const struct chain *c)
{
    if (!boost_on()) return MM_FALSE;
    if (c->exp_bit < 0 || !g.exp_ok) return MM_TRUE;
    return (g.exp_high & (1u << c->exp_bit)) != 0u ? MM_TRUE : MM_FALSE;
}

static void frame_clear(struct chain *c)
{
    c->bits = 0u;
    c->cur = 0u;
    c->lost = 0u;
    c->in_frame = MM_FALSE;
    memset(c->vcount, 0, sizeof(c->vcount));
    memset(c->vworst, 0, sizeof(c->vworst));
}

/* Brings the chains' power to time t; a chain that loses it goes dark. */
static void power_update(mm_u64 t)
{
    mm_u32 i;
    for (i = 0; i < g.nchains; ++i) {
        struct chain *c = &g.c[i];
        mm_bool p = chain_power(c);
        if (p == c->powered) continue;
        c->powered = p;
        if (!p) {
            memset(c->led, 0, sizeof(c->led));
            frame_clear(c);
            mm_rp2350_ev_cancel(&c->ev_latch);
        }
        logf_head(t, "POWER");
        fprintf(g.log, " chain%d %s\n", c->idx, p ? "on, LEDs dark until data" : "off, LEDs dark");
        fflush(g.log);
    }
}

/* the boost enable changed: the chains get or lose their power now */
static void pwr_changed(void *ctx, mm_u64 t, mm_u64 changed, mm_u64 level)
{
    (void)ctx;
    (void)changed;
    g.pwr_line = (level & (1ull << g.pwr_pin)) != 0u ? MM_TRUE : MM_FALSE;
    power_update(t);
}

static void violation(struct chain *c, int kind, mm_u32 ns)
{
    mm_bool worse = c->vcount[kind] == 0u ||
                    (kind == V_GAP ? ns > c->vworst[kind] : ns < c->vworst[kind]);
    if (worse) c->vworst[kind] = ns;
    c->vcount[kind]++;
}

static void latch(struct chain *c, mm_u64 t)
{
    mm_u32 full = c->bits / 24u;
    mm_u32 used = full < c->nleds ? full : c->nleds;
    mm_u32 i;
    int k;
    mm_bool any = MM_FALSE;
    if (!c->in_frame) return;
    for (i = 0; i < used; ++i) {
        mm_u32 w = c->rx[i];
        mm_u32 gg = (w >> 16) & 0xffu, rr = (w >> 8) & 0xffu, bb = w & 0xffu;
        c->led[i] = (rr << 16) | (gg << 8) | bb;
    }
    g.n_frames++;
    logf_head(t, "LATCH");
    fprintf(g.log, " chain%d %u bits:", c->idx, (unsigned)c->bits);
    for (i = 0; i < c->nleds; ++i) fprintf(g.log, " %06x", (unsigned)c->led[i]);
    if (full > c->nleds) fprintf(g.log, "; %u bits past the last LED", (unsigned)(c->bits - c->nleds * 24u));
    if (c->bits % 24u != 0u && full < c->nleds)
        fprintf(g.log, "; LED %u got %u of 24 bits, kept its colour", (unsigned)full, (unsigned)(c->bits % 24u));
    if (c->lost != 0u) fprintf(g.log, "; %u bits lost without power", (unsigned)c->lost);
    fprintf(g.log, "\n");
    for (k = 0; k < V_KINDS; ++k) {
        if (c->vcount[k] == 0u) continue;
        if (!any) {
            logf_head(t, "TIMING");
            fprintf(g.log, " chain%d, XL-1010RGBC-WS2812B limits:", c->idx);
            any = MM_TRUE;
        }
        g.n_violations += c->vcount[k];
        fprintf(g.log, " %s %u ns %s %u ns (%u times);", k_vname[k], (unsigned)c->vworst[k],
                k == V_GAP ? ">" : "<", (unsigned)k_vlimit[k], (unsigned)c->vcount[k]);
    }
    if (any) fprintf(g.log, "\n");
    fflush(g.log);
    frame_clear(c);
}

static void on_latch(void *ctx, mm_u64 at)
{
    struct chain *c = (struct chain *)ctx;
    power_update(at);
    latch(c, at);
}

static void rising(struct chain *c, mm_u64 t)
{
    mm_u64 reset = mm_rp2350_us_to_cycles(g.reset_us);
    if (c->in_frame && t - c->t_fall >= reset) {
        latch(c, c->t_fall + reset); /* its event has not run yet */
    } else if (c->in_frame) {
        mm_u32 low = to_ns(t - c->t_fall);
        mm_u32 bit = to_ns(t - c->t_rise);
        if (low > k_vlimit[V_GAP]) violation(c, V_GAP, low);
        else if (c->last_bit ? low < k_vlimit[V_T1L] : low < k_vlimit[V_T0L])
            violation(c, c->last_bit ? V_T1L : V_T0L, low);
        if (low <= k_vlimit[V_GAP] && bit < k_vlimit[V_BIT]) violation(c, V_BIT, bit);
    }
    mm_rp2350_ev_cancel(&c->ev_latch);
    c->t_rise = t;
    c->have_rise = MM_TRUE;
}

static void falling(struct chain *c, mm_u64 t)
{
    mm_u32 high;
    mm_bool bit;
    if (!c->have_rise) return;
    high = to_ns(t - c->t_rise);
    bit = high >= g.strobe_ns ? MM_TRUE : MM_FALSE;
    if (bit ? high < k_vlimit[V_T1H] : high < k_vlimit[V_T0H]) violation(c, bit ? V_T1H : V_T0H, high);
    c->in_frame = MM_TRUE;
    c->last_bit = bit;
    c->t_fall = t;
    if (!c->powered) {
        c->lost++;
        g.n_lost++;
    } else {
        c->cur = (c->cur << 1) | (bit ? 1u : 0u);
        c->bits++;
        if (c->bits % 24u == 0u) {
            mm_u32 i = c->bits / 24u - 1u;
            if (i < c->nleds) c->rx[i] = c->cur & 0xffffffu;
            c->cur = 0u;
        }
    }
    mm_rp2350_ev_arm(&c->ev_latch, t + mm_rp2350_us_to_cycles(g.reset_us));
}

static void on_edges(void *ctx, mm_u64 t, mm_u64 levels)
{
    mm_u32 i;
    (void)ctx;
    g.n_edges++;
    power_update(t);
    for (i = 0; i < g.nchains; ++i) {
        struct chain *c = &g.c[i];
        mm_bool lv = (levels >> c->pin) & 1u ? MM_TRUE : MM_FALSE;
        if (lv == c->level) continue;
        c->level = lv;
        if (lv) rising(c, t);
        else falling(c, t);
    }
}

static void on_expander(void *ctx, mm_u64 t, mm_u16 high)
{
    (void)ctx;
    g.exp_high = high;
    power_update(t);
}

mm_bool mm_rp2350_ws2812_state(char *out, size_t out_len)
{
    size_t pos = 0;
    mm_u32 i, j;
    if (g.enabled <= 0) return MM_FALSE;
    power_update(mm_rp2350_now_cycles());
    out[0] = '\0';
    for (i = 0; i < g.nchains; ++i) {
        const struct chain *c = &g.c[i];
        int w = snprintf(out + pos, out_len - pos, "chain%d gpio%d power=%d", c->idx, c->pin, c->powered ? 1 : 0);
        if (w < 0 || (size_t)w >= out_len - pos) return MM_TRUE;
        pos += (size_t)w;
        for (j = 0; j < c->nleds; ++j) {
            w = snprintf(out + pos, out_len - pos, " %06x", (unsigned)c->led[j]);
            if (w < 0 || (size_t)w >= out_len - pos) return MM_TRUE;
            pos += (size_t)w;
        }
        w = snprintf(out + pos, out_len - pos, "\n");
        if (w < 0 || (size_t)w >= out_len - pos) return MM_TRUE;
        pos += (size_t)w;
    }
    return MM_TRUE;
}

/* "a,b,c" into at most n ints; the count read */
static mm_u32 parse_list(const char *s, int *v, mm_u32 n)
{
    mm_u32 k = 0;
    while (s != 0 && *s != '\0' && k < n) {
        char *end;
        long x = strtol(s, &end, 0);
        if (end == s) break;
        v[k++] = (int)x;
        s = (*end == ',') ? end + 1 : 0;
    }
    return k;
}

void mm_rp2350_ws2812_attach(void)
{
    const char *v;
    int pins[MAX_CHAINS] = {BOARD_GPIO_GROUP1_LED_DIN, BOARD_GPIO_GROUP2_LED_DIN, BOARD_GPIO_GROUP3_LED_DIN, -1};
    int leds[MAX_CHAINS] = {4, 6, 6, 0};
    int bits[MAX_CHAINS] = {BOARD_KEY_LED_GROUP1_LED_PWR, BOARD_KEY_LED_GROUP2_LED_PWR, BOARD_KEY_LED_GROUP3_LED_PWR, -1};
    mm_u32 n = 3, i;
    mm_u64 mask = 0u;
    if (g.decided) return;
    g.decided = MM_TRUE;
    v = getenv("M33MU_WS2812");
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    v = getenv("M33MU_WS2812_LOG");
    if (v != 0 && v[0] != '\0' && strcmp(v, "-") != 0) g.log = fopen(v, "w");
    if (g.log == 0) g.log = stdout;
    if ((v = getenv("M33MU_WS2812_PINS")) != 0 && v[0] != '\0') n = parse_list(v, pins, MAX_CHAINS);
    if ((v = getenv("M33MU_WS2812_LEDS")) != 0 && v[0] != '\0') parse_list(v, leds, MAX_CHAINS);
    if ((v = getenv("M33MU_WS2812_EXP_BITS")) != 0 && v[0] != '\0') parse_list(v, bits, MAX_CHAINS);
    g.pwr_pin = BOARD_GPIO_LED_POWER_EN;
    if ((v = getenv("M33MU_WS2812_PWR")) != 0 && v[0] != '\0') g.pwr_pin = (int)strtol(v, 0, 0);
    g.strobe_ns = 600u;
    if ((v = getenv("M33MU_WS2812_STROBE_NS")) != 0 && v[0] != '\0') g.strobe_ns = strtoull(v, 0, 0);
    g.reset_us = 80u;
    if ((v = getenv("M33MU_WS2812_RESET_US")) != 0 && v[0] != '\0') g.reset_us = strtoull(v, 0, 0);
    g.nchains = n;
    for (i = 0; i < n; ++i) {
        struct chain *c = &g.c[i];
        c->idx = (int)i + 1;
        c->pin = pins[i];
        c->nleds = leds[i] < 0 ? 0u : leds[i] > MAX_LEDS ? MAX_LEDS : (mm_u32)leds[i];
        c->exp_bit = bits[i];
        mm_rp2350_ev_init(&c->ev_latch, on_latch, c);
        if (c->pin >= 0 && c->pin < 48) mask |= 1ull << c->pin;
    }
    g.exp_ok = mm_rp2350_pcal6416_listen(BOARD_EXP_KEY_LED, on_expander, 0);
    if (g.exp_ok) g.exp_high = mm_rp2350_pcal6416_driven_high(BOARD_EXP_KEY_LED);
    mm_rp2350_pio_watch(mask, on_edges, 0);
    if (g.pwr_pin >= 0 && g.pwr_pin < 48) mm_rp2350_pads_watch(1ull << g.pwr_pin, pwr_changed, 0);
    else g.pwr_pin = -1;
    fprintf(g.log, "# WS2812 LED chains (emulated, not silicon): %u chains, boost GPIO%d, load switches %s; "
                   "colours rrggbb; t_us = emulated time since reset\n",
            (unsigned)n, g.pwr_pin, g.exp_ok ? "on the Control Expander" : "always on (no Control Expander model)");
    fflush(g.log);
    printf("[WS2812] LED chains model on\n");
}

void mm_rp2350_ws2812_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[WS2812] frames=%llu edges=%llu bits_lost=%llu timing_violations=%llu\n",
            (unsigned long long)g.n_frames, (unsigned long long)g.n_edges, (unsigned long long)g.n_lost,
            (unsigned long long)g.n_violations);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}

int mm_rp2350_ws2812_monitor(const char *args, char *out, size_t out_len)
{
    while (*args == ' ') args++;
    if (*args != '\0') {
        snprintf(out, out_len, "ws2812: no arguments");
        return -1;
    }
    if (mm_rp2350_ws2812_state(out, out_len)) return 1;
    snprintf(out, out_len, "ws2812: the model is off (M33MU_WS2812=1)");
    return -1;
}
