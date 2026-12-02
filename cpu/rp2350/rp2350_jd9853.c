/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * TE output and frame capture of the JD9853 display panel on the Flipper One.
 * It exists so that a firmware which waits for TE before it sends a frame
 * finds the panel there, and so that a test can see what was sent; it is NOT
 * a model of the panel: register commands are not decoded.
 *
 * Environment:
 *   M33MU_JD9853=1              enable (default: off, the TE pin stays as the
 *                               pad pull leaves it)
 *   M33MU_JD9853_TE=5           GPIO the TE output is wired to
 *   M33MU_JD9853_HZ=60          frame rate
 *   M33MU_JD9853_TE_US=1000     how long TE stays high in each frame
 *   M33MU_JD9853_FRAME=<file>   write every complete frame to this file, as
 *                               a binary PGM (P5) of WxH 8-bit pixels; replaced
 *                               atomically, so a reader never sees half a frame
 *   M33MU_JD9853_CS=17          GPIO of the panel's chip select
 *   M33MU_JD9853_W=258, _H=144  frame size in bytes per row, rows
 *
 * A frame is what the firmware's driver sends in 4-line mode: chip select low
 * through SIO, then the HSTX FIFO gets a 4-word header and W*H bytes, a word
 * at a time with the bytes swapped by DMA (the first byte of the buffer in
 * bits 31:24).  The bytes are the firmware's canvas as it is in memory.
 *
 * TE is high for TE_US at the start of every frame, from virtual time 0 on,
 * whatever the panel was told (sleep, display off, TE off are not modelled).
 * The pin reads the TE level only while the MCU does not drive it.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_jd9853.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_pads.h"
#include "rp2350/rp2350_timers.h"

static struct {
    int enabled; /* -1: environment not read yet */
    int pin;
    mm_u64 hz;
    mm_u64 te_us;
    mm_u64 last_frame; /* frame index at the previous take_rises */
    /* capture */
    const char *frame_path;
    int cs_pin;
    mm_u32 width, height;
    mm_u8 *buf;
    mm_u32 words;      /* FIFO words of the frame in progress, header included */
    mm_bool done;      /* this CS-low span already gave a frame */
    mm_u64 frames;
    mm_bool cs_low;    /* the chip select line's level, from its watcher */
} g = {-1, 5, 60u, 1000u, 0u, 0, 17, 258u, 144u, 0, 0u, MM_FALSE, 0u, MM_FALSE};

#define HEADER_WORDS 4u

static mm_u64 env_u64(const char *name, mm_u64 def)
{
    const char *v = getenv(name);
    if (v == 0 || v[0] == '\0') return def;
    return strtoull(v, 0, 0);
}

static void te_pads(void *ctx, mm_u64 *high, mm_u64 *low);
static void cs_changed(void *ctx, mm_u64 t, mm_u64 changed, mm_u64 level);

static void load_env(void)
{
    const char *v = getenv("M33MU_JD9853");
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    g.pin = (int)env_u64("M33MU_JD9853_TE", BOARD_GPIO_DISPLAY_TE);
    g.hz = env_u64("M33MU_JD9853_HZ", 60u);
    g.te_us = env_u64("M33MU_JD9853_TE_US", 1000u);
    if (g.pin < 0 || g.pin > 47) g.pin = BOARD_GPIO_DISPLAY_TE;
    if (g.hz == 0u) g.hz = 60u;
    if (g.te_us == 0u || g.te_us * g.hz >= 1000000u) g.te_us = 1000000u / g.hz / 2u;
    printf("[JD9853] TE on GPIO%d, %llu Hz, high %llu us of each frame\n",
           g.pin, (unsigned long long)g.hz, (unsigned long long)g.te_us);
    mm_rp2350_pads_source("panel TE", MM_RP2350_PAD_STRONG, te_pads, 0);
    g.frame_path = getenv("M33MU_JD9853_FRAME");
    if (g.frame_path != 0 && g.frame_path[0] == '\0') g.frame_path = 0;
    if (g.frame_path != 0) {
        g.cs_pin = (int)env_u64("M33MU_JD9853_CS", BOARD_GPIO_DISPLAY_CS);
        g.width = (mm_u32)env_u64("M33MU_JD9853_W", 258u);
        g.height = (mm_u32)env_u64("M33MU_JD9853_H", 144u);
        if (g.cs_pin < 0 || g.cs_pin > 47) g.cs_pin = BOARD_GPIO_DISPLAY_CS;
        if (g.width == 0u || g.height == 0u || (g.width * g.height) % 4u != 0u) {
            g.width = 258u;
            g.height = 144u;
        }
        g.buf = (mm_u8 *)malloc(g.width * g.height);
        if (g.buf == 0) g.frame_path = 0;
        else printf("[JD9853] frames (%ux%u, CS GPIO%d) to %s\n", g.width, g.height, g.cs_pin, g.frame_path);
        if (g.frame_path != 0) mm_rp2350_pads_watch(1ull << g.cs_pin, cs_changed, 0);
    }
}

mm_bool mm_rp2350_jd9853_enabled(void)
{
    if (g.enabled < 0) load_env();
    return g.enabled ? MM_TRUE : MM_FALSE;
}

int mm_rp2350_jd9853_te_pin(void)
{
    return mm_rp2350_jd9853_enabled() ? g.pin : -1;
}

/* frame length and TE high time in system clock cycles */
static void timing(mm_u64 *period, mm_u64 *high)
{
    mm_u64 hz = mm_rp2350_cpu_hz();
    if (hz == 0u) hz = 150000000u;
    *period = hz / g.hz;
    *high = hz / 1000000u * g.te_us;
    if (*period == 0u) *period = 1u;
    if (*high == 0u || *high >= *period) *high = *period / 2u;
}

static void te_level(mm_u64 *high, mm_u64 *low);

static void te_pads(void *ctx, mm_u64 *high, mm_u64 *low)
{
    (void)ctx;
    te_level(high, low);
}

static void te_level(mm_u64 *high, mm_u64 *low)
{
    mm_u64 period, hi;
    mm_u64 bit;
    if (!mm_rp2350_jd9853_enabled()) return;
    timing(&period, &hi);
    bit = 1ull << g.pin;
    if (mm_rp2350_now_cycles() % period < hi) {
        if (high != 0) *high |= bit;
    } else {
        if (low != 0) *low |= bit;
    }
}

mm_u64 mm_rp2350_jd9853_next_event(void)
{
    mm_u64 period, hi, now, in;
    if (!mm_rp2350_jd9853_enabled()) return (mm_u64)-1;
    timing(&period, &hi);
    now = mm_rp2350_now_cycles();
    in = now % period;
    return (in < hi) ? hi - in : period - in;
}

mm_u64 mm_rp2350_jd9853_take_rises(void)
{
    mm_u64 period, hi, frame, n;
    if (!mm_rp2350_jd9853_enabled()) return 0u;
    timing(&period, &hi);
    frame = mm_rp2350_now_cycles() / period;
    n = frame - g.last_frame;
    g.last_frame = frame;
    return n;
}

/* chip select: up ends the frame, the next low starts one */
static void cs_changed(void *ctx, mm_u64 t, mm_u64 changed, mm_u64 level)
{
    (void)ctx;
    (void)t;
    (void)changed;
    g.cs_low = (level & (1ull << g.cs_pin)) == 0u ? MM_TRUE : MM_FALSE;
    if (!g.cs_low) {
        g.words = 0u;
        g.done = MM_FALSE;
    }
}

static void write_frame(void)
{
    char tmp[1024];
    FILE *f;
    snprintf(tmp, sizeof(tmp), "%s.tmp", g.frame_path);
    f = fopen(tmp, "wb");
    if (f == 0) return;
    fprintf(f, "P5\n%u %u\n255\n", g.width, g.height);
    fwrite(g.buf, 1, g.width * g.height, f);
    fclose(f);
    if (rename(tmp, g.frame_path) == 0) g.frames++;
}

void mm_rp2350_jd9853_hstx_word(mm_u32 word)
{
    mm_u32 total;
    if (!mm_rp2350_jd9853_enabled() || g.frame_path == 0) return;
    if (!g.cs_low || g.done) return;
    total = HEADER_WORDS + g.width * g.height / 4u;
    if (g.words >= HEADER_WORDS) {
        mm_u32 i = (g.words - HEADER_WORDS) * 4u;
        g.buf[i] = (mm_u8)(word >> 24);
        g.buf[i + 1u] = (mm_u8)(word >> 16);
        g.buf[i + 2u] = (mm_u8)(word >> 8);
        g.buf[i + 3u] = (mm_u8)word;
    }
    if (++g.words == total) {
        write_frame();
        g.done = MM_TRUE;
    }
}

mm_u64 mm_rp2350_jd9853_frames(void)
{
    return g.frames;
}
