/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * The host CPU of Flipper One (RK3576, Linux) as the MCU sees it.  The MCU
 * has no power-good of the host: only what the host's flipper-one-mcu driver
 * (drivers/mfd/flipper-one-mcu.c) writes to its I2C slave at 0x69, through
 * the live I2C1 master (M33MU_I2C1_MASTER=live, required).
 *
 * Power: the host runs while the Main Expander drives SYS_S5_EN (P1_4)
 * high; with MASKROM (P1_7) high at power on it stays in the SoC maskrom and
 * writes nothing.  Otherwise, kernel_ms later the driver probes: it writes
 * the interrupt masks (0x0180, 0x0182, 0x0184, all unmasked) and CPUSTATE
 * (0x0040) kernel-init; online_ms later userspace writes online.  With
 * handover the boot loader's userspace hands over to the profile, online_ms /
 * 2 after the probe: pivot writes pivot-request and online_ms later online
 * (switch root, the same kernel); kexec writes kexec-request, then
 * shutting-down, and the profile's kernel probes again.
 *
 * Interrupt: CPU_INTn (GPIO42, open drain, level low) is sampled every
 * millisecond while the driver is bound.  Low: like regmap-irq the host reads
 * the main status (0x0000), then the status of each subsystem whose bit is
 * set (0x0100 input, 0x0102 UCSI, 0x0104 system; read to clear), then what
 * the child drivers read: buttons 0x0200, touch 0x0202-0x0206, headset
 * 0x0208, switch buttons 0x020a.  A system reset interrupt (the MCU
 * restarted) writes back every register the host wrote (regcache_sync).
 *
 * Sequences (`host <input>`), as the driver and userspace do them:
 *   suspend   suspend-request, 100 ms later suspend; CPU_INTn low wakes it:
 *             it writes the state it had (resume) and handles the interrupt
 *   resume    wake by itself
 *   reboot    reboot-request, shutting-down, restarting (200 ms apart), the
 *             SoC restarts: the driver probes again kernel_ms later
 *   poweroff  poweroff-request, shutting-down, powered-off; then silent
 *   crash     silent from now on, until its power goes off and on
 *   hang bootloader|kernel|none   stop the next boot before the probe /
 *             before online
 *   handover none|pivot|kexec, kernel_ms <ms>, online_ms <ms>
 *   state <n> write CPUSTATE n as is
 *   micbias <mV>  the codec's MICBIAS while the host is up (the jack model)
 *   frame <pattern>  one frame of the flipper-one-display driver (below)
 *   frame_len <n>    bytes per frame from now on (0: the driver's 37152)
 *   spi_hz <hz>      the SPI clock (33 MHz, the device tree's maximum)
 *
 * Display (drivers/gpu/drm/tiny/flipper-one-display.c): a frame is 144 rows
 * of 258 bytes (256 gray pixels, then 2 bytes of padding: the panel's
 * controller takes RGB triplets), one spi_write in SPI mode 3, MSB first.
 * The driver's active GPIO (MCU GPIO27, active low) goes low around it.  CS
 * (GPIO25) is driven as a pad level the GPIO interrupt sees; SCK (GPIO26)
 * and MOSI (GPIO28) are a waveform the PIO reads cycle by cycle
 * (mm_rp2350_pio_wave): SCK falls at the start of each bit (MOSI changes)
 * and rises in its middle.  Patterns: index (byte i = i mod 256), gradient
 * (pixel x = x), checker (8x8), fill:<v>, file:<path> (a binary PGM, 256 or
 * 258 wide, 144 high).
 *
 * Not modelled: the host on the shared PIO bus (the Main Expander hogs, the
 * FUSB302 TCPM driver), UART, the boot ADC level, MAIN_BOARD_RESET, SWD.
 *
 * Environment:
 *   M33MU_HOST=1               enable (default: off)
 *   M33MU_HOST_KERNEL_MS=2000  power on to the driver's probe
 *   M33MU_HOST_ONLINE_MS=2000  probe to online
 *   M33MU_HOST_INT=42          GPIO of CPU_INTn
 *   M33MU_HOST_SPI=25,26,28,27 GPIO of the display's CS, SCK, MOSI, active
 *   M33MU_HOST_LOG=<file>      log ("-" or unset: stdout)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_host.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_i2c1_master.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_jack.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_pads.h"
#include "rp2350/rp2350_pcal6416.h"
#include "rp2350/rp2350_pio.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_timers.h"

#define BIT_SYS_S5 BOARD_BIT(BOARD_MAIN_VCC5V0_SYS_S5_EN)
#define BIT_MASKROM BOARD_BIT(BOARD_MAIN_MASKROM)
#define MCU 0x69u

#define REG_INTSTS 0x0000u
#define REG_CPUSTATE 0x0040u
#define REG_INTSTS_INPUT 0x0100u
#define REG_INTMSK_INPUT 0x0180u
#define REG_INPUT_BTNS 0x0200u
#define REG_INPUT_TOUCH 0x0202u
#define REG_INPUT_HEADSET 0x0208u
#define REG_INPUT_SWBTNS 0x020au

enum cpustate {
    CS_UNKNOWN, CS_BOOTLOADER, CS_KERNEL_INIT, CS_ONLINE, CS_SUSPEND_REQ, CS_SUSPEND, CS_REBOOT_REQ,
    CS_POWEROFF_REQ, CS_SHUTTING_DOWN, CS_POWERED_OFF, CS_RESTARTING, CS_KEXEC_REQ, CS_PIVOT_REQ, CS_COUNT
};
static const char *const k_cs[CS_COUNT] = {"unknown", "bootloader", "kernel-init", "online", "suspend-request",
                                           "suspend", "reboot-request", "poweroff-request", "shutting-down",
                                           "powered-off", "restarting", "kexec-request", "pivot-request"};

/* how the boot loader hands over to the profile */
enum handover { HO_NONE, HO_PIVOT, HO_KEXEC };

enum phase { PH_OFF, PH_MASKROM, PH_BOOT, PH_KERNEL, PH_SUSPENDED, PH_GOING_DOWN, PH_DOWN, PH_CRASHED };
static const char *const k_phase[] = {"off", "maskrom", "booting", "kernel", "suspended", "going-down", "down",
                                      "crashed"};

enum hang { HANG_NONE, HANG_BOOTLOADER, HANG_KERNEL };

/* what a queued transfer of ours is */
enum job { J_WRITE, J_MAIN, J_SUB, J_DATA };
struct pending {
    int line;
    enum job job;
    mm_u32 reg;
};

#define FRAME_W 258u
#define FRAME_H 144u
#define FRAME_BYTES (FRAME_W * FRAME_H)
#define MAX_FRAME (FRAME_BYTES + 1024u)

#define MAX_PENDING 32
#define MAX_CACHE 16

static struct {
    int enabled;
    mm_bool decided;
    FILE *log;
    int int_pin;
    mm_bool int_low; /* CPU_INTn's level, from its watcher */
    mm_u32 kernel_ms, online_ms;
    enum handover handover;
    mm_bool handover_done;
    enum hang hang;
    int micbias_mv;
    enum phase phase;
    enum cpustate cs;        /* what the driver last wrote */
    enum cpustate resume_cs; /* ddata->cpustate: what resume writes back */
    mm_bool bound;           /* the driver is probed: it handles interrupts */
    mm_bool powered;
    /* the steps of a sequence: states to write, one per step_ms */
    enum cpustate seq[4];
    int n_seq, i_seq;
    enum phase after_seq;
    struct mm_rp2350_ev ev_probe, ev_online, ev_step, ev_poll;
    /* I2C */
    struct pending pend[MAX_PENDING];
    int n_pend;
    int irq_jobs; /* transfers of the interrupt being handled still out */
    mm_u32 cache_reg[MAX_CACHE];
    mm_u16 cache_val[MAX_CACHE];
    int n_cache;
    /* what it read */
    mm_u16 last_main, last_sub[3], btns, touch[3], headset, swbtns;
    mm_u64 n_irqs, n_nacks, n_writes, n_resets;
    /* display */
    int pin_cs, pin_sck, pin_mosi, pin_active;
    mm_u64 spi_hz;
    mm_u32 frame_len;
    mm_u8 frame[MAX_FRAME];
    mm_u32 n_frame; /* bytes of the frame being sent */
    mm_bool sending;
    mm_u64 t_data, t_end;
    struct mm_rp2350_ev ev_cs_low, ev_cs_high, ev_idle, ev_beat;
    mm_u64 n_frames;
} g;

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    return per_us ? cycles / per_us : cycles;
}

static void logf_head(const char *what)
{
    fprintf(g.log, "t_us=%-10llu %-8s", (unsigned long long)to_us(mm_rp2350_now_cycles()), what);
}

static void cancel_all(void)
{
    mm_rp2350_ev_cancel(&g.ev_probe);
    mm_rp2350_ev_cancel(&g.ev_online);
    mm_rp2350_ev_cancel(&g.ev_step);
    mm_rp2350_ev_cancel(&g.ev_poll);
}

/* queues a transfer; MM_FALSE when the master refused it */
static mm_bool submit(const char *cmd, enum job job, mm_u32 reg)
{
    char err[128];
    int line;
    if (g.n_pend >= MAX_PENDING) {
        logf_head("I2C");
        fprintf(g.log, " queue full, dropped: %s\n", cmd);
        return MM_FALSE;
    }
    line = mm_rp2350_i2c1_master_submit(cmd, err, sizeof(err));
    if (line <= 0) {
        logf_head("I2C");
        fprintf(g.log, " %s: %s\n", cmd, err);
        return MM_FALSE;
    }
    g.pend[g.n_pend].line = line;
    g.pend[g.n_pend].job = job;
    g.pend[g.n_pend].reg = reg;
    g.n_pend++;
    return MM_TRUE;
}

static void read_reg(mm_u32 reg, mm_u32 len, enum job job)
{
    char cmd[64];
    snprintf(cmd, sizeof(cmd), "write_read %02x %02x %02x : %u", MCU, (unsigned)(reg >> 8), (unsigned)(reg & 0xffu),
             (unsigned)len);
    if (submit(cmd, job, reg)) g.irq_jobs++;
}

/* a register write of the driver; it stays in the regmap cache */
static void write_reg(mm_u32 reg, mm_u16 val, mm_bool cache)
{
    char cmd[64];
    int i;
    snprintf(cmd, sizeof(cmd), "write %02x %02x %02x %02x %02x", MCU, (unsigned)(reg >> 8), (unsigned)(reg & 0xffu),
             (unsigned)(val & 0xffu), (unsigned)(val >> 8));
    submit(cmd, J_WRITE, reg);
    g.n_writes++;
    if (!cache) return;
    for (i = 0; i < g.n_cache; ++i) {
        if (g.cache_reg[i] == reg) break;
    }
    if (i == g.n_cache) {
        if (g.n_cache >= MAX_CACHE) return;
        g.n_cache++;
    }
    g.cache_reg[i] = reg;
    g.cache_val[i] = val;
}

static void set_cpustate(enum cpustate cs)
{
    g.cs = cs;
    if (cs == CS_KERNEL_INIT || cs == CS_ONLINE) g.resume_cs = cs;
    logf_head("CPUSTATE");
    fprintf(g.log, " %s\n", k_cs[cs]);
    write_reg(REG_CPUSTATE, (mm_u16)cs, MM_TRUE);
}

static void micbias(mm_bool on)
{
    char v[16], err[64];
    if (g.micbias_mv <= 0) return;
    snprintf(v, sizeof(v), "%d", on ? g.micbias_mv : 0);
    (void)mm_rp2350_jack_set("micbias", v, err, sizeof(err));
}

static void set_phase(enum phase p)
{
    if (p == g.phase) return;
    g.phase = p;
    logf_head("PHASE");
    fprintf(g.log, " %s\n", k_phase[p]);
    micbias(p == PH_KERNEL ? MM_TRUE : MM_FALSE);
}

/* CPU_INTn, watched; the kernel's level interrupt is polled every
 * millisecond */
static void int_changed(void *ctx, mm_u64 t, mm_u64 changed, mm_u64 level)
{
    (void)ctx;
    (void)t;
    (void)changed;
    g.int_low = (level & (1ull << g.int_pin)) == 0u ? MM_TRUE : MM_FALSE;
}

static mm_bool int_asserted(void)
{
    return g.int_pin >= 0 && g.int_low ? MM_TRUE : MM_FALSE;
}

static void arm_poll(void)
{
    mm_rp2350_ev_arm_us(&g.ev_poll, 1000u);
}

static void probe(void)
{
    mm_u32 r;
    logf_head("PROBE");
    fprintf(g.log, " flipper-one-mcu bound\n");
    set_phase(PH_KERNEL);
    g.bound = MM_TRUE;
    for (r = 0; r < 3u; ++r) write_reg(REG_INTMSK_INPUT + 2u * r, 0u, MM_TRUE);
    set_cpustate(CS_KERNEL_INIT);
    arm_poll();
    if (g.handover != HO_NONE && !g.handover_done) {
        /* the boot loader's userspace hands over to the profile: switch
         * root in the same kernel, which then writes online; or kexec, the
         * kernel going down and the profile's probing again */
        g.handover_done = MM_TRUE;
        g.i_seq = 0;
        if (g.handover == HO_PIVOT) {
            g.seq[0] = CS_PIVOT_REQ;
            g.n_seq = 1;
            g.after_seq = PH_KERNEL;
        } else {
            g.seq[0] = CS_KEXEC_REQ;
            g.seq[1] = CS_SHUTTING_DOWN;
            g.n_seq = 2;
            g.after_seq = PH_BOOT;
        }
        mm_rp2350_ev_arm_us(&g.ev_step, (mm_u64)g.online_ms * 500u);
        return;
    }
    if (g.hang == HANG_KERNEL) {
        logf_head("HANG");
        fprintf(g.log, " before online\n");
        return;
    }
    mm_rp2350_ev_arm_us(&g.ev_online, (mm_u64)g.online_ms * 1000u);
}

static void boot(void)
{
    set_phase(PH_BOOT);
    g.bound = MM_FALSE;
    if (g.hang == HANG_BOOTLOADER) {
        logf_head("HANG");
        fprintf(g.log, " in the boot loader\n");
        return;
    }
    mm_rp2350_ev_arm_us(&g.ev_probe, (mm_u64)g.kernel_ms * 1000u);
}

static void on_probe(void *ctx, mm_u64 at)
{
    (void)ctx;
    (void)at;
    if (g.phase == PH_BOOT) probe();
    fflush(g.log);
}

static void on_online(void *ctx, mm_u64 at)
{
    (void)ctx;
    (void)at;
    if (g.phase == PH_KERNEL) set_cpustate(CS_ONLINE);
    fflush(g.log);
}

static void on_step(void *ctx, mm_u64 at)
{
    (void)ctx;
    (void)at;
    if (g.i_seq < g.n_seq) {
        set_cpustate(g.seq[g.i_seq++]);
        if (g.i_seq < g.n_seq) {
            mm_rp2350_ev_arm_us(&g.ev_step, g.phase == PH_SUSPENDED ? 100000u : 200000u);
            fflush(g.log);
            return;
        }
    }
    switch (g.after_seq) {
    case PH_BOOT:
        boot(); /* a restart: the SoC boots again, power stays */
        break;
    case PH_DOWN:
        g.bound = MM_FALSE;
        set_phase(PH_DOWN);
        break;
    case PH_KERNEL:
        /* switched root: the new userspace comes up */
        mm_rp2350_ev_arm_us(&g.ev_online, (mm_u64)g.online_ms * 1000u);
        break;
    default:
        break;
    }
    fflush(g.log);
}

static void start_seq(const enum cpustate *s, int n, enum phase going, enum phase after)
{
    int i;
    for (i = 0; i < n; ++i) g.seq[i] = s[i];
    g.n_seq = n;
    g.i_seq = 0;
    g.after_seq = after;
    set_phase(going);
    mm_rp2350_ev_cancel(&g.ev_online);
    mm_rp2350_ev_arm_us(&g.ev_step, 1u);
}

static void resume(const char *why)
{
    logf_head("RESUME");
    fprintf(g.log, " %s\n", why);
    /* a suspend still on its way is called off */
    mm_rp2350_ev_cancel(&g.ev_step);
    g.n_seq = 0;
    g.i_seq = 0;
    set_phase(PH_KERNEL);
    set_cpustate(g.resume_cs);
}

static void on_poll(void *ctx, mm_u64 at)
{
    (void)ctx;
    (void)at;
    if (!g.bound || g.phase == PH_CRASHED) return;
    if (g.irq_jobs == 0 && int_asserted()) {
        if (g.phase == PH_SUSPENDED) resume("CPU_INTn woke it");
        g.n_irqs++;
        read_reg(REG_INTSTS, 2u, J_MAIN);
    }
    arm_poll();
}

static void reset_irq(void)
{
    int i;
    g.n_resets++;
    logf_head("SYNC");
    fprintf(g.log, " MCU restarted: writing back %d registers\n", g.n_cache);
    for (i = 0; i < g.n_cache; ++i) write_reg(g.cache_reg[i], g.cache_val[i], MM_FALSE);
}

static void on_result(void *ctx, int line, mm_bool ok, const mm_u8 *rd, mm_u32 n_rd)
{
    struct pending p;
    mm_u16 v = 0u;
    int i;
    (void)ctx;
    for (i = 0; i < g.n_pend; ++i) {
        if (g.pend[i].line == line) break;
    }
    if (i == g.n_pend) return; /* someone else's (a test) */
    p = g.pend[i];
    memmove(&g.pend[i], &g.pend[i + 1], (size_t)(g.n_pend - i - 1) * sizeof(g.pend[0]));
    g.n_pend--;
    if (p.job != J_WRITE) g.irq_jobs--;
    if (!ok) {
        g.n_nacks++;
        logf_head("NACK");
        fprintf(g.log, " %s 0x%04x\n", p.job == J_WRITE ? "write" : "read", (unsigned)p.reg);
        fflush(g.log);
        return;
    }
    if (n_rd >= 2u) v = (mm_u16)(rd[0] | (rd[1] << 8));
    switch (p.job) {
    case J_MAIN:
        g.last_main = v;
        for (i = 0; i < 3; ++i) {
            if ((v >> i) & 1u) read_reg(REG_INTSTS_INPUT + 2u * (mm_u32)i, 2u, J_SUB);
        }
        logf_head("IRQ");
        fprintf(g.log, " main status 0x%04x\n", (unsigned)v);
        break;
    case J_SUB:
        i = (int)((p.reg - REG_INTSTS_INPUT) / 2u);
        g.last_sub[i] = v;
        logf_head("IRQ");
        fprintf(g.log, " status 0x%04x: 0x%04x\n", (unsigned)p.reg, (unsigned)v);
        if (i == 0) {
            if (v & 1u) read_reg(REG_INPUT_BTNS, 2u, J_DATA);
            if (v & 2u) read_reg(REG_INPUT_TOUCH, 6u, J_DATA);
            if (v & 4u) read_reg(REG_INPUT_HEADSET, 2u, J_DATA);
            if (v & 8u) read_reg(REG_INPUT_SWBTNS, 2u, J_DATA);
        } else if (i == 2 && (v & 1u)) {
            reset_irq();
        }
        break;
    case J_DATA:
        if (p.reg == REG_INPUT_BTNS) g.btns = v;
        if (p.reg == REG_INPUT_HEADSET) g.headset = v;
        if (p.reg == REG_INPUT_SWBTNS) g.swbtns = v;
        if (p.reg == REG_INPUT_TOUCH && n_rd >= 6u) {
            g.touch[0] = v;
            g.touch[1] = (mm_u16)(rd[2] | (rd[3] << 8));
            g.touch[2] = (mm_u16)(rd[4] | (rd[5] << 8));
        }
        logf_head("INPUT");
        fprintf(g.log, " 0x%04x:", (unsigned)p.reg);
        for (i = 0; i < (int)n_rd; ++i) fprintf(g.log, " %02x", rd[i]);
        fprintf(g.log, "\n");
        break;
    default:
        break;
    }
    fflush(g.log);
}

static void frame_stop(void);
static void spi_idle(void);
static void spi_release(void);

static void power(mm_bool on, mm_bool maskrom)
{
    if (on == g.powered) return;
    g.powered = on;
    cancel_all();
    g.n_pend = 0;
    g.irq_jobs = 0;
    g.n_cache = 0;
    g.bound = MM_FALSE;
    g.handover_done = MM_FALSE;
    g.cs = CS_UNKNOWN;
    g.resume_cs = CS_UNKNOWN;
    frame_stop();
    if (on) spi_idle();
    else spi_release();
    logf_head("POWER");
    fprintf(g.log, " %s\n", on ? (maskrom ? "on, MASKROM held: SoC maskrom" : "on") : "off");
    if (!on) set_phase(PH_OFF);
    else if (maskrom) set_phase(PH_MASKROM);
    else boot();
    fflush(g.log);
}

static void on_expander(void *ctx, mm_u64 t, mm_u16 high)
{
    (void)ctx;
    (void)t;
    power((high & BIT_SYS_S5) != 0u ? MM_TRUE : MM_FALSE, (high & BIT_MASKROM) != 0u ? MM_TRUE : MM_FALSE);
}

/* SCK and MOSI at time t while a frame plays */
static mm_u64 spi_wave(void *ctx, mm_u64 t)
{
    mm_u64 hz = mm_rp2350_cpu_hz();
    mm_u64 sck = 1ull << g.pin_sck, mosi = 1ull << g.pin_mosi;
    mm_u64 halves, bit;
    (void)ctx;
    if (t < g.t_data || hz == 0u) return sck | mosi;
    halves = ((t - g.t_data) * g.spi_hz * 2u) / hz;
    bit = halves / 2u;
    if (bit >= (mm_u64)g.n_frame * 8u) return sck | mosi;
    return ((halves & 1u) ? sck : 0u) |
           (((g.frame[bit / 8u] >> (7u - (unsigned)(bit % 8u))) & 1u) ? mosi : 0u);
}

static void pad(int pin, int level)
{
    if (pin >= 0) mm_rp2350_gpio_set_external((mm_u32)pin, level);
}

static void spi_idle(void)
{
    pad(g.pin_cs, 1);
    pad(g.pin_sck, 1);
    pad(g.pin_mosi, 1);
    pad(g.pin_active, 1);
}

static void spi_release(void)
{
    pad(g.pin_cs, -1);
    pad(g.pin_sck, -1);
    pad(g.pin_mosi, -1);
    pad(g.pin_active, -1);
}

static void frame_stop(void)
{
    mm_rp2350_ev_cancel(&g.ev_cs_low);
    mm_rp2350_ev_cancel(&g.ev_cs_high);
    mm_rp2350_ev_cancel(&g.ev_idle);
    mm_rp2350_ev_cancel(&g.ev_beat);
    mm_rp2350_pio_wave(0u, 0, 0, 0u, 0u);
    g.sending = MM_FALSE;
}

static void on_cs_low(void *ctx, mm_u64 at)
{
    mm_u64 hz = mm_rp2350_cpu_hz();
    (void)ctx;
    pad(g.pin_cs, 0);
    g.t_data = at + mm_rp2350_us_to_cycles(1u);
    g.t_end = g.t_data + ((mm_u64)g.n_frame * 8u * hz + g.spi_hz - 1u) / g.spi_hz;
    mm_rp2350_pio_wave((1ull << g.pin_sck) | (1ull << g.pin_mosi), spi_wave, 0, at, g.t_end + 1u);
    mm_rp2350_ev_arm(&g.ev_cs_high, g.t_end + mm_rp2350_us_to_cycles(1u));
    mm_rp2350_ev_arm(&g.ev_beat, at + mm_rp2350_us_to_cycles(200u));
}

/* keeps the emulator's steps short while the PIO samples the waveform */
static void on_beat(void *ctx, mm_u64 at)
{
    (void)ctx;
    if (g.sending && at < g.t_end) mm_rp2350_ev_arm(&g.ev_beat, at + mm_rp2350_us_to_cycles(200u));
}

static void on_cs_high(void *ctx, mm_u64 at)
{
    (void)ctx;
    pad(g.pin_cs, 1);
    mm_rp2350_ev_arm(&g.ev_idle, at + mm_rp2350_us_to_cycles(1u));
}

static void on_idle(void *ctx, mm_u64 at)
{
    (void)ctx;
    pad(g.pin_active, 1);
    mm_rp2350_pio_wave(0u, 0, 0, 0u, 0u);
    g.sending = MM_FALSE;
    g.n_frames++;
    logf_head("FRAME");
    fprintf(g.log, " sent: %u bytes in %llu us at %llu Hz\n", (unsigned)g.n_frame,
            (unsigned long long)to_us(at - g.t_data), (unsigned long long)g.spi_hz);
    fflush(g.log);
}

static mm_bool frame_fill(const char *pattern, char *err, size_t err_len)
{
    mm_u32 n = g.frame_len ? g.frame_len : FRAME_BYTES;
    mm_u32 i;
    if (n > MAX_FRAME) n = MAX_FRAME;
    memset(g.frame, 0, sizeof(g.frame));
    if (strcmp(pattern, "index") == 0) {
        for (i = 0; i < n; ++i) g.frame[i] = (mm_u8)i;
    } else if (strcmp(pattern, "gradient") == 0 || strcmp(pattern, "checker") == 0) {
        mm_bool grad = pattern[0] == 'g';
        for (i = 0; i < n; ++i) {
            mm_u32 x = i % FRAME_W, y = i / FRAME_W;
            if (x >= 256u) continue; /* the row's padding */
            g.frame[i] = grad ? (mm_u8)x : ((((x / 8u) + (y / 8u)) & 1u) ? 0xffu : 0x00u);
        }
    } else if (strncmp(pattern, "fill:", 5) == 0) {
        memset(g.frame, (int)strtol(pattern + 5, 0, 0), n);
    } else if (strncmp(pattern, "file:", 5) == 0) {
        FILE *f = fopen(pattern + 5, "rb");
        unsigned w = 0, h = 0, maxv = 0, x, y;
        if (f == 0 || fscanf(f, "P5 %u %u %u", &w, &h, &maxv) != 3 || fgetc(f) == EOF || (w != 256u && w != 258u) ||
            h != FRAME_H) {
            if (f != 0) fclose(f);
            snprintf(err, err_len, "host frame: a binary PGM, 256 or 258 x 144: %s", pattern + 5);
            return MM_FALSE;
        }
        for (y = 0; y < h; ++y) {
            for (x = 0; x < w; ++x) {
                int c = fgetc(f);
                if (x < FRAME_W && y * FRAME_W + x < n) g.frame[y * FRAME_W + x] = (mm_u8)(c < 0 ? 0 : c);
            }
        }
        fclose(f);
    } else {
        snprintf(err, err_len, "host frame: index, gradient, checker, fill:<v>, file:<pgm>");
        return MM_FALSE;
    }
    g.n_frame = n;
    return MM_TRUE;
}

mm_bool mm_rp2350_host_set(const char *name, const char *value, char *err, size_t err_len)
{
    static const enum cpustate k_reboot[] = {CS_REBOOT_REQ, CS_SHUTTING_DOWN, CS_RESTARTING};
    static const enum cpustate k_off[] = {CS_POWEROFF_REQ, CS_SHUTTING_DOWN, CS_POWERED_OFF};
    static const enum cpustate k_suspend[] = {CS_SUSPEND_REQ, CS_SUSPEND};
    mm_bool up;
    if (g.enabled <= 0) {
        snprintf(err, err_len, "host: the model is off (M33MU_HOST=1)");
        return MM_FALSE;
    }
    up = (g.phase == PH_KERNEL) ? MM_TRUE : MM_FALSE;
    logf_head("SET");
    fprintf(g.log, " %s %s\n", name, value);
    if (strcmp(name, "hang") == 0) {
        g.hang = strcmp(value, "bootloader") == 0 ? HANG_BOOTLOADER : strcmp(value, "kernel") == 0 ? HANG_KERNEL : HANG_NONE;
    } else if (strcmp(name, "handover") == 0) {
        if (strcmp(value, "pivot") == 0) {
            g.handover = HO_PIVOT;
        } else if (strcmp(value, "kexec") == 0) {
            g.handover = HO_KEXEC;
        } else if (strcmp(value, "none") == 0) {
            g.handover = HO_NONE;
        } else {
            snprintf(err, err_len, "host: handover none|pivot|kexec");
            return MM_FALSE;
        }
    } else if (strcmp(name, "kernel_ms") == 0) {
        g.kernel_ms = (mm_u32)strtoul(value, 0, 0);
    } else if (strcmp(name, "online_ms") == 0) {
        g.online_ms = (mm_u32)strtoul(value, 0, 0);
    } else if (strcmp(name, "micbias") == 0) {
        g.micbias_mv = atoi(value);
        micbias(g.phase == PH_KERNEL ? MM_TRUE : MM_FALSE);
    } else if (strcmp(name, "frame") == 0) {
        if (!up) goto not_up;
        if (g.sending) {
            snprintf(err, err_len, "host frame: a frame is still being sent");
            return MM_FALSE;
        }
        if (!frame_fill(value, err, err_len)) return MM_FALSE;
        g.sending = MM_TRUE;
        pad(g.pin_active, 0); /* fo_begin_frame */
        mm_rp2350_ev_arm_us(&g.ev_cs_low, 2u);
    } else if (strcmp(name, "frame_len") == 0) {
        g.frame_len = (mm_u32)strtoul(value, 0, 0);
    } else if (strcmp(name, "spi_hz") == 0) {
        g.spi_hz = strtoull(value, 0, 0);
        if (g.spi_hz == 0u) g.spi_hz = 33000000u;
    } else if (strcmp(name, "state") == 0) {
        if (!g.bound) goto not_up;
        set_cpustate((enum cpustate)(atoi(value) % CS_COUNT));
    } else if (strcmp(name, "suspend") == 0) {
        if (!up) goto not_up;
        start_seq(k_suspend, 2, PH_SUSPENDED, PH_SUSPENDED);
    } else if (strcmp(name, "resume") == 0) {
        if (g.phase != PH_SUSPENDED) goto not_up;
        resume("by itself");
    } else if (strcmp(name, "reboot") == 0) {
        if (!up) goto not_up;
        g.handover_done = MM_FALSE;
        start_seq(k_reboot, 3, PH_GOING_DOWN, PH_BOOT);
    } else if (strcmp(name, "poweroff") == 0) {
        if (!up) goto not_up;
        start_seq(k_off, 3, PH_GOING_DOWN, PH_DOWN);
    } else if (strcmp(name, "crash") == 0) {
        if (!g.powered) goto not_up;
        cancel_all();
        g.bound = MM_FALSE;
        set_phase(PH_CRASHED);
    } else {
        snprintf(err, err_len, "host: inputs are hang, handover, kernel_ms, online_ms, micbias, state, suspend, "
                               "resume, reboot, poweroff, crash, frame, frame_len, spi_hz");
        return MM_FALSE;
    }
    fflush(g.log);
    return MM_TRUE;
not_up:
    snprintf(err, err_len, "host %s: not in a state for it (%s)", name, k_phase[g.phase]);
    return MM_FALSE;
}

mm_bool mm_rp2350_host_state(char *out, size_t out_len)
{
    if (g.enabled <= 0) return MM_FALSE;
    snprintf(out, out_len,
             "phase %s\ncpustate %s\nbound %d\nirqs %llu\nmain 0x%04x\ninput 0x%04x\nsystem 0x%04x\nbtns 0x%04x\n"
             "touch %u %u %u\nheadset 0x%04x\nswbtns 0x%04x\nnacks %llu\nresets %llu\nframes %llu\nsending %d\n",
             k_phase[g.phase], k_cs[g.cs], g.bound ? 1 : 0, (unsigned long long)g.n_irqs, (unsigned)g.last_main,
             (unsigned)g.last_sub[0], (unsigned)g.last_sub[2], (unsigned)g.btns, (unsigned)g.touch[0],
             (unsigned)g.touch[1], (unsigned)g.touch[2], (unsigned)g.headset, (unsigned)g.swbtns,
             (unsigned long long)g.n_nacks, (unsigned long long)g.n_resets, (unsigned long long)g.n_frames,
             g.sending ? 1 : 0);
    return MM_TRUE;
}

void mm_rp2350_host_attach(void)
{
    const char *v;
    if (g.decided) return;
    g.decided = MM_TRUE;
    v = getenv("M33MU_HOST");
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    v = getenv("M33MU_HOST_LOG");
    if (v != 0 && v[0] != '\0' && strcmp(v, "-") != 0) g.log = fopen(v, "w");
    if (g.log == 0) g.log = stdout;
    g.kernel_ms = 2000u;
    g.online_ms = 2000u;
    g.int_pin = BOARD_GPIO_CPU_INTN;
    if ((v = getenv("M33MU_HOST_KERNEL_MS")) != 0 && v[0] != '\0') g.kernel_ms = (mm_u32)strtoul(v, 0, 0);
    if ((v = getenv("M33MU_HOST_ONLINE_MS")) != 0 && v[0] != '\0') g.online_ms = (mm_u32)strtoul(v, 0, 0);
    if ((v = getenv("M33MU_HOST_INT")) != 0 && v[0] != '\0') g.int_pin = (int)strtol(v, 0, 0);
    g.pin_cs = BOARD_GPIO_CPU_SPI_CS;
    g.pin_sck = BOARD_GPIO_CPU_SPI_SCK;
    g.pin_mosi = BOARD_GPIO_CPU_SPI_MOSI;
    g.pin_active = BOARD_GPIO_CPU_SPI_ACTIVE;
    g.spi_hz = 33000000u;
    if ((v = getenv("M33MU_HOST_SPI")) != 0 && v[0] != '\0') {
        int p[4] = {BOARD_GPIO_CPU_SPI_CS, BOARD_GPIO_CPU_SPI_SCK, BOARD_GPIO_CPU_SPI_MOSI, BOARD_GPIO_CPU_SPI_ACTIVE};
        char *end;
        int k;
        for (k = 0; k < 4; ++k) {
            p[k] = (int)strtol(v, &end, 0);
            if (*end != ',') break;
            v = end + 1;
        }
        g.pin_cs = p[0];
        g.pin_sck = p[1];
        g.pin_mosi = p[2];
        g.pin_active = p[3];
    }
    if (!mm_rp2350_i2c1_master_enabled()) {
        printf("[HOST] needs the live I2C1 master (M33MU_I2C1_MASTER=live); off\n");
        g.enabled = 0;
        return;
    }
    if (!mm_rp2350_pcal6416_listen(BOARD_EXP_MAIN, on_expander, 0)) {
        printf("[HOST] needs the Main Expander model (M33MU_PCAL6416_MAIN); off\n");
        g.enabled = 0;
        return;
    }
    mm_rp2350_ev_init(&g.ev_probe, on_probe, 0);
    mm_rp2350_ev_init(&g.ev_online, on_online, 0);
    mm_rp2350_ev_init(&g.ev_step, on_step, 0);
    mm_rp2350_ev_init(&g.ev_poll, on_poll, 0);
    mm_rp2350_ev_init(&g.ev_cs_low, on_cs_low, 0);
    mm_rp2350_ev_init(&g.ev_cs_high, on_cs_high, 0);
    mm_rp2350_ev_init(&g.ev_idle, on_idle, 0);
    mm_rp2350_ev_init(&g.ev_beat, on_beat, 0);
    mm_rp2350_i2c1_master_listen(on_result, 0);
    if (g.int_pin >= 0 && g.int_pin < 48) mm_rp2350_pads_watch(1ull << g.int_pin, int_changed, 0);
    else g.int_pin = -1;
    fprintf(g.log, "# host CPU (emulated, not silicon): flipper-one-mcu driver on I2C1, CPU_INTn GPIO%d; "
                   "t_us = emulated time since reset\n", g.int_pin);
    on_expander(0, mm_rp2350_now_cycles(), mm_rp2350_pcal6416_driven_high(BOARD_EXP_MAIN));
    fflush(g.log);
    printf("[HOST] host CPU model on\n");
}

void mm_rp2350_host_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[HOST] phase=%s cpustate=%s irqs=%llu writes=%llu nacks=%llu resets=%llu\n", k_phase[g.phase],
            k_cs[g.cs], (unsigned long long)g.n_irqs, (unsigned long long)g.n_writes,
            (unsigned long long)g.n_nacks, (unsigned long long)g.n_resets);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}

int mm_rp2350_host_monitor(const char *args, char *out, size_t out_len)
{
    char name[16], value[32];
    int n;
    while (*args == ' ') args++;
    if (*args == '\0') {
        if (mm_rp2350_host_state(out, out_len)) return 1;
        snprintf(out, out_len, "host: the model is off (M33MU_HOST=1)");
        return -1;
    }
    value[0] = '\0';
    n = sscanf(args, "%15s %31s", name, value);
    if (n < 1) {
        snprintf(out, out_len, "host [<input> [<value>]]");
        return -1;
    }
    if (!mm_rp2350_host_set(name, value, out, out_len)) return -1;
    out[0] = '\0';
    return 1;
}
