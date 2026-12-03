/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * A USB host for the RP2350 USB device controller model (rp2350_usb.c): the
 * PC at the other end of the Flipper One's main Type-C cable, for tests.  It
 * drives the controller through the same device ops the Linux gadget backend
 * (src/m33mu/usbdev.c) uses, so nothing on the machine running the emulator
 * needs USB.
 *
 * The line: the device is on the bus while the PC is plugged into the main
 * Type-C (`usb attach 1` plugs it into the cable model, rp2350_typec.c, as a
 * source; another partner there, or none, has no USB host),
 * the main Type-C's USB 2.0 pins are switched to the MCU (USB2.0_SEL, Main
 * Expander P1_0, low; high hands them to the RK3576) and the firmware has its
 * pull-up on.  100 ms after the device appears the host resets the bus and
 * enumerates it as Linux does: GET_DESCRIPTOR device (64), SET_ADDRESS,
 * device (18), configuration (9, then all of it), the language and the
 * manufacturer, product and serial strings, SET_CONFIGURATION 1.  If it
 * finds a CDC ACM function it sends SET_LINE_CODING (115200 8N1) and
 * SET_CONTROL_LINE_STATE (DTR and RTS), then moves bytes over its bulk
 * endpoints: what a test writes goes out in packets of the endpoint's size,
 * what the device sends is kept for `usb read`.
 *
 * Transactions: a step is tried when the firmware arms a buffer (the
 * controller model calls mm_rp2350_usbhost_kick) and otherwise every 100 us
 * while one is pending; a NAK (no buffer armed) waits.  A control transfer
 * that does not finish in 500 ms fails enumeration (logged).  Not modelled:
 * low/high speed, frames and their timing, data toggles, STALL handshakes,
 * suspend/resume, other classes than CDC ACM, more than one device.
 *
 * Environment:
 *   M33MU_USBHOST=1           enable (default: off)
 *   M33MU_USBHOST_ATTACH=1    the PC is plugged in from the start (default 0)
 *   M33MU_USBHOST_LOG=<file>  log ("-" or unset: stdout)
 * Monitor (`usb ...`):
 *   usb                       the state: line, enumeration, descriptors
 *   usb attach 0|1            plug the PC into the main Type-C, or pull it
 *   usb dtr 0|1               SET_CONTROL_LINE_STATE with DTR (and RTS)
 *   usb reset                 a bus reset: enumeration starts over
 *   usb write <hex>           bytes to the device's CDC OUT endpoint
 *   usb read                  "usb <bytes still pending> <hex>" (as uart read)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_usbhost.h"
#include "rp2350/rp2350_board.h"
#include "rp2350/rp2350_i2c_dev.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_pcal6416.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_timers.h"
#include "rp2350/rp2350_typec.h"

#define BIT_USB2_SEL BOARD_BIT(BOARD_MAIN_USB2_0_SEL)
#define RETRY_US 100u
#define STEP_US 10u
#define CTRL_TIMEOUT_US 500000u
#define RX_MAX 65536u
#define TX_MAX 16384u
#define DESC_MAX 1024u

enum state { S_OFF, S_DEBOUNCE, S_ENUM, S_CONFIGURED, S_FAILED };
static const char *const k_state[] = {"detached", "debounce", "enumerating", "configured", "failed"};

enum stage { C_IDLE, C_SETUP, C_DATA_IN, C_DATA_OUT, C_STATUS_OUT, C_STATUS_IN };

/* the enumeration, one control transfer per step */
enum step {
    E_DEV64, E_ADDR, E_DEV18, E_CFG9, E_CFG, E_LANG, E_MANUF, E_PRODUCT, E_SERIAL, E_SETCFG, E_LINECODING, E_LINESTATE,
    E_DONE
};

static struct {
    int enabled;
    mm_bool decided;
    mm_bool exp_listening, exp_wanted;
    FILE *log;
    const struct mm_usbdev_ops *ops;
    void *dev;
    mm_bool cable, sel_mcu, pullup;
    enum state state;
    struct mm_rp2350_ev ev;
    /* control transfer */
    enum stage stage;
    mm_u8 setup[8];
    mm_u8 buf[DESC_MAX];
    mm_u32 want, got, sent;
    mm_u64 deadline;
    enum step step;
    /* what enumeration found */
    mm_u8 dev_desc[18];
    mm_u8 cfg[DESC_MAX];
    mm_u32 cfg_len;
    mm_u16 lang;
    char manuf[64], product[64], serial[64];
    int comm_itf, ep_in, ep_out, ep_notif;
    mm_u32 mps_in, mps_out;
    mm_bool dtr;
    mm_bool line_state_pending;
    /* CDC data */
    mm_u8 rx[RX_MAX];
    mm_u32 rx_len;
    mm_u8 tx[TX_MAX];
    mm_u32 tx_len;
    char error[128];
    mm_u64 n_enums, n_rx, n_tx, n_naks;
} g;

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    return per_us ? cycles / per_us : cycles;
}

static void logf_head(const char *what)
{
    fprintf(g.log, "t_us=%-10llu %-7s", (unsigned long long)to_us(mm_rp2350_now_cycles()), what);
}

static void soon(mm_u32 us)
{
    mm_rp2350_ev_arm_us(&g.ev, us);
}

static mm_bool line_up(void)
{
    return g.cable && g.sel_mcu && g.pullup;
}

static void fail(const char *why)
{
    g.state = S_FAILED;
    g.stage = C_IDLE;
    snprintf(g.error, sizeof(g.error), "%s", why);
    logf_head("FAILED");
    fprintf(g.log, " %s\n", why);
    fflush(g.log);
}

static void control(mm_u8 type, mm_u8 req, mm_u16 value, mm_u16 index, mm_u16 len, const mm_u8 *out)
{
    g.setup[0] = type;
    g.setup[1] = req;
    g.setup[2] = (mm_u8)value;
    g.setup[3] = (mm_u8)(value >> 8);
    g.setup[4] = (mm_u8)index;
    g.setup[5] = (mm_u8)(index >> 8);
    g.setup[6] = (mm_u8)len;
    g.setup[7] = (mm_u8)(len >> 8);
    g.want = len;
    g.got = g.sent = 0u;
    if (out != 0 && len != 0u) memcpy(g.buf, out, len);
    g.stage = C_SETUP;
    g.deadline = mm_rp2350_now_cycles() + mm_rp2350_us_to_cycles(CTRL_TIMEOUT_US);
    soon(STEP_US);
}

static void get_desc(mm_u8 type, mm_u8 idx, mm_u16 lang, mm_u16 len)
{
    control(0x80u, 6u, (mm_u16)((type << 8) | idx), lang, len, 0);
}

static void string_to(char *dst, size_t n)
{
    mm_u32 i, k = 0;
    for (i = 2; i + 1 < g.got && k + 1 < n; i += 2) dst[k++] = (g.buf[i + 1] == 0 && g.buf[i] >= 0x20) ? (char)g.buf[i] : '?';
    dst[k] = '\0';
}

/* the CDC ACM function: the communications interface and the data endpoints */
static void parse_cfg(void)
{
    mm_u32 i = 0;
    int itf_class = -1, itf_num = -1;
    g.comm_itf = g.ep_in = g.ep_out = g.ep_notif = -1;
    while (i + 2u <= g.cfg_len && g.cfg[i] >= 2u) {
        mm_u8 len = g.cfg[i], type = g.cfg[i + 1u];
        if (type == 4u && i + 6u <= g.cfg_len) { /* interface */
            itf_num = g.cfg[i + 2u];
            itf_class = g.cfg[i + 5u];
            if (itf_class == 2 && g.comm_itf < 0) g.comm_itf = itf_num;
        } else if (type == 5u && i + 6u <= g.cfg_len) { /* endpoint */
            mm_u8 addr = g.cfg[i + 2u], attr = g.cfg[i + 3u];
            mm_u32 mps = (mm_u32)(g.cfg[i + 4u] | (g.cfg[i + 5u] << 8)) & 0x7ffu;
            if (itf_class == 2 && (attr & 3u) == 3u) g.ep_notif = addr & 0xfu;
            if (itf_class == 10 && (attr & 3u) == 2u) {
                if (addr & 0x80u) {
                    g.ep_in = addr & 0xfu;
                    g.mps_in = mps;
                } else {
                    g.ep_out = addr & 0xfu;
                    g.mps_out = mps;
                }
            }
        }
        i += len;
    }
}

static void next_step(void);

static void step_done(void)
{
    switch (g.step) {
    case E_DEV64:
        logf_head("ENUM");
        fprintf(g.log, " device descriptor: %u bytes, bMaxPacketSize0 %u\n", (unsigned)g.got,
                g.got >= 8u ? (unsigned)g.buf[7] : 0u);
        break;
    case E_DEV18:
        memcpy(g.dev_desc, g.buf, sizeof(g.dev_desc));
        logf_head("ENUM");
        fprintf(g.log, " VID %04x PID %04x bcdDevice %04x, %u configuration(s)\n",
                (unsigned)(g.buf[8] | (g.buf[9] << 8)), (unsigned)(g.buf[10] | (g.buf[11] << 8)),
                (unsigned)(g.buf[12] | (g.buf[13] << 8)), (unsigned)g.buf[17]);
        break;
    case E_CFG9:
        g.cfg_len = (mm_u32)(g.buf[2] | (g.buf[3] << 8));
        if (g.cfg_len > DESC_MAX) g.cfg_len = DESC_MAX;
        break;
    case E_CFG:
        memcpy(g.cfg, g.buf, g.got);
        g.cfg_len = g.got;
        parse_cfg();
        logf_head("ENUM");
        fprintf(g.log, " configuration: %u bytes; CDC ACM: interface %d, IN ep%d (%u), OUT ep%d (%u), notify ep%d\n",
                (unsigned)g.cfg_len, g.comm_itf, g.ep_in, (unsigned)g.mps_in, g.ep_out, (unsigned)g.mps_out, g.ep_notif);
        break;
    case E_LANG:
        g.lang = g.got >= 4u ? (mm_u16)(g.buf[2] | (g.buf[3] << 8)) : 0x0409u;
        break;
    case E_MANUF: string_to(g.manuf, sizeof(g.manuf)); break;
    case E_PRODUCT: string_to(g.product, sizeof(g.product)); break;
    case E_SERIAL:
        string_to(g.serial, sizeof(g.serial));
        logf_head("ENUM");
        fprintf(g.log, " strings: \"%s\" \"%s\" \"%s\"\n", g.manuf, g.product, g.serial);
        break;
    case E_SETCFG:
        logf_head("ENUM");
        fprintf(g.log, " configured\n");
        break;
    default:
        break;
    }
    fflush(g.log);
    g.stage = C_IDLE;
    if (g.step == E_LINESTATE && g.state == S_CONFIGURED) {
        g.line_state_pending = MM_FALSE;
        logf_head("CDC");
        fprintf(g.log, " DTR %d\n", g.dtr ? 1 : 0);
        fflush(g.log);
        soon(STEP_US);
        return;
    }
    g.step = (enum step)(g.step + 1);
    next_step();
}

static void next_step(void)
{
    static const mm_u8 k_lc[7] = {0x00, 0xc2, 0x01, 0x00, 0, 0, 8};
    switch (g.step) {
    case E_DEV64: get_desc(1u, 0u, 0u, 64u); break;
    case E_ADDR: control(0x00u, 5u, 5u, 0u, 0u, 0); break;
    case E_DEV18: get_desc(1u, 0u, 0u, 18u); break;
    case E_CFG9: get_desc(2u, 0u, 0u, 9u); break;
    case E_CFG: get_desc(2u, 0u, 0u, (mm_u16)g.cfg_len); break;
    case E_LANG: get_desc(3u, 0u, 0u, 255u); break;
    case E_MANUF:
        if (g.dev_desc[14] == 0u) { g.step = E_PRODUCT; next_step(); return; }
        get_desc(3u, g.dev_desc[14], g.lang, 255u);
        break;
    case E_PRODUCT:
        if (g.dev_desc[15] == 0u) { g.step = E_SERIAL; next_step(); return; }
        get_desc(3u, g.dev_desc[15], g.lang, 255u);
        break;
    case E_SERIAL:
        if (g.dev_desc[16] == 0u) { g.step = E_SETCFG; next_step(); return; }
        get_desc(3u, g.dev_desc[16], g.lang, 255u);
        break;
    case E_SETCFG: control(0x00u, 9u, 1u, 0u, 0u, 0); break;
    case E_LINECODING:
        if (g.comm_itf < 0) { g.step = E_DONE; next_step(); return; }
        control(0x21u, 0x20u, 0u, (mm_u16)g.comm_itf, 7u, k_lc);
        break;
    case E_LINESTATE:
        control(0x21u, 0x22u, g.dtr ? 3u : 0u, (mm_u16)g.comm_itf, 0u, 0);
        break;
    case E_DONE:
    default:
        g.state = S_CONFIGURED;
        g.n_enums++;
        logf_head("READY");
        fprintf(g.log, " %s\n", g.comm_itf >= 0 ? "CDC ACM up" : "no CDC ACM function");
        fflush(g.log);
        soon(STEP_US);
        break;
    }
}

/* one try of the control transfer's current stage */
static void control_step(void)
{
    mm_u32 len;
    mm_u8 zlp[1] = {0};
    switch (g.stage) {
    case C_SETUP:
        if (!g.ops->ep_out(g.dev, 0, g.setup, 8u, MM_TRUE)) break;
        g.stage = (g.setup[0] & 0x80u) ? C_DATA_IN : (g.want != 0u ? C_DATA_OUT : C_STATUS_IN);
        soon(STEP_US);
        return;
    case C_DATA_IN:
        len = 64u;
        if (g.got + len > DESC_MAX) len = DESC_MAX - g.got;
        if (!g.ops->ep_in(g.dev, 0, g.buf + g.got, &len)) break;
        g.got += len;
        if (len < 64u || g.got >= g.want) g.stage = C_STATUS_OUT;
        soon(STEP_US);
        return;
    case C_DATA_OUT:
        len = g.want - g.sent;
        if (len > 64u) len = 64u;
        if (!g.ops->ep_out(g.dev, 0, g.buf + g.sent, len, MM_FALSE)) break;
        g.sent += len;
        if (g.sent >= g.want) g.stage = C_STATUS_IN;
        soon(STEP_US);
        return;
    case C_STATUS_OUT:
        if (!g.ops->ep_out(g.dev, 0, zlp, 0u, MM_FALSE)) break;
        step_done();
        return;
    case C_STATUS_IN:
        len = 0u;
        if (!g.ops->ep_in(g.dev, 0, zlp, &len)) {
            len = sizeof(zlp);
            break;
        }
        step_done();
        return;
    default:
        return;
    }
    g.n_naks++;
    if (mm_rp2350_now_cycles() > g.deadline) {
        char why[96];
        snprintf(why, sizeof(why), "control transfer %02x %02x %02x%02x: no answer in %u ms (stage %d)",
                 (unsigned)g.setup[0], (unsigned)g.setup[1], (unsigned)g.setup[3], (unsigned)g.setup[2],
                 (unsigned)(CTRL_TIMEOUT_US / 1000u), (int)g.stage);
        fail(why);
        return;
    }
    soon(RETRY_US);
}

/* bulk traffic of a configured CDC ACM device; MM_TRUE if something moved */
static mm_bool bulk_step(void)
{
    mm_bool moved = MM_FALSE;
    int k;
    if (g.ep_in >= 0) {
        for (k = 0; k < 19; ++k) { /* a full-speed frame's worth */
            mm_u8 pkt[1024];
            mm_u32 len = g.mps_in ? g.mps_in : 64u;
            if (!g.ops->ep_in(g.dev, g.ep_in, pkt, &len)) break;
            if (g.rx_len + len > RX_MAX) len = RX_MAX - g.rx_len;
            memcpy(g.rx + g.rx_len, pkt, len);
            g.rx_len += len;
            g.n_rx += len;
            moved = MM_TRUE;
        }
    }
    while (g.ep_out >= 0 && g.tx_len > 0u) {
        mm_u32 len = g.tx_len, mps = g.mps_out ? g.mps_out : 64u;
        if (len > mps) len = mps;
        if (!g.ops->ep_out(g.dev, g.ep_out, g.tx, len, MM_FALSE)) break;
        memmove(g.tx, g.tx + len, g.tx_len - len);
        g.tx_len -= len;
        g.n_tx += len;
        moved = MM_TRUE;
    }
    return moved;
}

static void on_ev(void *ctx, mm_u64 at)
{
    (void)ctx;
    (void)at;
    switch (g.state) {
    case S_DEBOUNCE:
        logf_head("RESET");
        fprintf(g.log, " bus reset, enumerating\n");
        fflush(g.log);
        g.ops->bus_reset(g.dev);
        g.state = S_ENUM;
        g.step = E_DEV64;
        g.cfg_len = 0u;
        g.error[0] = '\0';
        g.rx_len = 0u;
        mm_rp2350_ev_arm_us(&g.ev, 10000u); /* reset recovery */
        g.stage = C_IDLE;
        return;
    case S_ENUM:
        if (g.stage == C_IDLE) next_step();
        else control_step();
        return;
    case S_CONFIGURED:
        if (g.stage != C_IDLE) {
            control_step();
            return;
        }
        if (g.line_state_pending) {
            g.step = E_LINESTATE;
            next_step();
            return;
        }
        if (bulk_step() || g.tx_len > 0u) soon(g.tx_len > 0u ? RETRY_US : STEP_US);
        return;
    default:
        return;
    }
}

static void line_changed(const char *why)
{
    mm_bool up = line_up();
    mm_bool was = g.state != S_OFF;
    if (up == was) return;
    logf_head("LINE");
    fprintf(g.log, " %s: device %s\n", why, up ? "on the bus" : "gone");
    fflush(g.log);
    mm_rp2350_ev_cancel(&g.ev);
    g.stage = C_IDLE;
    if (up) {
        g.state = S_DEBOUNCE;
        mm_rp2350_ev_arm_us(&g.ev, 100000u);
    } else {
        g.state = S_OFF;
    }
}

void mm_rp2350_usbhost_pullup(mm_bool on)
{
    if (g.enabled <= 0 || on == g.pullup) return;
    g.pullup = on;
    line_changed(on ? "pull-up on" : "pull-up off");
}

void mm_rp2350_usbhost_kick(void)
{
    if (g.enabled <= 0) return;
    if (g.state == S_ENUM || g.state == S_CONFIGURED) soon(1u);
}

static void listen_expander(void);

/* the main Type-C: a USB host is at the far end or not */
static void on_typec(void *ctx, mm_u64 t)
{
    mm_bool in = mm_typec_partner_host();
    (void)ctx;
    (void)t;
    if (in == g.cable) return;
    g.cable = in;
    line_changed(in ? "PC plugged in" : "PC pulled out");
}

static void on_expander(void *ctx, mm_u64 t, mm_u16 high)
{
    mm_bool mcu = (high & BIT_USB2_SEL) == 0u ? MM_TRUE : MM_FALSE;
    (void)ctx;
    (void)t;
    if (mcu == g.sel_mcu) return;
    g.sel_mcu = mcu;
    line_changed(mcu ? "USB2.0_SEL to the MCU" : "USB2.0_SEL to the CPU");
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

int mm_rp2350_usbhost_monitor(const char *args, char *out, size_t out_len)
{
    char verb[16];
    const char *rest;
    if (g.enabled <= 0) {
        snprintf(out, out_len, "usb: the host model is off (M33MU_USBHOST=1)");
        return -1;
    }
    while (*args == ' ') args++;
    if (*args == '\0') {
        snprintf(out, out_len,
                 "state %s\ncable %d\nsel_mcu %d\npullup %d\nvid %04x\npid %04x\nmanufacturer %s\nproduct %s\n"
                 "serial %s\ncdc %d\ndtr %d\nenumerations %llu\nrx_pending %u\ntx_pending %u\nerror %s\n",
                 k_state[g.state], g.cable, g.sel_mcu, g.pullup, (unsigned)(g.dev_desc[8] | (g.dev_desc[9] << 8)),
                 (unsigned)(g.dev_desc[10] | (g.dev_desc[11] << 8)), g.manuf, g.product, g.serial,
                 g.comm_itf >= 0 ? 1 : 0, g.dtr, (unsigned long long)g.n_enums, (unsigned)g.rx_len,
                 (unsigned)g.tx_len, g.error[0] ? g.error : "-");
        return 1;
    }
    if (sscanf(args, "%15s", verb) != 1) return -1;
    rest = args + strlen(verb);
    while (*rest == ' ') rest++;
    out[0] = '\0';
    if (strcmp(verb, "attach") == 0) {
        mm_typec_plug_host(mm_rp2350_now_cycles(), atoi(rest) != 0 ? MM_TRUE : MM_FALSE);
        return 1;
    }
    if (strcmp(verb, "dtr") == 0) {
        g.dtr = atoi(rest) != 0 ? MM_TRUE : MM_FALSE;
        if (g.state == S_CONFIGURED && g.comm_itf >= 0) {
            g.line_state_pending = MM_TRUE;
            soon(STEP_US);
        }
        return 1;
    }
    if (strcmp(verb, "reset") == 0) {
        if (g.state == S_OFF) {
            snprintf(out, out_len, "usb reset: no device on the bus");
            return -1;
        }
        g.state = S_DEBOUNCE;
        g.stage = C_IDLE;
        mm_rp2350_ev_arm_us(&g.ev, 1u);
        return 1;
    }
    if (strcmp(verb, "write") == 0) {
        while (rest[0] != '\0' && rest[1] != '\0' && g.tx_len < TX_MAX) {
            int hi = hexval(rest[0]), lo = hexval(rest[1]);
            if (hi < 0 || lo < 0) break;
            g.tx[g.tx_len++] = (mm_u8)((hi << 4) | lo);
            rest += 2;
        }
        if (g.state == S_CONFIGURED) soon(STEP_US);
        return 1;
    }
    if (strcmp(verb, "read") == 0) {
        mm_u32 n = g.rx_len > 256u ? 256u : g.rx_len, i;
        size_t pos = (size_t)snprintf(out, out_len, "usb %u ", (unsigned)(g.rx_len - n));
        for (i = 0; i < n && pos + 3u < out_len; ++i) pos += (size_t)snprintf(out + pos, out_len - pos, "%02x", g.rx[i]);
        snprintf(out + pos, out_len - pos, "%s\n", n == 0u ? "-" : "");
        memmove(g.rx, g.rx + n, g.rx_len - n);
        g.rx_len -= n;
        if (n != 0u && g.state == S_CONFIGURED) soon(STEP_US); /* room again */
        return 1;
    }
    snprintf(out, out_len, "usb [attach 0|1 | dtr 0|1 | reset | write <hex> | read]");
    return -1;
}

void mm_rp2350_usbhost_attach(const struct mm_usbdev_ops *ops, void *opaque)
{
    const char *v;
    if (g.decided) return;
    g.decided = MM_TRUE;
    v = getenv("M33MU_USBHOST");
    g.enabled = (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) ? 1 : 0;
    if (!g.enabled) return;
    v = getenv("M33MU_USBHOST_LOG");
    if (v != 0 && v[0] != '\0' && strcmp(v, "-") != 0) g.log = fopen(v, "w");
    if (g.log == 0) g.log = stdout;
    g.ops = ops;
    g.dev = opaque;
    g.dtr = MM_TRUE;
    g.comm_itf = g.ep_in = g.ep_out = g.ep_notif = -1;
    g.sel_mcu = MM_TRUE;
    mm_rp2350_ev_init(&g.ev, on_ev, 0);
    listen_expander();
    mm_typec_listen(on_typec, 0);
    fprintf(g.log, "# USB host (emulated): the PC on the main Type-C; t_us = emulated time since reset\n");
    fflush(g.log);
    printf("[USBHOST] USB host model on\n");
    v = getenv("M33MU_USBHOST_ATTACH");
    if (v != 0 && v[0] != '\0' && strcmp(v, "0") != 0) mm_typec_plug_host(mm_rp2350_now_cycles(), MM_TRUE);
}

/* USB2.0_SEL: the expander model and this one attach in either order */
static void listen_expander(void)
{
    if (g.enabled <= 0 || !g.exp_wanted || g.exp_listening) return;
    if (mm_rp2350_pcal6416_listen(BOARD_EXP_MAIN, on_expander, 0)) {
        g.exp_listening = MM_TRUE;
        on_expander(0, mm_rp2350_now_cycles(), mm_rp2350_pcal6416_driven_high(BOARD_EXP_MAIN));
    }
}

void mm_rp2350_usbhost_attach_expander(void)
{
    g.exp_wanted = MM_TRUE;
    listen_expander();
}

void mm_rp2350_usbhost_stats(void)
{
    if (g.enabled <= 0) return;
    fprintf(stderr, "[USBHOST] state=%s enumerations=%llu rx=%llu tx=%llu naks=%llu\n", k_state[g.state],
            (unsigned long long)g.n_enums, (unsigned long long)g.n_rx, (unsigned long long)g.n_tx,
            (unsigned long long)g.n_naks);
    if (g.log != 0 && g.log != stdout) fflush(g.log);
}
