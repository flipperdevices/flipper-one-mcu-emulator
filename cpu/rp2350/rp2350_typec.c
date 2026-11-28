/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * The USB-C cable and the partner on its far end, at the Type-C level: CC
 * terminations on both ends, the voltages they make, and what the partner
 * does about ours.  No USB PD yet.
 *
 * Partners (`set partner ...`):
 *   none   nothing plugged
 *   src    a source: Rp on its CC; once it has seen our Rd for tCCDebounce it
 *          turns VBUS on (after vbus_on_ms), and off as soon as Rd goes
 *   snk    a sink: Rd on its CC
 *   drp    a dual-role port: Rp and Rd in turn (drp_ms each); with Rp it stops
 *          on our Rd and goes on as a source, with Rd it stops on our Rp and
 *          stays a sink; it toggles again when that goes away
 *   ra     an e-marked cable with nothing on its far end: Ra on the VCONN pin
 *   audio  an audio adapter: Ra on both pins
 * The cable: `flip 1` puts the partner's CC on our CC2 (default CC1), the
 * other pin is the plug's VCONN pin; `emarker 1` puts Ra on it.
 * Settings: `rp default|1.5|3.0` (src and drp), `src_mv` (VBUS of a source,
 * 5000), `debounce_ms` (tCCDebounce, 150), `vbus_on_ms` (20), `drp_ms` (35).
 *
 * Voltages on our CC pins: a pull-up is a current source (80/180/330 uA) into
 * the other end's resistor (Rd 5.1 kOhm, Ra 1 kOhm); a pull-up into nothing
 * or into another pull-up reads 3.0 V; no pull-up reads 0.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_typec.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_vbus.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_timers.h"

#define MAX_LISTEN 4u
#define V_OPEN_MV 3000u

enum kind { P_NONE = 0, P_SRC, P_SNK, P_DRP, P_RA, P_AUDIO };
enum state { S_IDLE = 0, S_TOGGLING, S_ATTACH_WAIT, S_ATTACHED_SRC, S_ATTACHED_SNK };

static const char *const k_kind[] = {"none", "src", "snk", "drp", "ra", "audio"};
static const char *const k_term[] = {"open", "Rd", "Ra", "Rp-default", "Rp-1.5A", "Rp-3.0A"};

static struct {
    FILE *log;
    enum mm_typec_term local[2];
    enum kind kind;
    enum mm_typec_term rp;
    int flip;
    int emarker;
    mm_u32 src_mv;
    mm_u32 debounce_ms;
    mm_u32 vbus_on_ms;
    mm_u32 drp_ms;
    enum state st;
    mm_bool drp_rp; /* a DRP presenting Rp now */
    struct mm_rp2350_ev ev_debounce;
    struct mm_rp2350_ev ev_vbus;
    struct mm_rp2350_ev ev_toggle;
    mm_bool init;
    mm_typec_fn fn[MAX_LISTEN];
    void *ctx[MAX_LISTEN];
    mm_u32 n;
} g = {.rp = MM_TYPEC_RP_DEF, .src_mv = 5000u, .debounce_ms = 150u, .vbus_on_ms = 20u, .drp_ms = 35u};

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return cycles / per_us;
}

static void logf_t(mm_u64 t, const char *fmt, const char *a, const char *b)
{
    if (g.log == 0) return;
    fprintf(g.log, "t_us=%-10llu PARTNER ", (unsigned long long)to_us(t));
    fprintf(g.log, fmt, a, b);
    fputc('\n', g.log);
    fflush(g.log);
}

static mm_bool is_rp(enum mm_typec_term t)
{
    return (t == MM_TYPEC_RP_DEF || t == MM_TYPEC_RP_1A5 || t == MM_TYPEC_RP_3A0) ? MM_TRUE : MM_FALSE;
}

static mm_u32 rp_ua(enum mm_typec_term t)
{
    return t == MM_TYPEC_RP_3A0 ? 330u : t == MM_TYPEC_RP_1A5 ? 180u : t == MM_TYPEC_RP_DEF ? 80u : 0u;
}

/* our pin (0/1) the partner's CC is on */
static int partner_pin(void)
{
    return g.flip ? 1 : 0;
}

static enum mm_typec_term partner_cc(void)
{
    switch (g.kind) {
    case P_SRC: return g.rp;
    case P_SNK: return MM_TYPEC_RD;
    case P_DRP:
        if (g.st == S_ATTACH_WAIT || g.st == S_ATTACHED_SRC) return g.rp;
        if (g.st == S_ATTACHED_SNK) return MM_TYPEC_RD;
        return g.drp_rp ? g.rp : MM_TYPEC_RD;
    case P_AUDIO: return MM_TYPEC_RA;
    default: return MM_TYPEC_OPEN;
    }
}

enum mm_typec_term mm_typec_remote(int cc)
{
    int pin = cc - 1;
    if (pin < 0 || pin > 1 || g.kind == P_NONE) return MM_TYPEC_OPEN;
    if (pin == partner_pin()) return partner_cc();
    if (g.kind == P_AUDIO || g.kind == P_RA || g.emarker) return MM_TYPEC_RA;
    return MM_TYPEC_OPEN;
}

mm_u32 mm_typec_cc_mv(int cc)
{
    enum mm_typec_term a, b, up, down;
    int pin = cc - 1;
    if (pin < 0 || pin > 1) return 0u;
    a = g.local[pin];
    b = mm_typec_remote(cc);
    if (is_rp(a) && is_rp(b)) return V_OPEN_MV;
    if (is_rp(a)) { up = a; down = b; }
    else if (is_rp(b)) { up = b; down = a; }
    else return 0u;
    if (down == MM_TYPEC_RD) return rp_ua(up) * 51u / 10u;
    if (down == MM_TYPEC_RA) return rp_ua(up);
    return V_OPEN_MV;
}

static void notify(mm_u64 t)
{
    mm_u32 i;
    for (i = 0; i < g.n; i++) g.fn[i](g.ctx[i], t);
}

static void vbus_off(mm_u64 t)
{
    mm_rp2350_ev_cancel(&g.ev_vbus);
    if (mm_rp2350_vbus_source(MM_RP2350_VBUS_PARTNER) != 0u) {
        mm_rp2350_vbus_set_source(MM_RP2350_VBUS_PARTNER, 0u);
        logf_t(t, "VBUS off%s%s", "", "");
    }
}

static void set_state(mm_u64 t, enum state st, const char *why)
{
    static const char *const names[] = {"idle", "toggling", "attach wait", "attached as source",
                                        "attached as sink"};
    if (g.st == st) return;
    g.st = st;
    logf_t(t, "%s (%s)", names[st], why);
}

/* the partner looks at what we present on its CC pin */
static void evaluate(mm_u64 t)
{
    enum mm_typec_term ours = g.local[partner_pin()];
    mm_bool sees_rd = ours == MM_TYPEC_RD ? MM_TRUE : MM_FALSE;
    mm_bool sees_rp = is_rp(ours);
    enum mm_typec_term before = partner_cc();

    switch (g.kind) {
    case P_SRC:
        if (g.st == S_IDLE && sees_rd) {
            set_state(t, S_ATTACH_WAIT, "sees Rd");
            mm_rp2350_ev_arm(&g.ev_debounce, t + mm_rp2350_us_to_cycles((mm_u64)g.debounce_ms * 1000u));
        } else if (g.st != S_IDLE && !sees_rd) {
            mm_rp2350_ev_cancel(&g.ev_debounce);
            vbus_off(t);
            set_state(t, S_IDLE, "Rd gone");
        }
        break;
    case P_DRP:
        if (g.st == S_TOGGLING && g.drp_rp && sees_rd) {
            mm_rp2350_ev_cancel(&g.ev_toggle);
            set_state(t, S_ATTACH_WAIT, "sees Rd while presenting Rp");
            mm_rp2350_ev_arm(&g.ev_debounce, t + mm_rp2350_us_to_cycles((mm_u64)g.debounce_ms * 1000u));
        } else if (g.st == S_TOGGLING && !g.drp_rp && sees_rp) {
            mm_rp2350_ev_cancel(&g.ev_toggle);
            set_state(t, S_ATTACHED_SNK, "sees Rp while presenting Rd");
        } else if ((g.st == S_ATTACH_WAIT || g.st == S_ATTACHED_SRC) && !sees_rd) {
            mm_rp2350_ev_cancel(&g.ev_debounce);
            vbus_off(t);
            set_state(t, S_TOGGLING, "Rd gone");
            mm_rp2350_ev_arm(&g.ev_toggle, t + mm_rp2350_us_to_cycles((mm_u64)g.drp_ms * 1000u));
        } else if (g.st == S_ATTACHED_SNK && !sees_rp) {
            set_state(t, S_TOGGLING, "Rp gone");
            mm_rp2350_ev_arm(&g.ev_toggle, t + mm_rp2350_us_to_cycles((mm_u64)g.drp_ms * 1000u));
        }
        break;
    default:
        break;
    }
    if (partner_cc() != before) notify(t);
}

static void on_debounce(void *ctx, mm_u64 at)
{
    (void)ctx;
    if (g.st != S_ATTACH_WAIT) return;
    set_state(at, S_ATTACHED_SRC, "tCCDebounce passed");
    mm_rp2350_ev_arm(&g.ev_vbus, at + mm_rp2350_us_to_cycles((mm_u64)g.vbus_on_ms * 1000u));
}

static void on_vbus(void *ctx, mm_u64 at)
{
    char mv[16];
    (void)ctx;
    if (g.st != S_ATTACHED_SRC) return;
    mm_rp2350_vbus_set_source(MM_RP2350_VBUS_PARTNER, g.src_mv);
    snprintf(mv, sizeof(mv), "%lu", (unsigned long)g.src_mv);
    logf_t(at, "VBUS on, %s mV%s", mv, "");
}

static void on_toggle(void *ctx, mm_u64 at)
{
    (void)ctx;
    if (g.kind != P_DRP || g.st != S_TOGGLING) return;
    g.drp_rp = g.drp_rp ? MM_FALSE : MM_TRUE;
    mm_rp2350_ev_arm(&g.ev_toggle, at + mm_rp2350_us_to_cycles((mm_u64)g.drp_ms * 1000u));
    notify(at);
    evaluate(at);
}

static void init_once(void)
{
    if (g.init) return;
    g.init = MM_TRUE;
    mm_rp2350_ev_init(&g.ev_debounce, on_debounce, 0);
    mm_rp2350_ev_init(&g.ev_vbus, on_vbus, 0);
    mm_rp2350_ev_init(&g.ev_toggle, on_toggle, 0);
}

void mm_typec_local(mm_u64 t, enum mm_typec_term cc1, enum mm_typec_term cc2)
{
    init_once();
    if (g.local[0] == cc1 && g.local[1] == cc2) return;
    g.local[0] = cc1;
    g.local[1] = cc2;
    evaluate(t);
}

void mm_typec_listen(mm_typec_fn fn, void *ctx)
{
    if (g.n >= MAX_LISTEN) return;
    g.fn[g.n] = fn;
    g.ctx[g.n] = ctx;
    g.n++;
}

void mm_typec_set_log(FILE *log)
{
    g.log = log;
}

static void plug(mm_u64 t, enum kind kind)
{
    mm_rp2350_ev_cancel(&g.ev_debounce);
    mm_rp2350_ev_cancel(&g.ev_toggle);
    vbus_off(t);
    g.kind = kind;
    g.st = S_IDLE;
    g.drp_rp = MM_FALSE;
    logf_t(t, "plugged: %s%s", k_kind[kind], g.flip ? ", flipped" : "");
    if (kind == P_DRP) {
        g.st = S_TOGGLING;
        mm_rp2350_ev_arm(&g.ev_toggle, t + mm_rp2350_us_to_cycles((mm_u64)g.drp_ms * 1000u));
    }
    notify(t);
    evaluate(t);
}

mm_bool mm_typec_set(const char *name, const char *value, char *err, size_t err_len)
{
    mm_u64 t = mm_rp2350_now_cycles();
    char *end = 0;
    long v;
    mm_u32 i;
    init_once();
    if (strcmp(name, "partner") == 0) {
        for (i = 0; i < sizeof(k_kind) / sizeof(k_kind[0]); i++) {
            if (strcmp(value, k_kind[i]) == 0) {
                plug(t, (enum kind)i);
                return MM_TRUE;
            }
        }
        snprintf(err, err_len, "partner: none, src, snk, drp, ra or audio");
        return MM_FALSE;
    }
    if (strcmp(name, "rp") == 0) {
        if (strcmp(value, "default") == 0) g.rp = MM_TYPEC_RP_DEF;
        else if (strcmp(value, "1.5") == 0) g.rp = MM_TYPEC_RP_1A5;
        else if (strcmp(value, "3.0") == 0) g.rp = MM_TYPEC_RP_3A0;
        else {
            snprintf(err, err_len, "rp: default, 1.5 or 3.0");
            return MM_FALSE;
        }
        logf_t(t, "advertises %s%s", k_term[g.rp], "");
        notify(t);
        return MM_TRUE;
    }
    v = strtol(value, &end, 0);
    if (end == value || *end != '\0' || v < 0) {
        snprintf(err, err_len, "%s: a number >= 0", name);
        return MM_FALSE;
    }
    if (strcmp(name, "flip") == 0) g.flip = v ? 1 : 0;
    else if (strcmp(name, "emarker") == 0) g.emarker = v ? 1 : 0;
    else if (strcmp(name, "src_mv") == 0) g.src_mv = (mm_u32)v;
    else if (strcmp(name, "debounce_ms") == 0) g.debounce_ms = (mm_u32)v;
    else if (strcmp(name, "vbus_on_ms") == 0) g.vbus_on_ms = (mm_u32)v;
    else if (strcmp(name, "drp_ms") == 0 && v > 0) g.drp_ms = (mm_u32)v;
    else {
        snprintf(err, err_len, "partner settings: partner, rp, flip, emarker, src_mv, debounce_ms, vbus_on_ms, "
                               "drp_ms");
        return MM_FALSE;
    }
    logf_t(t, "%s = %s", name, value);
    if (strcmp(name, "flip") == 0 || strcmp(name, "emarker") == 0) {
        notify(t);
        evaluate(t);
    }
    return MM_TRUE;
}
