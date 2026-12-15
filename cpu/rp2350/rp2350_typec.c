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
 *   manual the compliance tester: `cc1`/`cc2 open|Rd|Ra|default|1.5|3.0` set
 *          the far end on our CC1/CC2 pins, `vbus <mV>` its VBUS (0: off),
 *          `role src|snk|none` attaches the PD partner as that (`flip`
 *          names the pin its frames use); it does nothing on its own, a
 *          PR_Swap turns its terminations around
 * A USB host, a PC (mm_typec_plug_host, the USB host model's `usb attach`),
 * is a source whose USB 2.0 pins carry data; any other partner has none.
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
#include "rp2350/rp2350_pd_partner.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_vbus.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_timers.h"

#define MAX_LISTEN 4u
#define V_OPEN_MV 3000u

enum kind { P_NONE = 0, P_SRC, P_SNK, P_DRP, P_RA, P_AUDIO, P_MANUAL };
enum state { S_IDLE = 0, S_TOGGLING, S_ATTACH_WAIT, S_ATTACHED_SRC, S_ATTACHED_SNK };

static const char *const k_kind[] = {"none", "src", "snk", "drp", "ra", "audio", "manual"};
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
    struct mm_rp2350_ev ev_hold_open; /* the port open during a swap: Error Recovery? */
    mm_bool init;
    mm_typec_fn fn[MAX_LISTEN];
    void *ctx[MAX_LISTEN];
    mm_u32 n;
    int pd_role; /* what the PD partner was told last */
    mm_bool src_powered; /* a source partner turned VBUS on since it attached */
    mm_bool hold;        /* a PD swap is under way: no detach */
    mm_bool host;        /* the partner is a USB host (a PC) */
    int vconn;           /* our VCONN switches, bit 0 CC1, bit 1 CC2 */
    enum mm_typec_term man[2]; /* the manual partner on our CC1, CC2 */
    mm_u32 tr_sink_ma;   /* the sink current limit last traced, + 1 (0: none yet) */
    mm_bool tr_sink_ilim; /* and whether the ILIM pin limited it too */
    mm_u32 tr_otg_mv;    /* our own VBUS (OTG) last traced, + 1 (0: none yet) */
    /* the CC wire for PD frames */
    mm_typec_pd_fn chip_fn;
    void *chip_ctx;
    mm_u64 chip_until;         /* end of our frame on the wire */
    struct mm_pd_frame chip_frame;
    int chip_cc;
    mm_bool chip_corrupt;
    struct mm_rp2350_ev ev_chip_end;
    struct mm_pd_frame pq[4];  /* the partner's frames waiting for the wire */
    mm_u32 pq_n;
    mm_bool p_on_wire;         /* pq[0] is on the wire */
    mm_bool p_corrupt;
    mm_u64 p_until;
    struct mm_rp2350_ev ev_p_start;
    struct mm_rp2350_ev ev_p_end;
    mm_u64 chip_start, p_start;
    mm_bool chip_overlap, p_overlap; /* the other side was on the wire too */
    /* the wire trace (M33MU_PD_TRACE) */
    FILE *trace;
    mm_bool tr_valid;
    enum mm_typec_term tr_local[2], tr_remote[2];
    int tr_vconn, tr_pvconn;
    mm_u32 tr_mv;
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
    if (g.kind == P_MANUAL) return g.man[pin];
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

static void init_once(void);
static void on_hold_open(void *ctx, mm_u64 at);

/* ---- the wire trace ----
 * M33MU_PD_TRACE=<file>: what a tester on the cable sees, one JSON object a
 * line, times in us: every frame and reset signal on the CC wire ("frame":
 * from "uut" or "partner", start t, end, SOP*, the bytes as sent, header
 * first, whether the receiver's CRC matches and whether the other side was
 * on the wire too), the terminations of both ends on both pins with VCONN
 * ("cc"), and VBUS in 50 mV steps ("vbus"). */

static const char *const k_tr_sop[] = {"SOP", "SOP1", "SOP2", "SOP1_DBG", "SOP2_DBG", "HARD_RESET", "CABLE_RESET"};

static mm_bool partner_vconn_on(void);

static void trace_frame(mm_u64 t0, mm_u64 t1, const char *from, const struct mm_pd_frame *f, mm_bool overlap)
{
    mm_u32 i;
    if (g.trace == 0) return;
    fprintf(g.trace, "{\"t\":%llu,\"end\":%llu,\"ev\":\"frame\",\"from\":\"%s\",\"sop\":\"%s\",\"hex\":\"",
            (unsigned long long)to_us(t0), (unsigned long long)to_us(t1), from, k_tr_sop[f->sop]);
    if (f->sop != MM_PD_HARD_RESET && f->sop != MM_PD_CABLE_RESET)
        for (i = 0; i < f->n; i++) fprintf(g.trace, "%02x", f->b[i]);
    fprintf(g.trace, "\",\"crc_ok\":%s,\"overlap\":%s}\n", f->crc_ok ? "true" : "false", overlap ? "true" : "false");
    fflush(g.trace);
}

static void trace_cc(mm_u64 t)
{
    enum mm_typec_term remote[2];
    int pvconn;
    if (g.trace == 0) return;
    remote[0] = mm_typec_remote(1);
    remote[1] = mm_typec_remote(2);
    pvconn = partner_vconn_on() ? 1 : 0;
    if (g.tr_valid && g.tr_local[0] == g.local[0] && g.tr_local[1] == g.local[1] && g.tr_remote[0] == remote[0] &&
        g.tr_remote[1] == remote[1] && g.tr_vconn == g.vconn && g.tr_pvconn == pvconn)
        return;
    g.tr_valid = MM_TRUE;
    g.tr_local[0] = g.local[0];
    g.tr_local[1] = g.local[1];
    g.tr_remote[0] = remote[0];
    g.tr_remote[1] = remote[1];
    g.tr_vconn = g.vconn;
    g.tr_pvconn = pvconn;
    fprintf(g.trace,
            "{\"t\":%llu,\"ev\":\"cc\",\"ours\":[\"%s\",\"%s\"],\"theirs\":[\"%s\",\"%s\"],"
            "\"vconn\":%d,\"partner_vconn\":%s}\n",
            (unsigned long long)to_us(t), k_term[g.local[0]], k_term[g.local[1]], k_term[remote[0]], k_term[remote[1]],
            g.vconn, pvconn ? "true" : "false");
    fflush(g.trace);
}

static void trace_vbus(void *ctx, mm_u64 t, mm_u32 mv)
{
    mm_u32 d = mv > g.tr_mv ? mv - g.tr_mv : g.tr_mv - mv;
    (void)ctx;
    if (g.trace == 0 || (d < 50u && (mv == 0u) == (g.tr_mv == 0u))) return;
    g.tr_mv = mv;
    fprintf(g.trace, "{\"t\":%llu,\"ev\":\"vbus\",\"mv\":%lu}\n", (unsigned long long)to_us(t), (unsigned long)mv);
    fflush(g.trace);
}

static void notify(mm_u64 t)
{
    mm_u32 i;
    for (i = 0; i < g.n; i++) g.fn[i](g.ctx[i], t);
    trace_cc(t);
}

/* tells the PD partner whether it is attached and as what */
static void pd_role_update(mm_u64 t)
{
    int role = MM_PD_ROLE_NONE;
    if (g.kind == P_MANUAL) return; /* `role` says */
    if (g.st == S_ATTACHED_SRC && g.src_powered) role = MM_PD_ROLE_SRC;
    else if (g.st == S_ATTACHED_SNK) role = MM_PD_ROLE_SNK;
    if (role == g.pd_role) return;
    g.pd_role = role;
    mm_pd_partner_role(t, role);
    trace_cc(t);
}

static void vbus_off(mm_u64 t)
{
    mm_rp2350_ev_cancel(&g.ev_vbus);
    g.src_powered = MM_FALSE;
    if (mm_rp2350_vbus_source(MM_RP2350_VBUS_PARTNER) != 0u) {
        mm_rp2350_vbus_set_source(MM_RP2350_VBUS_PARTNER, 0u);
        logf_t(t, "VBUS off%s%s", "", "");
    }
    pd_role_update(t);
}

static void set_state(mm_u64 t, enum state st, const char *why)
{
    static const char *const names[] = {"idle", "toggling", "attach wait", "attached as source",
                                        "attached as sink"};
    if (g.st == st) return;
    g.st = st;
    logf_t(t, "%s (%s)", names[st], why);
    pd_role_update(t);
}

/* the partner looks at what we present on its CC pin */
static void evaluate(mm_u64 t)
{
    enum mm_typec_term ours = g.local[partner_pin()];
    mm_bool sees_rd = ours == MM_TYPEC_RD ? MM_TRUE : MM_FALSE;
    mm_bool sees_rp = is_rp(ours);
    enum mm_typec_term before = partner_cc();

    if (g.hold) {
        /* a port that drops its terminations in the middle of a swap is in
         * Error Recovery (tErrorRecovery is 25 ms at least): the swap is
         * over once that lasts 5 ms */
        if (ours == MM_TYPEC_OPEN) {
            if (!g.ev_hold_open.armed)
                mm_rp2350_ev_arm(&g.ev_hold_open, t + mm_rp2350_us_to_cycles(5000u));
        } else {
            mm_rp2350_ev_cancel(&g.ev_hold_open);
        }
        return;
    }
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
    case P_SNK:
        if (g.st == S_IDLE && sees_rp) set_state(t, S_ATTACHED_SNK, "sees Rp");
        else if (g.st == S_ATTACHED_SNK && !sees_rp) set_state(t, S_IDLE, "Rp gone");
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
    g.src_powered = MM_TRUE;
    snprintf(mv, sizeof(mv), "%lu", (unsigned long)g.src_mv);
    logf_t(at, "VBUS on, %s mV%s", mv, "");
    pd_role_update(at);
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

/* ---- PD frames on the CC wire ----
 * Half duplex: one frame at a time.  Our frames go out when the port
 * controller says (it checks mm_typec_pd_busy first, as the chip does); the
 * partner's wait for the wire to be free and a 25 us gap.  Frames that overlap
 * reach nobody intact.  A frame crosses only on the pin the partner's CC is
 * on, and only to a partner that speaks PD. */

#define GAP_US 25u

static mm_bool wire_connected(int cc)
{
    return (g.kind != P_NONE && cc - 1 == partner_pin()) ? MM_TRUE : MM_FALSE;
}

void mm_typec_pd_chip_corrupt(void)
{
    g.chip_corrupt = MM_TRUE;
}

int mm_typec_pd_partner_cc(void)
{
    return g.kind == P_NONE ? 0 : partner_pin() + 1;
}

mm_bool mm_typec_pd_chip_busy(mm_u64 t)
{
    return t < g.chip_until ? MM_TRUE : MM_FALSE;
}

mm_bool mm_typec_pd_busy(mm_u64 t)
{
    return (g.p_on_wire && t < g.p_until) ? MM_TRUE : MM_FALSE;
}

void mm_typec_pd_chip(mm_typec_pd_fn fn, void *ctx)
{
    g.chip_fn = fn;
    g.chip_ctx = ctx;
}

static void p_try_start(mm_u64 t);
static void deliver(mm_u64 t, const struct mm_pd_frame *f);

static void on_chip_end(void *ctx, mm_u64 at)
{
    struct mm_pd_frame f = g.chip_frame;
    (void)ctx;
    if (g.chip_corrupt) f.crc_ok = MM_FALSE;
    trace_frame(g.chip_start, at, "uut", &f, g.chip_overlap);
    deliver(at, &f);
    p_try_start(at);
}

/* one of our frames reaches the far end: the cable plug on SOP', the
 * partner otherwise */
static void deliver(mm_u64 t, const struct mm_pd_frame *f)
{
    if (!wire_connected(g.chip_cc)) return;
    if (f->sop == MM_PD_SOP1 || f->sop == MM_PD_SOP2 || f->sop == MM_PD_CABLE_RESET) {
        if (mm_typec_cable_powered()) mm_pd_cable_rx(t, f);
        else logf_t(t, "%s frame: no cable plug answers (%s)", mm_pd_sop_name(f->sop),
                    (g.emarker || g.kind == P_RA) ? "the e-marker has no VCONN" : "no e-marker");
        if (f->sop == MM_PD_CABLE_RESET) return;
    }
    if (f->sop != MM_PD_SOP1 && f->sop != MM_PD_SOP2) mm_pd_partner_rx(t, f);
}

mm_u64 mm_typec_pd_chip_send(mm_u64 t, int cc, const struct mm_pd_frame *f)
{
    mm_u32 us = mm_pd_frame_us((f->sop == MM_PD_HARD_RESET || f->sop == MM_PD_CABLE_RESET) ? 0u : f->n);
    init_once();
    g.chip_frame = *f;
    g.chip_cc = cc;
    g.chip_corrupt = MM_FALSE;
    g.chip_start = t;
    g.chip_overlap = MM_FALSE;
    g.chip_until = t + mm_rp2350_us_to_cycles(us);
    if (mm_typec_pd_busy(t)) { /* talking over the partner: both lost */
        g.chip_corrupt = MM_TRUE;
        g.p_corrupt = MM_TRUE;
        g.chip_overlap = MM_TRUE;
        g.p_overlap = MM_TRUE;
    }
    mm_rp2350_ev_arm(&g.ev_chip_end, g.chip_until);
    return g.chip_until;
}

static void on_p_start(void *ctx, mm_u64 at)
{
    (void)ctx;
    if (g.pq_n == 0u || g.p_on_wire) return;
    g.p_on_wire = MM_TRUE;
    g.p_start = at;
    g.p_corrupt = (at < g.chip_until) ? MM_TRUE : MM_FALSE;
    g.p_overlap = g.p_corrupt;
    if (g.p_overlap) g.chip_overlap = MM_TRUE;
    g.p_until = at + mm_rp2350_us_to_cycles(mm_pd_frame_us(
        (g.pq[0].sop == MM_PD_HARD_RESET || g.pq[0].sop == MM_PD_CABLE_RESET) ? 0u : g.pq[0].n));
    if (g.chip_fn != 0 && wire_connected(partner_pin() + 1)) g.chip_fn(g.chip_ctx, at, &g.pq[0], MM_TRUE);
    mm_rp2350_ev_arm(&g.ev_p_end, g.p_until);
}

static void on_p_end(void *ctx, mm_u64 at)
{
    struct mm_pd_frame f;
    mm_u32 i;
    (void)ctx;
    if (!g.p_on_wire) return;
    f = g.pq[0];
    if (g.p_corrupt) f.crc_ok = MM_FALSE;
    for (i = 1; i < g.pq_n; i++) g.pq[i - 1u] = g.pq[i];
    g.pq_n--;
    g.p_on_wire = MM_FALSE;
    trace_frame(g.p_start, at, "partner", &f, g.p_overlap);
    mm_pd_partner_sent(at, &f);
    if (g.chip_fn != 0 && wire_connected(partner_pin() + 1)) g.chip_fn(g.chip_ctx, at, &f, MM_FALSE);
    p_try_start(at);
}

/* the partner's next frame goes out once the wire is free */
static void p_try_start(mm_u64 t)
{
    mm_u64 free_at = t;
    if (g.pq_n == 0u || g.p_on_wire || g.ev_p_start.armed) return;
    if (g.chip_until > free_at) free_at = g.chip_until;
    mm_rp2350_ev_arm(&g.ev_p_start, free_at + mm_rp2350_us_to_cycles(GAP_US));
}

void mm_typec_pd_partner_send(mm_u64 t, const struct mm_pd_frame *f)
{
    init_once();
    if (g.pq_n >= sizeof(g.pq) / sizeof(g.pq[0])) {
        logf_t(t, "PD frame dropped: %s%s", "the partner's queue is full", "");
        return;
    }
    g.pq[g.pq_n++] = *f;
    p_try_start(t);
}

void mm_typec_pd_partner_flush(mm_bool keep_goodcrc)
{
    mm_u32 i, n = g.p_on_wire ? 1u : 0u;
    /* a protocol reset (Soft_Reset received) still acknowledges what it got:
     * the PHY sends the GoodCRC whatever the protocol layer does next */
    for (i = n; i < g.pq_n; ++i) {
        mm_u16 h = mm_pd_header(&g.pq[i]);
        if (keep_goodcrc && MM_PD_HDR_TYPE(h) == MM_PD_GOODCRC && MM_PD_HDR_NDO(h) == 0u) g.pq[n++] = g.pq[i];
    }
    g.pq_n = n;
    if (!g.p_on_wire && n == 0u) mm_rp2350_ev_cancel(&g.ev_p_start);
}

static void init_once(void)
{
    if (g.init) return;
    g.init = MM_TRUE;
    mm_rp2350_ev_init(&g.ev_debounce, on_debounce, 0);
    mm_rp2350_ev_init(&g.ev_vbus, on_vbus, 0);
    mm_rp2350_ev_init(&g.ev_hold_open, on_hold_open, 0);
    mm_rp2350_ev_init(&g.ev_toggle, on_toggle, 0);
    mm_rp2350_ev_init(&g.ev_chip_end, on_chip_end, 0);
    mm_rp2350_ev_init(&g.ev_p_start, on_p_start, 0);
    mm_rp2350_ev_init(&g.ev_p_end, on_p_end, 0);
}

void mm_typec_local_vconn(mm_u64 t, int mask)
{
    if (g.vconn == mask) return;
    g.vconn = mask;
    logf_t(t, "our VCONN: %s%s", mask == 0 ? "off" : mask == 1 ? "on CC1" : mask == 2 ? "on CC2" : "on both pins", "");
    trace_cc(t);
}

static mm_bool partner_vconn_on(void)
{
    return (g.kind != P_NONE && g.pd_role != MM_PD_ROLE_NONE && mm_pd_partner_vconn()) ? MM_TRUE : MM_FALSE;
}

void mm_typec_partner_vconn(mm_u64 t)
{
    trace_cc(t);
}

void mm_typec_trace_otg(mm_u64 t, mm_u32 mv)
{
    if (g.trace == 0 || g.tr_otg_mv == mv + 1u) return;
    g.tr_otg_mv = mv + 1u;
    fprintf(g.trace, "{\"t\":%llu,\"ev\":\"otg\",\"mv\":%lu}\n", (unsigned long long)to_us(t), (unsigned long)mv);
    fflush(g.trace);
}

void mm_typec_trace_sink(mm_u64 t, mm_u32 ma, mm_bool ilim)
{
    if (g.trace == 0 || (g.tr_sink_ma == ma + 1u && g.tr_sink_ilim == ilim)) return;
    g.tr_sink_ma = ma + 1u;
    g.tr_sink_ilim = ilim;
    fprintf(g.trace, "{\"t\":%llu,\"ev\":\"sink\",\"ma\":%lu,\"ilim\":%s}\n", (unsigned long long)to_us(t),
            (unsigned long)ma, ilim ? "true" : "false");
    fflush(g.trace);
}

void mm_typec_bist_carrier(mm_u64 t, mm_bool on)
{
    logf_t(t, "BIST Carrier Mode 2 %s%s", on ? "starts" : "stops", "");
    if (g.trace == 0) return;
    fprintf(g.trace, "{\"t\":%llu,\"ev\":\"bist\",\"on\":%s}\n", (unsigned long long)to_us(t), on ? "true" : "false");
    fflush(g.trace);
}

mm_bool mm_typec_cable_powered(void)
{
    int vpin = 1 - partner_pin(); /* the plug's VCONN pin */
    if (g.kind == P_NONE || !(g.emarker || g.kind == P_RA || (g.kind == P_MANUAL && g.man[vpin] == MM_TYPEC_RA)))
        return MM_FALSE;
    if (g.vconn & (1 << vpin)) return MM_TRUE;
    return partner_vconn_on();
}

void mm_typec_local(mm_u64 t, enum mm_typec_term cc1, enum mm_typec_term cc2)
{
    init_once();
    if (g.local[0] == cc1 && g.local[1] == cc2) return;
    g.local[0] = cc1;
    g.local[1] = cc2;
    evaluate(t);
    trace_cc(t);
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
    const char *p = getenv("M33MU_PD_TRACE");
    g.log = log;
    mm_pd_partner_set_log(log);
    if (g.trace == 0 && p != 0 && p[0] != '\0') {
        g.trace = fopen(p, "w");
        if (g.trace != 0) mm_rp2350_vbus_listen(trace_vbus, 0);
    }
}

static void on_hold_open(void *ctx, mm_u64 at)
{
    (void)ctx;
    if (!g.hold || g.local[partner_pin()] != MM_TYPEC_OPEN) return;
    logf_t(at, "%s%s", "the port is open mid-swap (Error Recovery): ", "swap over");
    g.hold = MM_FALSE;
    evaluate(at);
}

void mm_typec_hold(mm_u64 t, mm_bool on)
{
    if (g.hold == on) return;
    g.hold = on;
    mm_rp2350_ev_cancel(&g.ev_hold_open);
    logf_t(t, "%s%s", on ? "PD swap under way: no detach until it is over" : "PD swap over", "");
    if (!on) evaluate(t);
}

void mm_typec_partner_become(mm_u64 t, int role)
{
    init_once();
    if (g.kind == P_MANUAL) {
        g.man[partner_pin()] = role == MM_PD_ROLE_SRC ? g.rp : MM_TYPEC_RD;
        g.pd_role = role;
        logf_t(t, "presents %s (PR_Swap)%s", k_term[g.man[partner_pin()]], "");
        notify(t);
        return;
    }
    if (role == MM_PD_ROLE_SRC) {
        g.kind = P_SRC;
        g.st = S_ATTACHED_SRC;
        g.src_powered = MM_TRUE; /* VBUS is the PD partner's now */
    } else {
        g.kind = P_SNK;
        g.st = S_ATTACHED_SNK;
        g.src_powered = MM_FALSE;
    }
    g.pd_role = role;
    logf_t(t, "presents %s (PR_Swap)%s", k_term[partner_cc()], "");
    notify(t);
}

static void plug(mm_u64 t, enum kind kind)
{
    g.hold = MM_FALSE;
    mm_rp2350_ev_cancel(&g.ev_hold_open);
    mm_typec_pd_partner_flush(MM_FALSE);
    mm_rp2350_ev_cancel(&g.ev_debounce);
    mm_rp2350_ev_cancel(&g.ev_toggle);
    vbus_off(t);
    g.kind = kind;
    g.st = S_IDLE;
    g.drp_rp = MM_FALSE;
    g.man[0] = g.man[1] = MM_TYPEC_OPEN;
    pd_role_update(t); /* the partner unplugged forgets its PD state */
    logf_t(t, "plugged: %s%s", k_kind[kind], g.flip ? ", flipped" : "");
    if (kind == P_DRP) {
        g.st = S_TOGGLING;
        mm_rp2350_ev_arm(&g.ev_toggle, t + mm_rp2350_us_to_cycles((mm_u64)g.drp_ms * 1000u));
    }
    notify(t);
    evaluate(t);
}

void mm_typec_plug_host(mm_u64 t, mm_bool on)
{
    init_once();
    g.host = on;
    plug(t, on ? P_SRC : P_NONE);
}

mm_bool mm_typec_partner_host(void)
{
    return g.host && g.kind != P_NONE ? MM_TRUE : MM_FALSE;
}

/* The board lost power: whatever is plugged in sees it go and come back,
 * as if plugged in again. */
void mm_typec_power_cycle(mm_u64 t)
{
    plug(t, g.kind);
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
                g.host = MM_FALSE;
                plug(t, (enum kind)i);
                return MM_TRUE;
            }
        }
        snprintf(err, err_len, "partner: none, src, snk, drp, ra, audio or manual");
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
    if (strcmp(name, "cc1") == 0 || strcmp(name, "cc2") == 0) {
        static const char *const names[] = {"open", "Rd", "Ra", "default", "1.5", "3.0"};
        for (i = 0; i < 6u; i++) {
            if (strcmp(value, names[i]) == 0 && g.kind == P_MANUAL) {
                g.man[name[2] - '1'] = (enum mm_typec_term)i;
                logf_t(t, "%s: %s", name, k_term[i]);
                notify(t);
                return MM_TRUE;
            }
        }
        snprintf(err, err_len, "%s: open, Rd, Ra, default, 1.5 or 3.0, with partner manual", name);
        return MM_FALSE;
    }
    if (strcmp(name, "role") == 0) {
        int role = strcmp(value, "src") == 0 ? MM_PD_ROLE_SRC : strcmp(value, "snk") == 0 ? MM_PD_ROLE_SNK
                 : strcmp(value, "none") == 0 ? MM_PD_ROLE_NONE : -1;
        if (role < 0 || g.kind != P_MANUAL) {
            snprintf(err, err_len, "role: src, snk or none, with partner manual");
            return MM_FALSE;
        }
        if (role != g.pd_role) {
            g.pd_role = role;
            mm_pd_partner_role(t, role);
            trace_cc(t);
        }
        return MM_TRUE;
    }
    if (strcmp(name, "vbus") == 0 && g.kind == P_MANUAL) {
        v = strtol(value, &end, 0);
        if (end == value || *end != '\0' || v < 0) {
            snprintf(err, err_len, "vbus: mV >= 0");
            return MM_FALSE;
        }
        mm_rp2350_vbus_set_source(MM_RP2350_VBUS_PARTNER, (mm_u32)v);
        logf_t(t, "VBUS %s mV%s", value, "");
        return MM_TRUE;
    }
    if (strcmp(name, "inject") == 0) {
        /* a frame from our side straight to the far end, past the chip: <sop>:<hex>,
         * sop SOP, SOP1 or SOP2, hex the header and data bytes as on the wire */
        struct mm_pd_frame f;
        const char *h = strchr(value, ':');
        mm_u32 n = 0u;
        memset(&f, 0, sizeof(f));
        f.crc_ok = MM_TRUE;
        if (h != 0 && strncmp(value, "SOP:", 4) == 0) f.sop = MM_PD_SOP;
        else if (h != 0 && strncmp(value, "SOP1:", 5) == 0) f.sop = MM_PD_SOP1;
        else if (h != 0 && strncmp(value, "SOP2:", 5) == 0) f.sop = MM_PD_SOP2;
        else h = 0;
        if (h != 0) {
            for (h++; h[0] != '\0' && h[1] != '\0' && n < MM_PD_MAX_BYTES; h += 2) {
                char byte[3] = {h[0], h[1], 0};
                char *end = 0;
                f.b[n++] = (mm_u8)strtoul(byte, &end, 16);
                if (*end != '\0') break;
            }
        }
        if (h == 0 || *h != '\0' || n < 2u) {
            snprintf(err, err_len, "inject: SOP|SOP1|SOP2:<hex bytes, header first, little-endian>");
            return MM_FALSE;
        }
        f.n = n;
        g.chip_cc = partner_pin() + 1;
        logf_t(t, "inject: %s %s", mm_pd_sop_name(f.sop), mm_pd_msg_name(mm_pd_header(&f)));
        deliver(t, &f);
        return MM_TRUE;
    }
    if (strcmp(name, "flip") != 0 && strcmp(name, "emarker") != 0 && strcmp(name, "src_mv") != 0 &&
        strcmp(name, "debounce_ms") != 0 && strcmp(name, "vbus_on_ms") != 0 && strcmp(name, "drp_ms") != 0)
        return mm_pd_partner_set(name, value, err, err_len);
    v = strtol(value, &end, 0);
    if (end == value || *end != '\0' || v < 0 || (strcmp(name, "drp_ms") == 0 && v == 0)) {
        snprintf(err, err_len, "%s: a number >= 0", name);
        return MM_FALSE;
    }
    if (strcmp(name, "flip") == 0) g.flip = v ? 1 : 0;
    else if (strcmp(name, "emarker") == 0) g.emarker = v ? 1 : 0;
    else if (strcmp(name, "src_mv") == 0) g.src_mv = (mm_u32)v;
    else if (strcmp(name, "debounce_ms") == 0) g.debounce_ms = (mm_u32)v;
    else if (strcmp(name, "vbus_on_ms") == 0) g.vbus_on_ms = (mm_u32)v;
    else g.drp_ms = (mm_u32)v;
    logf_t(t, "%s = %s", name, value);
    if (strcmp(name, "flip") == 0 || strcmp(name, "emarker") == 0) {
        notify(t);
        evaluate(t);
    }
    return MM_TRUE;
}
