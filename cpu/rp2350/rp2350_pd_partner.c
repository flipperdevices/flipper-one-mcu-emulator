/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * USB PD for the partner on the far end of the cable (rp2350_typec.c): a
 * protocol layer and a simple policy, enough for the firmware's stack to
 * reach a contract either way.  It talks on SOP only; SOP'/SOP'' frames
 * (cable plugs) get no answer yet.
 *
 * Protocol (PD R3.2 6.7, 6.12): GoodCRC for every good frame, 25 us after it;
 * repeated MessageIDs are acknowledged and dropped (not Soft_Reset).  A
 * message of its own waits for our GoodCRC tReceive (1.1 ms, `t_receive_us`)
 * after it left the wire, a GoodCRC already on its way counting; then it goes
 * again, nRetryCount times (2, or 3 at revision 2.0), then it is a
 * transmission error: Soft_Reset, and a Hard Reset if that fails too.
 *
 * As a source (attached, VBUS on): Source_Capabilities 150 ms later and every
 * 150 ms while no GoodCRC comes (nCapsCount 50); a Request for one of its
 * PDOs within the current gets Accept, VBUS moves to the PDO's voltage
 * 30 ms later and PS_RDY follows 20 ms after that; anything else in the
 * Request gets Reject.  No Request within tSenderResponse (30 ms): Hard
 * Reset.  Get_Source_Cap: the capabilities again.  A Hard Reset either way:
 * VBUS off after 30 ms, back to 5 V after tSrcRecover (700 ms), capabilities
 * again.
 * As a sink (attached): waits for Source_Capabilities, Requests PDO `req`
 * (1) at its full current, expects Accept within 30 ms and PS_RDY within
 * 550 ms (else Hard Reset); answers Get_Sink_Cap with one 5 V/3 A PDO.
 * Either role: Soft_Reset gets Accept (and, as a source, the capabilities);
 * anything else Not_Supported (Reject at revision 2.0).
 *
 * Settings (`monitor dev pio 0x22 set ...`):
 *   pd 0|1            speaks PD (1) or is a Type-C-only device
 *   rev 3|2           specification revision in its headers (3)
 *   pdos 5000:3000,9000:3000,...   its Source_Capabilities (fixed supplies,
 *                     mV:mA; default 5 V and 9 V at 3 A)
 *   req <n>           the PDO a sink partner Requests (1)
 *   t_receive_us <us> how long it waits for GoodCRC (1100)
 *   send <message>    sends now: Get_Source_Cap, Get_Sink_Cap,
 *                     Get_Source_Cap_Extended, Soft_Reset, Get_Status,
 *                     Discover_Identity (a structured VDM), Hard_Reset
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rp2350/rp2350_pd_partner.h"
#include "rp2350/rp2350_sched.h"
#include "rp2350/rp2350_typec.h"
#include "rp2350/rp2350_vbus.h"
#include "rp2350/rp2350_mmio.h"
#include "rp2350/rp2350_timers.h"

#define MAX_PDO 7u
#define OUTQ 4u

enum pstate {
    ST_OFF = 0,
    ST_SRC_SEND_CAPS, ST_SRC_WAIT_REQUEST, ST_SRC_TRANSITION, ST_SRC_READY, ST_SRC_HARD_RESET,
    ST_SNK_WAIT_CAPS, ST_SNK_WAIT_ACCEPT, ST_SNK_WAIT_PS_RDY, ST_SNK_READY
};

static const char *const k_state[] = {"off", "send caps", "wait request", "transition", "ready", "hard reset",
                                      "wait caps", "wait accept", "wait PS_RDY", "ready"};

struct outmsg {
    mm_u16 header; /* without MessageID */
    mm_u32 obj[MAX_PDO];
    mm_u32 ndo;
};

static struct {
    FILE *log;
    int pd;
    int rev;        /* header value: 2 is R3.x, 1 is R2.0 */
    int role;
    enum pstate st;
    mm_u32 pdo_mv[MAX_PDO], pdo_ma[MAX_PDO];
    mm_u32 npdo;
    mm_u32 req;
    mm_u32 t_receive_us;
    /* protocol */
    mm_u32 tx_id;
    int rx_id;      /* -1: none yet */
    mm_bool waiting;  /* for a GoodCRC */
    struct mm_pd_frame tx;
    mm_u32 retries;
    struct outmsg outq[OUTQ];
    mm_u32 outq_n;
    mm_bool soft_reset_sent;
    mm_u32 caps_count;
    mm_u32 contract_mv;
    struct mm_rp2350_ev ev_receive;
    struct mm_rp2350_ev ev_policy;
    mm_bool init;
} g = {.pd = 1, .rev = 2, .rx_id = -1, .req = 1, .t_receive_us = 1100u,
       .pdo_mv = {5000u, 9000u}, .pdo_ma = {3000u, 3000u}, .npdo = 2u};

static mm_u64 to_us(mm_u64 cycles)
{
    mm_u64 per_us = mm_rp2350_cpu_hz() / 1000000ull;
    if (per_us == 0u) per_us = 1u;
    return cycles / per_us;
}

static void logf_pd(mm_u64 t, const char *fmt, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 2, 3)))
#endif
    ;

static void logf_pd(mm_u64 t, const char *fmt, ...)
{
    va_list ap;
    if (g.log == 0) return;
    fprintf(g.log, "t_us=%-10llu PARTNER PD ", (unsigned long long)to_us(t));
    va_start(ap, fmt);
    vfprintf(g.log, fmt, ap);
    va_end(ap);
    fputc('\n', g.log);
    fflush(g.log);
}

static void set_st(mm_u64 t, enum pstate st)
{
    if (g.st == st) return;
    g.st = st;
    logf_pd(t, "state: %s %s", g.role == MM_PD_ROLE_SNK ? "sink" : "source", k_state[st]);
}

static void arm_ms(mm_u64 t, mm_u32 ms)
{
    mm_rp2350_ev_arm(&g.ev_policy, t + mm_rp2350_us_to_cycles((mm_u64)ms * 1000u));
}

static mm_u16 header(mm_u32 type, mm_u32 ndo, mm_u32 id)
{
    mm_u16 h = (mm_u16)(type & 0x1fu);
    if (g.role == MM_PD_ROLE_SRC) h |= (mm_u16)((1u << 5) | (1u << 8)); /* DFP, source */
    h |= (mm_u16)((mm_u32)g.rev << 6);
    h |= (mm_u16)((id & 7u) << 9);
    h |= (mm_u16)((ndo & 7u) << 12);
    return h;
}

static void build(struct mm_pd_frame *f, mm_u16 h, const mm_u32 *obj, mm_u32 ndo)
{
    mm_u32 i;
    memset(f, 0, sizeof(*f));
    f->sop = MM_PD_SOP;
    f->crc_ok = MM_TRUE;
    f->b[0] = (mm_u8)h;
    f->b[1] = (mm_u8)(h >> 8);
    for (i = 0; i < ndo; i++) {
        f->b[2u + 4u * i] = (mm_u8)obj[i];
        f->b[3u + 4u * i] = (mm_u8)(obj[i] >> 8);
        f->b[4u + 4u * i] = (mm_u8)(obj[i] >> 16);
        f->b[5u + 4u * i] = (mm_u8)(obj[i] >> 24);
    }
    f->n = 2u + 4u * ndo;
}

static void protocol_reset(void)
{
    g.tx_id = 0u;
    g.rx_id = -1;
    g.waiting = MM_FALSE;
    g.outq_n = 0u;
    g.soft_reset_sent = MM_FALSE;
    mm_rp2350_ev_cancel(&g.ev_receive);
    mm_typec_pd_partner_flush();
}

static void transmit_next(mm_u64 t)
{
    struct outmsg m;
    mm_u32 i;
    if (g.waiting || g.outq_n == 0u) return;
    m = g.outq[0];
    for (i = 1; i < g.outq_n; i++) g.outq[i - 1u] = g.outq[i];
    g.outq_n--;
    build(&g.tx, (mm_u16)(m.header | ((g.tx_id & 7u) << 9)), m.obj, m.ndo);
    g.retries = 0u;
    g.waiting = MM_TRUE;
    logf_pd(t, "-> %s id=%lu", mm_pd_msg_name(mm_pd_header(&g.tx)), (unsigned long)g.tx_id);
    mm_typec_pd_partner_send(t, &g.tx);
}

static void send_msg(mm_u64 t, mm_u32 type, const mm_u32 *obj, mm_u32 ndo)
{
    struct outmsg m;
    if (g.outq_n >= OUTQ) {
        logf_pd(t, "out queue full, %s dropped", "a message");
        return;
    }
    memset(&m, 0, sizeof(m));
    m.header = (mm_u16)(header(type, ndo, 0u) & ~(7u << 9));
    if (ndo) memcpy(m.obj, obj, ndo * sizeof(mm_u32));
    m.ndo = ndo;
    g.outq[g.outq_n++] = m;
    transmit_next(t);
}

static void send_ctrl(mm_u64 t, mm_u32 type)
{
    send_msg(t, type, 0, 0u);
}

static void send_hard_reset(mm_u64 t);

static void send_caps(mm_u64 t)
{
    mm_u32 obj[MAX_PDO], i;
    for (i = 0; i < g.npdo; i++)
        obj[i] = ((g.pdo_mv[i] / 50u) << 10) | (g.pdo_ma[i] / 10u) | (i == 0u ? (1u << 26) : 0u);
    send_msg(t, MM_PD_SOURCE_CAP, obj, g.npdo);
}

/* ---- source power ---- */

static void src_vbus(mm_u64 t, mm_u32 mv)
{
    mm_rp2350_vbus_set_source(MM_RP2350_VBUS_PARTNER, mv);
    logf_pd(t, "VBUS %lu mV", (unsigned long)mv);
}

/* ---- what happens when a message of its own is through, or not ---- */

static void tx_done(mm_u64 t, mm_u32 type, mm_u32 ndo, mm_bool ok)
{
    if (!ok) {
        if (type == MM_PD_SOFT_RESET && ndo == 0u) {
            logf_pd(t, "Soft_Reset not acknowledged: %s", "Hard Reset");
            send_hard_reset(t);
            return;
        }
        if (g.st == ST_SRC_SEND_CAPS && type == MM_PD_SOURCE_CAP && ndo != 0u) {
            if (++g.caps_count < 50u) arm_ms(t, 150u);
            else logf_pd(t, "no GoodCRC to %u Source_Capabilities: the sink does not speak PD", 50u);
            return;
        }
        logf_pd(t, "transmission error: %s", "Soft_Reset");
        protocol_reset();
        g.soft_reset_sent = MM_TRUE;
        send_ctrl(t, MM_PD_SOFT_RESET);
        return;
    }
    if (type == MM_PD_SOURCE_CAP && ndo != 0u && g.st == ST_SRC_SEND_CAPS) {
        set_st(t, ST_SRC_WAIT_REQUEST);
        arm_ms(t, 30u); /* tSenderResponse */
    } else if (type == MM_PD_ACCEPT && ndo == 0u && g.st == ST_SRC_TRANSITION) {
        arm_ms(t, 30u); /* tSrcTransition */
    } else if (type == MM_PD_PS_RDY && ndo == 0u && g.st == ST_SRC_TRANSITION) {
        set_st(t, ST_SRC_READY);
        logf_pd(t, "contract: %lu mV", (unsigned long)g.contract_mv);
    } else if (type == MM_PD_REQUEST && ndo != 0u && g.st == ST_SNK_WAIT_ACCEPT) {
        arm_ms(t, 30u); /* tSenderResponse */
    }
}

static void on_receive_timeout(void *ctx, mm_u64 at)
{
    mm_u16 h = mm_pd_header(&g.tx);
    mm_u32 max = g.rev >= 2 ? 2u : 3u;
    (void)ctx;
    if (!g.waiting) return;
    if (mm_typec_pd_chip_busy(at)) { /* a GoodCRC may be on its way */
        mm_rp2350_ev_arm(&g.ev_receive, at + mm_rp2350_us_to_cycles(50u));
        return;
    }
    if (g.retries < max) {
        g.retries++;
        logf_pd(at, "no GoodCRC to %s id=%lu, retry %lu", mm_pd_msg_name(h), (unsigned long)MM_PD_HDR_ID(h),
                (unsigned long)g.retries);
        mm_typec_pd_partner_send(at, &g.tx);
        return;
    }
    logf_pd(at, "no GoodCRC to %s id=%lu after %lu retries", mm_pd_msg_name(h), (unsigned long)MM_PD_HDR_ID(h),
            (unsigned long)g.retries);
    g.waiting = MM_FALSE;
    g.tx_id = (g.tx_id + 1u) & 7u;
    tx_done(at, MM_PD_HDR_TYPE(h), MM_PD_HDR_NDO(h), MM_FALSE);
    transmit_next(at);
}

void mm_pd_partner_sent(mm_u64 t, const struct mm_pd_frame *f)
{
    if (!g.waiting || f->sop != MM_PD_SOP || mm_pd_header(f) != mm_pd_header(&g.tx)) return;
    mm_rp2350_ev_arm(&g.ev_receive, t + mm_rp2350_us_to_cycles(g.t_receive_us));
}

/* ---- hard reset ---- */

static void hard_reset(mm_u64 t, const char *why)
{
    logf_pd(t, "Hard Reset (%s)", why);
    protocol_reset();
    g.caps_count = 0u;
    if (g.role == MM_PD_ROLE_SRC) {
        set_st(t, ST_SRC_HARD_RESET);
        arm_ms(t, 30u); /* tPSHardReset: VBUS off */
    } else if (g.role == MM_PD_ROLE_SNK) {
        set_st(t, ST_SNK_WAIT_CAPS);
        arm_ms(t, 3000u);
    }
}

static void send_hard_reset(mm_u64 t)
{
    struct mm_pd_frame f;
    memset(&f, 0, sizeof(f));
    f.sop = MM_PD_HARD_RESET;
    f.crc_ok = MM_TRUE;
    hard_reset(t, "sent"); /* drops what was queued */
    mm_typec_pd_partner_send(t, &f);
}

/* ---- policy ---- */

static void on_policy(void *ctx, mm_u64 at)
{
    (void)ctx;
    switch (g.st) {
    case ST_SRC_SEND_CAPS:
        send_caps(at);
        break;
    case ST_SRC_WAIT_REQUEST:
        logf_pd(at, "no Request within tSenderResponse%s", "");
        send_hard_reset(at);
        break;
    case ST_SRC_TRANSITION:
        if (mm_rp2350_vbus_source(MM_RP2350_VBUS_PARTNER) != g.contract_mv) {
            src_vbus(at, g.contract_mv);
            arm_ms(at, 20u);
        } else {
            send_ctrl(at, MM_PD_PS_RDY);
        }
        break;
    case ST_SRC_HARD_RESET:
        if (mm_rp2350_vbus_source(MM_RP2350_VBUS_PARTNER) != 0u) {
            src_vbus(at, 0u);
            arm_ms(at, 700u); /* tSrcRecover */
        } else {
            src_vbus(at, 5000u);
            g.contract_mv = 5000u;
            set_st(at, ST_SRC_SEND_CAPS);
            arm_ms(at, 150u);
        }
        break;
    case ST_SNK_WAIT_CAPS:
    case ST_SNK_WAIT_ACCEPT:
    case ST_SNK_WAIT_PS_RDY:
        logf_pd(at, "timed out in %s", k_state[g.st]);
        send_hard_reset(at);
        break;
    default:
        break;
    }
}

static void not_supported(mm_u64 t)
{
    send_ctrl(t, g.rev >= 2 ? MM_PD_NOT_SUPPORTED : MM_PD_REJECT);
}

static void src_request(mm_u64 t, mm_u32 rdo)
{
    mm_u32 pos = (rdo >> 28) & 7u;
    mm_u32 op_ma = ((rdo >> 10) & 0x3ffu) * 10u;
    mm_rp2350_ev_cancel(&g.ev_policy);
    if (pos == 0u || pos > g.npdo || op_ma > g.pdo_ma[pos - 1u]) {
        logf_pd(t, "Request for PDO %lu at %lu mA: Reject", (unsigned long)pos, (unsigned long)op_ma);
        send_ctrl(t, MM_PD_REJECT);
        set_st(t, ST_SRC_READY);
        return;
    }
    g.contract_mv = g.pdo_mv[pos - 1u];
    logf_pd(t, "Request for PDO %lu (%lu mV) at %lu mA: Accept", (unsigned long)pos, (unsigned long)g.contract_mv,
            (unsigned long)op_ma);
    set_st(t, ST_SRC_TRANSITION);
    send_ctrl(t, MM_PD_ACCEPT);
}

static void snk_caps(mm_u64 t, const struct mm_pd_frame *f)
{
    mm_u32 n = MM_PD_HDR_NDO(mm_pd_header(f));
    mm_u32 pos = g.req <= n ? g.req : 1u;
    mm_u32 pdo = mm_pd_object(f, pos - 1u);
    mm_u32 ma = (pdo & 0x3ffu);
    mm_u32 rdo = (pos << 28) | (ma << 10) | ma | (1u << 25); /* USB communications capable */
    mm_rp2350_ev_cancel(&g.ev_policy);
    g.contract_mv = ((pdo >> 10) & 0x3ffu) * 50u;
    logf_pd(t, "Requests PDO %lu: %lu mV, %lu mA", (unsigned long)pos, (unsigned long)g.contract_mv,
            (unsigned long)(ma * 10u));
    set_st(t, ST_SNK_WAIT_ACCEPT);
    send_msg(t, MM_PD_REQUEST, &rdo, 1u);
}

static void policy_rx(mm_u64 t, const struct mm_pd_frame *f)
{
    mm_u16 h = mm_pd_header(f);
    mm_u32 type = MM_PD_HDR_TYPE(h), ndo = MM_PD_HDR_NDO(h);
    mm_bool ctrl = (ndo == 0u && !MM_PD_HDR_EXT(h)) ? MM_TRUE : MM_FALSE;

    if (ctrl && type == MM_PD_SOFT_RESET) {
        protocol_reset();
        g.rx_id = (int)MM_PD_HDR_ID(h);
        send_ctrl(t, MM_PD_ACCEPT);
        if (g.role == MM_PD_ROLE_SRC) {
            set_st(t, ST_SRC_SEND_CAPS);
            arm_ms(t, 1u);
        } else {
            set_st(t, ST_SNK_WAIT_CAPS);
            arm_ms(t, 500u);
        }
        return;
    }
    if (g.role == MM_PD_ROLE_SRC) {
        if (!ctrl && !MM_PD_HDR_EXT(h) && type == MM_PD_REQUEST) src_request(t, mm_pd_object(f, 0u));
        else if (ctrl && type == MM_PD_GET_SOURCE_CAP) {
            set_st(t, ST_SRC_SEND_CAPS);
            send_caps(t);
        } else if (ctrl && type == MM_PD_ACCEPT && g.soft_reset_sent) {
            g.soft_reset_sent = MM_FALSE;
            set_st(t, ST_SRC_SEND_CAPS);
            arm_ms(t, 1u);
        } else if (ctrl && (type == MM_PD_NOT_SUPPORTED || type == MM_PD_REJECT)) {
            /* an answer to something it sent */
        } else {
            not_supported(t);
        }
        return;
    }
    /* sink */
    if (!ctrl && !MM_PD_HDR_EXT(h) && type == MM_PD_SOURCE_CAP) snk_caps(t, f);
    else if (ctrl && type == MM_PD_ACCEPT && g.st == ST_SNK_WAIT_ACCEPT) {
        set_st(t, ST_SNK_WAIT_PS_RDY);
        arm_ms(t, 550u); /* tPSTransition */
    } else if (ctrl && type == MM_PD_REJECT && g.st == ST_SNK_WAIT_ACCEPT) {
        mm_rp2350_ev_cancel(&g.ev_policy);
        set_st(t, ST_SNK_READY);
    } else if (ctrl && type == MM_PD_PS_RDY && g.st == ST_SNK_WAIT_PS_RDY) {
        mm_rp2350_ev_cancel(&g.ev_policy);
        set_st(t, ST_SNK_READY);
        logf_pd(t, "contract: %lu mV", (unsigned long)g.contract_mv);
    } else if (ctrl && type == MM_PD_GET_SINK_CAP) {
        mm_u32 pdo = ((5000u / 50u) << 10) | (3000u / 10u);
        send_msg(t, MM_PD_SINK_CAP, &pdo, 1u);
    } else if (ctrl && type == MM_PD_ACCEPT && g.soft_reset_sent) {
        g.soft_reset_sent = MM_FALSE;
    } else if (ctrl && (type == MM_PD_NOT_SUPPORTED || type == MM_PD_REJECT)) {
        /* an answer to something it sent */
    } else {
        not_supported(t);
    }
}

void mm_pd_partner_rx(mm_u64 t, const struct mm_pd_frame *f)
{
    mm_u16 h;
    struct mm_pd_frame ack;
    if (!g.pd || g.role == MM_PD_ROLE_NONE) return;
    if (f->sop == MM_PD_HARD_RESET) {
        if (!f->crc_ok) return;
        hard_reset(t, "received");
        return;
    }
    if (!f->crc_ok) {
        logf_pd(t, "<- %s frame with a bad CRC, ignored", mm_pd_sop_name(f->sop));
        return;
    }
    if (f->sop != MM_PD_SOP) {
        logf_pd(t, "<- %s %s: not a cable plug, no answer", mm_pd_sop_name(f->sop), mm_pd_msg_name(mm_pd_header(f)));
        return;
    }
    h = mm_pd_header(f);
    if (MM_PD_HDR_TYPE(h) == MM_PD_GOODCRC && MM_PD_HDR_NDO(h) == 0u && !MM_PD_HDR_EXT(h)) {
        mm_u16 th = mm_pd_header(&g.tx);
        if (!g.waiting || MM_PD_HDR_ID(h) != MM_PD_HDR_ID(th)) {
            logf_pd(t, "<- GoodCRC id=%lu, not for anything waiting", (unsigned long)MM_PD_HDR_ID(h));
            return;
        }
        mm_rp2350_ev_cancel(&g.ev_receive);
        g.waiting = MM_FALSE;
        g.tx_id = (g.tx_id + 1u) & 7u;
        logf_pd(t, "<- GoodCRC id=%lu", (unsigned long)MM_PD_HDR_ID(h));
        tx_done(t, MM_PD_HDR_TYPE(th), MM_PD_HDR_NDO(th), MM_TRUE);
        transmit_next(t);
        return;
    }
    /* GoodCRC first, built from its own roles */
    build(&ack, header(MM_PD_GOODCRC, 0u, MM_PD_HDR_ID(h)), 0, 0u);
    mm_typec_pd_partner_send(t, &ack);
    if ((int)MM_PD_HDR_ID(h) == g.rx_id && !(MM_PD_HDR_TYPE(h) == MM_PD_SOFT_RESET && MM_PD_HDR_NDO(h) == 0u)) {
        logf_pd(t, "<- %s id=%lu again, dropped", mm_pd_msg_name(h), (unsigned long)MM_PD_HDR_ID(h));
        return;
    }
    g.rx_id = (int)MM_PD_HDR_ID(h);
    logf_pd(t, "<- %s id=%lu rev=%lu", mm_pd_msg_name(h), (unsigned long)MM_PD_HDR_ID(h),
            (unsigned long)MM_PD_HDR_REV(h) + 1u);
    policy_rx(t, f);
}

static void init_once(void)
{
    if (g.init) return;
    g.init = MM_TRUE;
    mm_rp2350_ev_init(&g.ev_receive, on_receive_timeout, 0);
    mm_rp2350_ev_init(&g.ev_policy, on_policy, 0);
}

void mm_pd_partner_role(mm_u64 t, int role)
{
    init_once();
    g.role = role;
    protocol_reset();
    mm_rp2350_ev_cancel(&g.ev_policy);
    g.caps_count = 0u;
    g.contract_mv = 5000u;
    if (!g.pd || role == MM_PD_ROLE_NONE) {
        g.st = ST_OFF;
        return;
    }
    if (role == MM_PD_ROLE_SRC) {
        set_st(t, ST_SRC_SEND_CAPS);
        arm_ms(t, 150u); /* tFirstSourceCap */
    } else {
        set_st(t, ST_SNK_WAIT_CAPS);
        arm_ms(t, 3000u);
    }
}

void mm_pd_partner_set_log(FILE *log)
{
    g.log = log;
}

static mm_bool parse_pdos(const char *v)
{
    mm_u32 mv[MAX_PDO], ma[MAX_PDO], n = 0u;
    const char *p = v;
    while (*p != '\0') {
        char *end = 0;
        if (n >= MAX_PDO) return MM_FALSE;
        mv[n] = (mm_u32)strtoul(p, &end, 0);
        if (end == p || *end != ':') return MM_FALSE;
        p = end + 1;
        ma[n] = (mm_u32)strtoul(p, &end, 0);
        if (end == p) return MM_FALSE;
        n++;
        p = end;
        if (*p == ',') p++;
        else if (*p != '\0') return MM_FALSE;
    }
    if (n == 0u || mv[0] != 5000u) return MM_FALSE;
    memcpy(g.pdo_mv, mv, sizeof(mv));
    memcpy(g.pdo_ma, ma, sizeof(ma));
    g.npdo = n;
    return MM_TRUE;
}

mm_bool mm_pd_partner_set(const char *name, const char *value, char *err, size_t err_len)
{
    mm_u64 t = mm_rp2350_now_cycles();
    init_once();
    if (strcmp(name, "pdos") == 0) {
        if (!parse_pdos(value)) {
            snprintf(err, err_len, "pdos: mV:mA,... (fixed supplies, the first at 5000 mV)");
            return MM_FALSE;
        }
    } else if (strcmp(name, "send") == 0) {
        if (g.role == MM_PD_ROLE_NONE || !g.pd) {
            snprintf(err, err_len, "send: the partner is not attached or does not speak PD");
            return MM_FALSE;
        }
        logf_pd(t, "send %s (test)", value);
        if (strcmp(value, "Get_Source_Cap") == 0) send_ctrl(t, MM_PD_GET_SOURCE_CAP);
        else if (strcmp(value, "Get_Sink_Cap") == 0) send_ctrl(t, MM_PD_GET_SINK_CAP);
        else if (strcmp(value, "Get_Source_Cap_Extended") == 0) send_ctrl(t, MM_PD_GET_SOURCE_CAP_EXT);
        else if (strcmp(value, "Get_Status") == 0) send_ctrl(t, 0x12u);
        else if (strcmp(value, "Soft_Reset") == 0) {
            protocol_reset();
            g.soft_reset_sent = MM_TRUE;
            send_ctrl(t, MM_PD_SOFT_RESET);
        } else if (strcmp(value, "Discover_Identity") == 0) {
            mm_u32 vdm = 0xff008001u | ((mm_u32)(g.rev >= 2 ? 1u : 0u) << 13); /* PD SID, structured, REQ */
            send_msg(t, MM_PD_VENDOR_DEFINED, &vdm, 1u);
        } else if (strcmp(value, "Hard_Reset") == 0) send_hard_reset(t);
        else {
            snprintf(err, err_len, "send: Get_Source_Cap, Get_Sink_Cap, Get_Source_Cap_Extended, Get_Status, "
                                   "Soft_Reset, Discover_Identity, Hard_Reset");
            return MM_FALSE;
        }
        return MM_TRUE;
    } else {
        char *end = 0;
        long v = strtol(value, &end, 0);
        if (end == value || *end != '\0' || v < 0) {
            snprintf(err, err_len, "%s: a number >= 0", name);
            return MM_FALSE;
        }
        if (strcmp(name, "pd") == 0) g.pd = v ? 1 : 0;
        else if (strcmp(name, "rev") == 0 && (v == 2 || v == 3)) g.rev = (int)v - 1;
        else if (strcmp(name, "req") == 0 && v >= 1 && v <= 7) g.req = (mm_u32)v;
        else if (strcmp(name, "t_receive_us") == 0 && v > 0) g.t_receive_us = (mm_u32)v;
        else {
            snprintf(err, err_len, "partner settings: partner, rp, flip, emarker, src_mv, debounce_ms, vbus_on_ms, "
                                   "drp_ms, pd, rev, pdos, req, t_receive_us, send");
            return MM_FALSE;
        }
    }
    logf_pd(t, "%s = %s", name, value);
    return MM_TRUE;
}
