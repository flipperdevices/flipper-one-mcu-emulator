/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * USB PD for the partner on the far end of the cable (rp2350_typec.c): a
 * protocol layer, a simple policy that reaches a contract either way, power
 * and data role swaps, and faults a test asks for.  It talks on SOP only;
 * SOP'/SOP'' frames (cable plugs) get no answer yet.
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
 * as a source VBUS off after 30 ms, back to 5 V after tSrcRecover (700 ms),
 * capabilities again; as a sink, wait for them.
 * As a sink (attached): waits for Source_Capabilities, Requests PDO `req`
 * (1) at its full current, expects Accept within 30 ms and PS_RDY within
 * 550 ms (else Hard Reset); answers Get_Sink_Cap with one 5 V/3 A PDO.
 * Either role: Soft_Reset gets Accept (and, as a source, the capabilities);
 * anything else Not_Supported (Reject at revision 2.0).
 *
 * Swaps, from a ready contract, ours (`send PR_Swap`, `send DR_Swap`) or the
 * firmware's (Accept):
 *   PR_Swap as the source: 30 ms after Accept VBUS off; at vSafe0V (0.8 V)
 *   it presents Rd and sends PS_RDY; the firmware's PS_RDY within 480 ms
 *   (else Hard Reset) makes it a sink waiting for capabilities.
 *   PR_Swap as the sink: waits for the firmware's PS_RDY (750 ms), then
 *   presents Rp, VBUS on 30 ms later, PS_RDY, capabilities 50 ms after that.
 *   The Type-C side does not detach while a swap is under way.
 *   DR_Swap: the data roles flip once Accept is through.
 *   VCONN_Swap and the rest: Not_Supported.
 *
 * Faults (`set fault <rule>`, `set fault clear`), rule = dir:message:action[:n]
 * with message a name as in the log (Request, PS_RDY, Get_Source_Cap_Extended,
 * ...) and n the times it applies (default: always):
 *   rx:<msg>:no_goodcrc   no GoodCRC (and nothing else) for it
 *   rx:<msg>:ignore       GoodCRC, then nothing
 *   rx:<msg>:reject | not_supported | wait   that answer instead
 *   rx:<msg>:delay=<ms>   the usual answer, that much later
 *   rx:<msg>:hard_reset   a Hard Reset instead of an answer
 *   tx:<msg>:bad_crc      sent with a CRC that does not match
 *   tx:<msg>:bad_id       sent with the MessageID of its last message
 *   tx:<msg>:skip         not sent at all (as if it never decided to)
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
 *                     Discover_Identity (a structured VDM), PR_Swap, DR_Swap,
 *                     VCONN_Swap, Hard_Reset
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
#define MAX_RULES 8u

#define T_DR_SWAP 0x09u
#define T_PR_SWAP 0x0au
#define T_VCONN_SWAP 0x0bu
#define T_WAIT 0x0cu

enum pstate {
    ST_OFF = 0,
    ST_SRC_SEND_CAPS, ST_SRC_WAIT_REQUEST, ST_SRC_TRANSITION, ST_SRC_READY, ST_SRC_HARD_RESET,
    ST_SNK_WAIT_CAPS, ST_SNK_WAIT_ACCEPT, ST_SNK_WAIT_PS_RDY, ST_SNK_READY,
    ST_PRS_SEND,        /* its PR_Swap is out, waiting for the answer */
    ST_PRS_SRC_OFF,     /* source going off, then Rd and PS_RDY */
    ST_PRS_WAIT_NEW_SRC,/* now a sink: the firmware's PS_RDY */
    ST_PRS_SNK_WAIT_OFF,/* sink: the firmware's PS_RDY once it is off */
    ST_PRS_SRC_ON,      /* now a source: VBUS on, then PS_RDY */
    ST_DRS_SEND         /* its DR_Swap is out */
};

static const char *const k_state[] = {"off", "send caps", "wait request", "transition", "ready", "hard reset",
                                      "wait caps", "wait accept", "wait PS_RDY", "ready",
                                      "PR_Swap sent", "PR_Swap: source off", "PR_Swap: wait for the new source",
                                      "PR_Swap: wait for the source to go off", "PR_Swap: source on",
                                      "DR_Swap sent"};

enum { A_NO_GOODCRC = 1, A_IGNORE, A_REJECT, A_NOT_SUPPORTED, A_WAIT, A_DELAY, A_HARD_RESET, A_BAD_CRC, A_BAD_ID,
       A_SKIP };

struct rule {
    int rx;           /* 1: on receiving it, 0: on sending it */
    char msg[40];
    int action;
    mm_u32 arg;
    int left;         /* times still to apply, -1: always */
};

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
    mm_bool dfp;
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
    struct rule rules[MAX_RULES];
    mm_u32 nrules;
    struct mm_pd_frame delayed;
    struct mm_rp2350_ev ev_receive;
    struct mm_rp2350_ev ev_policy;
    struct mm_rp2350_ev ev_delayed;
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

/* ---- faults ---- */

/* the first rule for this message whose action is in the mask (1 << action);
 * using it counts one of its times */
static struct rule *find_rule(int rx, mm_u16 h, mm_u32 actions)
{
    const char *name = mm_pd_msg_name(h);
    mm_u32 i;
    for (i = 0; i < g.nrules; i++) {
        struct rule *r = &g.rules[i];
        if (r->rx == rx && r->left != 0 && (actions & (1u << r->action)) && strcmp(r->msg, name) == 0) {
            if (r->left > 0) r->left--;
            return r;
        }
    }
    return 0;
}

static mm_bool parse_rule(const char *v)
{
    struct rule r;
    char buf[96], *f[4], *p;
    int n = 0;
    char *dir, *msg, *act, *cnt;
    if (g.nrules >= MAX_RULES || strlen(v) >= sizeof(buf)) return MM_FALSE;
    strcpy(buf, v);
    p = buf;
    while (n < 4) {
        char *c = strchr(p, ':');
        f[n++] = p;
        if (c == 0) break;
        *c = '\0';
        p = c + 1;
    }
    while (n < 4) f[n++] = 0;
    dir = f[0];
    msg = f[1];
    act = f[2];
    cnt = f[3];
    if (dir == 0 || msg == 0 || act == 0 || strlen(msg) >= sizeof(r.msg)) return MM_FALSE;
    memset(&r, 0, sizeof(r));
    if (strcmp(dir, "rx") == 0) r.rx = 1;
    else if (strcmp(dir, "tx") != 0) return MM_FALSE;
    strcpy(r.msg, msg);
    if (r.rx && strcmp(act, "no_goodcrc") == 0) r.action = A_NO_GOODCRC;
    else if (r.rx && strcmp(act, "ignore") == 0) r.action = A_IGNORE;
    else if (r.rx && strcmp(act, "reject") == 0) r.action = A_REJECT;
    else if (r.rx && strcmp(act, "not_supported") == 0) r.action = A_NOT_SUPPORTED;
    else if (r.rx && strcmp(act, "wait") == 0) r.action = A_WAIT;
    else if (r.rx && strncmp(act, "delay=", 6) == 0) {
        r.action = A_DELAY;
        r.arg = (mm_u32)strtoul(act + 6, 0, 0);
    } else if (r.rx && strcmp(act, "hard_reset") == 0) r.action = A_HARD_RESET;
    else if (!r.rx && strcmp(act, "bad_crc") == 0) r.action = A_BAD_CRC;
    else if (!r.rx && strcmp(act, "bad_id") == 0) r.action = A_BAD_ID;
    else if (!r.rx && strcmp(act, "skip") == 0) r.action = A_SKIP;
    else return MM_FALSE;
    r.left = cnt != 0 ? (int)strtol(cnt, 0, 0) : -1;
    if (r.left == 0) return MM_FALSE;
    g.rules[g.nrules++] = r;
    return MM_TRUE;
}

/* ---- protocol ---- */

static mm_u16 header(mm_u32 type, mm_u32 ndo, mm_u32 id)
{
    mm_u16 h = (mm_u16)(type & 0x1fu);
    if (g.dfp) h |= (mm_u16)(1u << 5);
    if (g.role == MM_PD_ROLE_SRC) h |= (mm_u16)(1u << 8);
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
    mm_rp2350_ev_cancel(&g.ev_delayed);
    mm_typec_pd_partner_flush();
}

static void tx_done(mm_u64 t, mm_u32 type, mm_u32 ndo, mm_bool ok);

/* one attempt on the wire, faults applied */
static void put_on_wire(mm_u64 t, mm_bool retry)
{
    struct mm_pd_frame f = g.tx;
    struct rule *r = find_rule(0, mm_pd_header(&f), 1u << A_BAD_CRC);
    if (r != 0 && r->action == A_BAD_CRC) {
        f.crc_ok = MM_FALSE;
        logf_pd(t, "fault: %s with a bad CRC", mm_pd_msg_name(mm_pd_header(&f)));
    }
    logf_pd(t, "-> %s id=%lu%s", mm_pd_msg_name(mm_pd_header(&f)), (unsigned long)MM_PD_HDR_ID(mm_pd_header(&f)),
            retry ? " (retry)" : "");
    mm_typec_pd_partner_send(t, &f);
}

static void transmit_next(mm_u64 t)
{
    struct outmsg m;
    struct rule *r;
    mm_u32 i, id;
    if (g.waiting || g.outq_n == 0u) return;
    m = g.outq[0];
    for (i = 1; i < g.outq_n; i++) g.outq[i - 1u] = g.outq[i];
    g.outq_n--;
    r = find_rule(0, m.header, (1u << A_SKIP) | (1u << A_BAD_ID));
    if (r != 0 && r->action == A_SKIP) {
        logf_pd(t, "fault: %s not sent", mm_pd_msg_name(m.header));
        transmit_next(t);
        return;
    }
    id = g.tx_id;
    if (r != 0 && r->action == A_BAD_ID) {
        id = (g.tx_id - 1u) & 7u;
        logf_pd(t, "fault: %s with MessageID %lu again", mm_pd_msg_name(m.header), (unsigned long)id);
    }
    build(&g.tx, (mm_u16)(m.header | ((id & 7u) << 9)), m.obj, m.ndo);
    g.retries = 0u;
    g.waiting = MM_TRUE;
    put_on_wire(t, MM_FALSE);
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
        obj[i] = ((g.pdo_mv[i] / 50u) << 10) | (g.pdo_ma[i] / 10u) |
                 (i == 0u ? ((1u << 29) | (1u << 26) | (1u << 25)) : 0u); /* DRP, USB comms, DRD */
    send_msg(t, MM_PD_SOURCE_CAP, obj, g.npdo);
}

static void src_vbus(mm_u64 t, mm_u32 mv)
{
    mm_rp2350_vbus_set_source(MM_RP2350_VBUS_PARTNER, mv);
    logf_pd(t, "VBUS %lu mV", (unsigned long)mv);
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
        put_on_wire(at, MM_TRUE);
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

/* ---- roles ---- */

static void become(mm_u64 t, int role)
{
    g.role = role;
    mm_typec_partner_become(t, role);
    logf_pd(t, "now a %s", role == MM_PD_ROLE_SRC ? "source" : "sink");
}

static void swap_over(mm_u64 t)
{
    mm_typec_hold(t, MM_FALSE);
}

/* ---- hard reset ---- */

static void hard_reset(mm_u64 t, const char *why)
{
    logf_pd(t, "Hard Reset (%s)", why);
    protocol_reset();
    swap_over(t);
    g.caps_count = 0u;
    g.dfp = g.role == MM_PD_ROLE_SRC ? MM_TRUE : MM_FALSE;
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

/* ---- what happens when a message of its own is through, or not ---- */

static void tx_done(mm_u64 t, mm_u32 type, mm_u32 ndo, mm_bool ok)
{
    mm_bool ctrl = ndo == 0u ? MM_TRUE : MM_FALSE;
    if (!ok) {
        if (ctrl && type == MM_PD_SOFT_RESET) {
            logf_pd(t, "Soft_Reset not acknowledged: %s", "Hard Reset");
            send_hard_reset(t);
            return;
        }
        if (g.st == ST_SRC_SEND_CAPS && type == MM_PD_SOURCE_CAP && !ctrl) {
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
    if (type == MM_PD_SOURCE_CAP && !ctrl && g.st == ST_SRC_SEND_CAPS) {
        set_st(t, ST_SRC_WAIT_REQUEST);
        arm_ms(t, 30u); /* tSenderResponse */
    } else if (ctrl && type == MM_PD_ACCEPT && g.st == ST_SRC_TRANSITION) {
        arm_ms(t, 30u); /* tSrcTransition */
    } else if (ctrl && type == MM_PD_PS_RDY && g.st == ST_SRC_TRANSITION) {
        set_st(t, ST_SRC_READY);
        logf_pd(t, "contract: %lu mV", (unsigned long)g.contract_mv);
    } else if (type == MM_PD_REQUEST && !ctrl && g.st == ST_SNK_WAIT_ACCEPT) {
        arm_ms(t, 30u); /* tSenderResponse */
    } else if (ctrl && (type == T_PR_SWAP || type == T_DR_SWAP) && (g.st == ST_PRS_SEND || g.st == ST_DRS_SEND)) {
        arm_ms(t, 30u); /* tSenderResponse */
    } else if (ctrl && type == MM_PD_ACCEPT && g.st == ST_PRS_SRC_OFF) {
        arm_ms(t, 30u); /* tSrcTransition, then VBUS off */
    } else if (ctrl && type == MM_PD_ACCEPT && g.st == ST_PRS_SNK_WAIT_OFF) {
        arm_ms(t, 750u); /* tPSSourceOff */
    } else if (ctrl && type == MM_PD_ACCEPT && g.st == ST_DRS_SEND) {
        /* not reached: an Accept of ours is an answer */
    } else if (ctrl && type == MM_PD_PS_RDY && g.st == ST_PRS_WAIT_NEW_SRC) {
        arm_ms(t, 480u); /* tPSSourceOn */
    } else if (ctrl && type == MM_PD_PS_RDY && g.st == ST_PRS_SRC_ON) {
        swap_over(t);
        set_st(t, ST_SRC_SEND_CAPS);
        arm_ms(t, 50u);
    }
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
    case ST_PRS_SRC_OFF:
        if (mm_rp2350_vbus_source(MM_RP2350_VBUS_PARTNER) != 0u) {
            src_vbus(at, 0u);
            arm_ms(at, 5u);
        } else if (mm_rp2350_vbus_mv() > 800u) {
            arm_ms(at, 5u); /* down to vSafe0V */
        } else {
            become(at, MM_PD_ROLE_SNK);
            set_st(at, ST_PRS_WAIT_NEW_SRC);
            send_ctrl(at, MM_PD_PS_RDY);
        }
        break;
    case ST_PRS_SRC_ON:
        src_vbus(at, 5000u);
        g.contract_mv = 5000u;
        send_ctrl(at, MM_PD_PS_RDY);
        break;
    case ST_SNK_WAIT_CAPS:
    case ST_SNK_WAIT_ACCEPT:
    case ST_SNK_WAIT_PS_RDY:
    case ST_PRS_SEND:
    case ST_DRS_SEND:
    case ST_PRS_WAIT_NEW_SRC:
    case ST_PRS_SNK_WAIT_OFF:
        logf_pd(at, "timed out in %s", k_state[g.st]);
        if (g.st == ST_PRS_SEND || g.st == ST_DRS_SEND) {
            set_st(at, g.role == MM_PD_ROLE_SRC ? ST_SRC_READY : ST_SNK_READY);
            break;
        }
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

static mm_bool ready(void)
{
    return (g.st == ST_SRC_READY || g.st == ST_SNK_READY) ? MM_TRUE : MM_FALSE;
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

/* an answer to its own PR_Swap or DR_Swap */
static void swap_answer(mm_u64 t, mm_u32 type)
{
    mm_bool pr = g.st == ST_PRS_SEND ? MM_TRUE : MM_FALSE;
    mm_rp2350_ev_cancel(&g.ev_policy);
    if (type != MM_PD_ACCEPT) {
        logf_pd(t, "%s refused", pr ? "PR_Swap" : "DR_Swap");
        set_st(t, g.role == MM_PD_ROLE_SRC ? ST_SRC_READY : ST_SNK_READY);
        return;
    }
    if (!pr) {
        g.dfp = g.dfp ? MM_FALSE : MM_TRUE;
        logf_pd(t, "DR_Swap done: now %s", g.dfp ? "DFP" : "UFP");
        set_st(t, g.role == MM_PD_ROLE_SRC ? ST_SRC_READY : ST_SNK_READY);
        return;
    }
    mm_typec_hold(t, MM_TRUE);
    if (g.role == MM_PD_ROLE_SRC) {
        set_st(t, ST_PRS_SRC_OFF);
        arm_ms(t, 30u);
    } else {
        set_st(t, ST_PRS_SNK_WAIT_OFF);
        arm_ms(t, 750u);
    }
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
    if (ctrl && type == MM_PD_ACCEPT && g.soft_reset_sent) {
        g.soft_reset_sent = MM_FALSE;
        if (g.role == MM_PD_ROLE_SRC) {
            set_st(t, ST_SRC_SEND_CAPS);
            arm_ms(t, 1u);
        }
        return;
    }
    /* swaps */
    if ((g.st == ST_PRS_SEND || g.st == ST_DRS_SEND) && ctrl &&
        (type == MM_PD_ACCEPT || type == MM_PD_REJECT || type == T_WAIT || type == MM_PD_NOT_SUPPORTED)) {
        swap_answer(t, type);
        return;
    }
    if (ctrl && type == T_PR_SWAP && ready()) {
        mm_typec_hold(t, MM_TRUE);
        mm_rp2350_ev_cancel(&g.ev_policy);
        set_st(t, g.role == MM_PD_ROLE_SRC ? ST_PRS_SRC_OFF : ST_PRS_SNK_WAIT_OFF);
        send_ctrl(t, MM_PD_ACCEPT);
        return;
    }
    if (ctrl && type == T_DR_SWAP && ready()) {
        send_ctrl(t, MM_PD_ACCEPT);
        g.dfp = g.dfp ? MM_FALSE : MM_TRUE;
        logf_pd(t, "DR_Swap done: now %s", g.dfp ? "DFP" : "UFP");
        return;
    }
    if (ctrl && type == MM_PD_PS_RDY && g.st == ST_PRS_WAIT_NEW_SRC) {
        mm_rp2350_ev_cancel(&g.ev_policy);
        swap_over(t);
        set_st(t, ST_SNK_WAIT_CAPS);
        arm_ms(t, 3000u);
        return;
    }
    if (ctrl && type == MM_PD_PS_RDY && g.st == ST_PRS_SNK_WAIT_OFF) {
        mm_rp2350_ev_cancel(&g.ev_policy);
        become(t, MM_PD_ROLE_SRC);
        set_st(t, ST_PRS_SRC_ON);
        arm_ms(t, 30u);
        return;
    }
    if (g.role == MM_PD_ROLE_SRC) {
        if (!ctrl && !MM_PD_HDR_EXT(h) && type == MM_PD_REQUEST) src_request(t, mm_pd_object(f, 0u));
        else if (ctrl && type == MM_PD_GET_SOURCE_CAP) {
            set_st(t, ST_SRC_SEND_CAPS);
            send_caps(t);
        } else if (ctrl && (type == MM_PD_NOT_SUPPORTED || type == MM_PD_REJECT || type == MM_PD_ACCEPT)) {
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
    } else if (ctrl && (type == MM_PD_REJECT || type == T_WAIT) && g.st == ST_SNK_WAIT_ACCEPT) {
        mm_rp2350_ev_cancel(&g.ev_policy);
        set_st(t, ST_SNK_READY);
    } else if (ctrl && type == MM_PD_PS_RDY && g.st == ST_SNK_WAIT_PS_RDY) {
        mm_rp2350_ev_cancel(&g.ev_policy);
        set_st(t, ST_SNK_READY);
        logf_pd(t, "contract: %lu mV", (unsigned long)g.contract_mv);
    } else if (ctrl && type == MM_PD_GET_SINK_CAP) {
        mm_u32 pdo = ((5000u / 50u) << 10) | (3000u / 10u) | (1u << 29) | (1u << 26) | (1u << 25);
        send_msg(t, MM_PD_SINK_CAP, &pdo, 1u);
    } else if (ctrl && (type == MM_PD_NOT_SUPPORTED || type == MM_PD_REJECT || type == MM_PD_ACCEPT)) {
        /* an answer to something it sent */
    } else {
        not_supported(t);
    }
}

static void on_delayed(void *ctx, mm_u64 at)
{
    (void)ctx;
    policy_rx(at, &g.delayed);
}

void mm_pd_partner_rx(mm_u64 t, const struct mm_pd_frame *f)
{
    mm_u16 h;
    struct mm_pd_frame ack;
    struct rule *r;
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
    r = find_rule(1, h, 1u << A_NO_GOODCRC);
    if (r != 0) {
        logf_pd(t, "<- %s id=%lu, fault: no GoodCRC", mm_pd_msg_name(h), (unsigned long)MM_PD_HDR_ID(h));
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
    r = find_rule(1, h, (1u << A_IGNORE) | (1u << A_REJECT) | (1u << A_NOT_SUPPORTED) | (1u << A_WAIT) |
                            (1u << A_DELAY) | (1u << A_HARD_RESET));
    if (r != 0) {
        switch (r->action) {
        case A_IGNORE:
            logf_pd(t, "fault: %s ignored", mm_pd_msg_name(h));
            mm_rp2350_ev_cancel(&g.ev_policy); /* it has the message: its own wait is over */
            return;
        case A_REJECT:
        case A_NOT_SUPPORTED:
        case A_WAIT:
            logf_pd(t, "fault: %s answered with %s", mm_pd_msg_name(h),
                    r->action == A_REJECT ? "Reject" : r->action == A_WAIT ? "Wait" : "Not_Supported");
            send_ctrl(t, r->action == A_REJECT ? MM_PD_REJECT : r->action == A_WAIT ? T_WAIT : MM_PD_NOT_SUPPORTED);
            return;
        case A_DELAY:
            logf_pd(t, "fault: %s answered %lu ms late", mm_pd_msg_name(h), (unsigned long)r->arg);
            g.delayed = *f;
            mm_rp2350_ev_cancel(&g.ev_policy); /* it has the message: its own wait is over */
            mm_rp2350_ev_arm(&g.ev_delayed, t + mm_rp2350_us_to_cycles((mm_u64)r->arg * 1000u));
            return;
        case A_HARD_RESET:
            logf_pd(t, "fault: Hard Reset instead of an answer to %s", mm_pd_msg_name(h));
            send_hard_reset(t);
            return;
        default:
            break;
        }
    }
    policy_rx(t, f);
}

static void init_once(void)
{
    if (g.init) return;
    g.init = MM_TRUE;
    mm_rp2350_ev_init(&g.ev_receive, on_receive_timeout, 0);
    mm_rp2350_ev_init(&g.ev_policy, on_policy, 0);
    mm_rp2350_ev_init(&g.ev_delayed, on_delayed, 0);
}

void mm_pd_partner_role(mm_u64 t, int role)
{
    init_once();
    g.role = role;
    g.dfp = role == MM_PD_ROLE_SRC ? MM_TRUE : MM_FALSE;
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

static mm_bool send_cmd(mm_u64 t, const char *value)
{
    if (strcmp(value, "Get_Source_Cap") == 0) send_ctrl(t, MM_PD_GET_SOURCE_CAP);
    else if (strcmp(value, "Get_Sink_Cap") == 0) send_ctrl(t, MM_PD_GET_SINK_CAP);
    else if (strcmp(value, "Get_Source_Cap_Extended") == 0) send_ctrl(t, MM_PD_GET_SOURCE_CAP_EXT);
    else if (strcmp(value, "Get_Status") == 0) send_ctrl(t, 0x12u);
    else if (strcmp(value, "VCONN_Swap") == 0) send_ctrl(t, T_VCONN_SWAP);
    else if (strcmp(value, "PR_Swap") == 0 || strcmp(value, "DR_Swap") == 0) {
        if (!ready()) return MM_FALSE;
        set_st(t, value[0] == 'P' ? ST_PRS_SEND : ST_DRS_SEND);
        send_ctrl(t, value[0] == 'P' ? T_PR_SWAP : T_DR_SWAP);
    } else if (strcmp(value, "Soft_Reset") == 0) {
        protocol_reset();
        g.soft_reset_sent = MM_TRUE;
        send_ctrl(t, MM_PD_SOFT_RESET);
    } else if (strcmp(value, "Discover_Identity") == 0) {
        mm_u32 vdm = 0xff008001u | ((mm_u32)(g.rev >= 2 ? 1u : 0u) << 13); /* PD SID, structured, REQ */
        send_msg(t, MM_PD_VENDOR_DEFINED, &vdm, 1u);
    } else if (strcmp(value, "Hard_Reset") == 0) send_hard_reset(t);
    else return MM_FALSE;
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
    } else if (strcmp(name, "fault") == 0) {
        if (strcmp(value, "clear") == 0) g.nrules = 0u;
        else if (!parse_rule(value)) {
            snprintf(err, err_len, "fault: clear, or rx:<message>:no_goodcrc|ignore|reject|not_supported|wait|"
                                   "delay=<ms>|hard_reset[:n], tx:<message>:bad_crc|bad_id|skip[:n] (at most %u)",
                     (unsigned)MAX_RULES);
            return MM_FALSE;
        }
    } else if (strcmp(name, "send") == 0) {
        if (g.role == MM_PD_ROLE_NONE || !g.pd) {
            snprintf(err, err_len, "send: the partner is not attached or does not speak PD");
            return MM_FALSE;
        }
        logf_pd(t, "send %s (test)", value);
        if (!send_cmd(t, value)) {
            snprintf(err, err_len, "send: Get_Source_Cap, Get_Sink_Cap, Get_Source_Cap_Extended, Get_Status, "
                                   "Soft_Reset, Discover_Identity, PR_Swap, DR_Swap (from a ready contract), "
                                   "VCONN_Swap, Hard_Reset");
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
                                   "drp_ms, pd, rev, pdos, req, t_receive_us, fault, send");
            return MM_FALSE;
        }
    }
    logf_pd(t, "%s = %s", name, value);
    return MM_TRUE;
}
