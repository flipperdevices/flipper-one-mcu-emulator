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
 * an answer to a request of its own (Sink_Capabilities, Status, ...) is
 * taken silently; anything else Not_Supported (Reject at revision 2.0).
 *
 * Swaps, from a ready contract, ours (`send PR_Swap`, `send DR_Swap`) or the
 * firmware's (Accept):
 *   PR_Swap as the source: 30 ms after Accept VBUS off; at vSafe0V (0.8 V)
 *   it presents Rd and sends PS_RDY; the firmware's PS_RDY within 480 ms
 *   (else Hard Reset) makes it a sink waiting for capabilities.
 *   PR_Swap as the sink: waits for the firmware's PS_RDY (750 ms), then
 *   presents Rp, VBUS on 30 ms later, PS_RDY, capabilities 50 ms after that.
 *   The Type-C side does not detach while a swap is under way, unless the
 *   port opens its CC pins for 5 ms (Error Recovery).
 *   DR_Swap: the data roles flip once Accept is through.
 *   VCONN_Swap (ours, `send VCONN_Swap`, or the firmware's: Accept): if it
 *   has VCONN, it waits for the port's PS_RDY (200 ms, tVCONNSourceTimeout,
 *   else Hard Reset) and turns VCONN off; if not, it turns VCONN on and
 *   sends PS_RDY 5 ms after the Accept (`tx:PS_RDY:skip` holds it off).  A
 *   Hard Reset or a new attach gives VCONN back to the source (`vconn`).
 *   The rest: Not_Supported.
 *
 * Structured VDMs on SOP (`dp 1`, a DisplayPort monitor, UFP_D): Discover
 * Identity (a PDUSB peripheral with modal operation), Discover SVIDs (0xFF01),
 * Discover Modes (one DP mode: UFP_D, DP signalling, receptacle, the pin
 * assignments of `dp_pins`, default CDE), Enter Mode / Exit Mode on object
 * position 1, DisplayPort Status Update (its status: UFP_D connected, HPD) and
 * Configure (ACK for a supported pin assignment, NAK otherwise) get ACK;
 * everything else NAK.  `hpd 0|1` sends Attention with the new status while in
 * the mode.  With `dp 0` Discover Identity is ACKed (no modal operation) and
 * the rest is NAK.
 *
 * With `dp_source 1` it is a DisplayPort source too: once a contract is in
 * place and it is the DFP, 50 ms later it goes through Discover Identity,
 * SVIDs, Modes, Enter Mode, DP Status Update and Configure (pin assignment
 * C, else E, else D of what the other side offers as UFP_D), each answer
 * within tVDMSenderResponse (30 ms); a NAK, BUSY, Not_Supported, Reject or no
 * answer stops it, logged.
 *
 * The cable (`emarker 1` on the Type-C side) answers on SOP' while it has
 * VCONN (ours on its VCONN pin, or the partner's as a source with `vconn 1`):
 * GoodCRC, and Discover Identity ACKed as a passive USB-C cable, 20 V,
 * `cable_ma` 3000 or 5000, USB 3.2 Gen 2; other VDMs NAK, Soft_Reset Accept.
 * `cable active`: an active cable (VDO 1.3, both plugs VCONN-powered), whose
 * far plug answers on SOP'' too (GoodCRC, VDMs NAK).  The cable does not
 * retry and keeps no state but its MessageIDs.
 *
 * Faults (`set fault <rule>`, `set fault clear`), rule = dir:message:action[:n]
 * with message a name as in the log (Request, PS_RDY, Get_Source_Cap_Extended,
 * ...) and n the times it applies (default: always):
 *   rx:<msg>:no_goodcrc   no GoodCRC (and nothing else) for it
 *   rx:<msg>:silent       no GoodCRC, but taken as received (acts on it)
 *   rx:<msg>:goodcrc_bad_crc   its GoodCRC with a CRC that does not match
 *   rx:<msg>:goodcrc_bad_id    its GoodCRC with the next MessageID
 *   rx:<msg>:ignore       GoodCRC, then nothing
 *   rx:<msg>:reject | not_supported | wait   that answer instead
 *   rx:<msg>:delay=<ms>   the usual answer, that much later
 *   rx:<msg>:hard_reset   a Hard Reset instead of an answer
 *   rx:<msg>:send=<what>[@us]  instead of the answer, `send <what>` that long
 *                         after the end of its GoodCRC (default 0); `answer`
 *                         is the usual answer, late
 *   tx:<msg>:bad_crc      sent with a CRC that does not match
 *   tx:<msg>:bad_id       sent with the MessageID of its last message
 *   tx:<msg>:skip         not sent at all (as if it never decided to); a
 *                         skipped PS_RDY of a PR_Swap as the source keeps Rp
 *   tx:<msg>:replace=<what>    `send <what>` instead
 *
 * Settings (`monitor dev pio 0x22 set ...`):
 *   pd 0|1            speaks PD (1) or is a Type-C-only device
 *   rev 3|2|4         specification revision in its headers (3; 4 is 11b,
 *                     reserved, as CTS SNK3.6 sends it)
 *   pdos 5000:3000,9000:3000,...   its Source_Capabilities (fixed supplies,
 *                     mV:mA; default 5 V and 9 V at 3 A; the first gets the
 *                     DRP, USB comms and DRD bits); an entry 0x<hex> is a
 *                     whole PDO as given, any type (a Request for a PPS
 *                     APDO within its range is taken, VBUS to the asked
 *                     voltage; for any other not fixed one, Reject); a
 *                     list of whole PDOs may start with anything, for a
 *                     sink to refuse
 *   req <n>           the PDO a sink partner Requests (1)
 *   rdo 0x<hex>       the Request a sink partner sends, as given (0: built
 *                     from `req`, at the PDO's full current, USB comms)
 *   snk_pdos 0x<hex>,...|default   its Sink_Capabilities (default one 5 V
 *                     3 A PDO with DRP, USB comms and DRD)
 *   its own timing, us: t_first_caps_us (150000, attach or VBUS back after a
 *                     Hard Reset to Source_Capabilities), t_caps_retry_us
 *                     (150000), t_src_transition_us (30000, Accept through
 *                     to the VBUS step), t_ps_rdy_us (0: VBUS step + 20 ms;
 *                     else Accept through to PS_RDY), t_prs_vbus_off_us
 *                     (30000, PR_Swap as the source: Accept through to VBUS
 *                     off), t_prs_ps_rdy_us (0; else its PS_RDY no earlier
 *                     than this after that Accept)
 *   t_receive_us <us> how long it waits for GoodCRC (1100)
 *   dp 0|1, dp_source 0|1, dp_pins <C|D|E...>, hpd 0|1, vconn 0|1,
 *   cable passive|active, cable_ma 3000|5000
 *   send <message>    sends now: any control message by name (Accept,
 *                     PS_RDY, Get_Status, ...), Soft_Reset, Hard_Reset,
 *                     Discover_Identity (a structured VDM), PR_Swap, DR_Swap,
 *                     VCONN_Swap (from a contract), Sink_Capabilities, a raw message
 *                     `0x<header>[,0x<object>...]` (its own MessageID put
 *                     in); the same after SOP1:, SOP2:, SOP1_DBG: or
 *                     SOP2_DBG: goes out as given on that SOP*, once;
 *                     Cable_Reset; Request (as a sink with a
 *                     contract: PDO `req` of the last Source_Capabilities
 *                     again, a renegotiation); Source_Capabilities (as a
 *                     source with a contract: its PDOs again, a Soft_Reset if
 *                     they get no GoodCRC)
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
    ST_DRS_SEND,        /* its DR_Swap is out */
    ST_VCS_SEND,        /* its VCONN_Swap is out */
    ST_VCS_WAIT_OFF,    /* VCONN_Swap, it has VCONN: the port's PS_RDY */
    ST_VCS_ON           /* VCONN_Swap, it takes VCONN: on, then PS_RDY */
};

static const char *const k_state[] = {"off", "send caps", "wait request", "transition", "ready", "hard reset",
                                      "wait caps", "wait accept", "wait PS_RDY", "ready",
                                      "PR_Swap sent", "PR_Swap: source off", "PR_Swap: wait for the new source",
                                      "PR_Swap: wait for the source to go off", "PR_Swap: source on",
                                      "DR_Swap sent", "VCONN_Swap sent", "VCONN_Swap: wait for PS_RDY",
                                      "VCONN_Swap: VCONN on"};

/* steps of its own DisplayPort discovery */
enum { DPS_NONE = 0, DPS_START, DPS_ID, DPS_SVIDS, DPS_MODES, DPS_ENTER, DPS_STATUS, DPS_CONFIG, DPS_DONE };

enum { A_NO_GOODCRC = 1, A_IGNORE, A_REJECT, A_NOT_SUPPORTED, A_WAIT, A_DELAY, A_HARD_RESET, A_BAD_CRC, A_BAD_ID,
       A_SKIP, A_SEND, A_REPLACE, A_GCRC_BAD_CRC, A_GCRC_BAD_ID, A_SILENT };

struct rule {
    int rx;           /* 1: on receiving it, 0: on sending it */
    char msg[40];
    int action;
    mm_u32 arg;
    char send[64];    /* send=, replace=: what goes instead */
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
    mm_u32 pdo_raw[MAX_PDO]; /* as given (`pdos 0x...`), 0: built from mV and mA */
    mm_u32 npdo;
    mm_u32 req;
    mm_u32 rdo;     /* as given (`rdo 0x...`), 0: built from `req` */
    mm_u32 src_pdo[MAX_PDO]; /* the last Source_Capabilities it got, as a sink */
    mm_u32 src_npdo;
    mm_u32 t_receive_us;
    /* its own timing (us) */
    mm_u32 t_first_caps_us;     /* attach or VBUS back after a Hard Reset -> Source_Capabilities */
    mm_u32 t_caps_retry_us;     /* Source_Capabilities with no GoodCRC -> again */
    mm_u32 t_src_transition_us; /* its Accept through -> VBUS to the new level */
    mm_u32 t_ps_rdy_us;         /* its Accept through -> PS_RDY (0: VBUS step + 20 ms) */
    mm_u32 t_prs_vbus_off_us;   /* PR_Swap as the source: Accept through -> VBUS off */
    mm_u32 t_prs_ps_rdy_us;     /* PR_Swap as the source: Accept through -> PS_RDY at the earliest */
    mm_u64 accept_t;            /* when that Accept went through */
    mm_u32 snk_pdo[MAX_PDO];    /* its Sink_Capabilities (`snk_pdos`), none: one 5 V 3 A PDO */
    mm_u32 snk_npdo;
    /* a send after its GoodCRC (rx:<msg>:send=) */
    char after_send[64];
    mm_u32 after_us;
    mm_bool after_pending;      /* waiting for the GoodCRC to leave the wire */
    struct mm_rp2350_ev ev_after;
    mm_bool tx_repeat;          /* the frame out reuses the last MessageID (bad_id) */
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
    mm_bool readvertise; /* Source_Capabilities again with a contract in place */
    mm_u32 contract_mv;
    struct rule rules[MAX_RULES];
    mm_u32 nrules;
    struct mm_pd_frame delayed;
    /* DisplayPort */
    int dp;
    mm_u32 dp_pins;     /* UFP_D pin assignments, bit 2 C, 3 D, 4 E */
    int hpd;
    mm_bool dp_entered;
    mm_u32 dp_config;
    int dp_source;      /* as a DFP with a contract it starts DP discovery */
    int dps;            /* its discovery step, 0: none */
    mm_u32 dps_pin;     /* the pin assignment it will configure */
    struct mm_rp2350_ev ev_vdm;
    /* the cable plug */
    int vconn;          /* as a source it supplies VCONN at attach */
    int vconn_now;      /* -1: as `vconn` says; else after a VCONN_Swap */
    mm_u32 cable_ma;
    int cable_active;
    mm_u32 cable_tx_id[2];  /* SOP', SOP'' */
    int cable_rx_id[2];
    struct mm_rp2350_ev ev_receive;
    struct mm_rp2350_ev ev_policy;
    struct mm_rp2350_ev ev_delayed;
    mm_bool init;
} g = {.pd = 1, .rev = 2, .rx_id = -1, .req = 1, .t_receive_us = 1100u, .dp_pins = 0x1cu, .vconn = 1, .vconn_now = -1,
       .t_first_caps_us = 150000u, .t_caps_retry_us = 150000u, .t_src_transition_us = 30000u,
       .t_prs_vbus_off_us = 30000u,
       .cable_ma = 3000u, .cable_rx_id = {-1, -1},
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
    if (st != ST_SRC_SEND_CAPS) g.readvertise = MM_FALSE;
    g.st = st;
    logf_pd(t, "state: %s %s", g.role == MM_PD_ROLE_SNK ? "sink" : "source", k_state[st]);
}

static void arm_us(mm_u64 t, mm_u64 us)
{
    mm_rp2350_ev_arm(&g.ev_policy, t + mm_rp2350_us_to_cycles(us));
}

static void arm_ms(mm_u64 t, mm_u32 ms)
{
    arm_us(t, (mm_u64)ms * 1000u);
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
    char buf[128], *f[4], *p;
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
    else if (r.rx && strncmp(act, "send=", 5) == 0) {
        char *at = strchr(act, '@');
        r.action = A_SEND;
        if (at != 0) {
            *at = '\0';
            r.arg = (mm_u32)strtoul(at + 1, 0, 0);
        }
        if (strlen(act + 5) == 0u || strlen(act + 5) >= sizeof(r.send)) return MM_FALSE;
        strcpy(r.send, act + 5);
    } else if (!r.rx && strncmp(act, "replace=", 8) == 0) {
        r.action = A_REPLACE;
        if (strlen(act + 8) == 0u || strlen(act + 8) >= sizeof(r.send)) return MM_FALSE;
        strcpy(r.send, act + 8);
    } else if (r.rx && strcmp(act, "goodcrc_bad_crc") == 0) r.action = A_GCRC_BAD_CRC;
    else if (r.rx && strcmp(act, "goodcrc_bad_id") == 0) r.action = A_GCRC_BAD_ID;
    else if (r.rx && strcmp(act, "silent") == 0) r.action = A_SILENT;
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
    g.tx_repeat = MM_FALSE;
    g.outq_n = 0u;
    g.soft_reset_sent = MM_FALSE;
    g.readvertise = MM_FALSE;
    mm_rp2350_ev_cancel(&g.ev_receive);
    mm_rp2350_ev_cancel(&g.ev_delayed);
    g.after_pending = MM_FALSE; /* a fault's send=<what>@us: of this connection only */
    mm_rp2350_ev_cancel(&g.ev_after);
    mm_typec_pd_partner_flush(MM_TRUE);
}

static void tx_done(mm_u64 t, mm_u32 type, mm_u32 ndo, mm_bool ok);
static void dps_maybe_start(mm_u64 t);
static mm_bool send_cmd(mm_u64 t, const char *value);

/* MessageID after a message of its own is through or given up: a repeat
 * (bad_id) reused the last one, so the counter stays */
static void tx_id_next(void)
{
    if (!g.tx_repeat) g.tx_id = (g.tx_id + 1u) & 7u;
    g.tx_repeat = MM_FALSE;
}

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
    r = find_rule(0, m.header, (1u << A_SKIP) | (1u << A_BAD_ID) | (1u << A_REPLACE));
    if (r != 0 && r->action == A_SKIP) {
        logf_pd(t, "fault: %s not sent", mm_pd_msg_name(m.header));
        transmit_next(t);
        return;
    }
    if (r != 0 && r->action == A_REPLACE) {
        logf_pd(t, "fault: %s instead of %s", r->send, mm_pd_msg_name(m.header));
        if (!send_cmd(t, r->send)) logf_pd(t, "fault: cannot send %s now", r->send);
        transmit_next(t);
        return;
    }
    id = g.tx_id;
    g.tx_repeat = MM_FALSE;
    if (r != 0 && r->action == A_BAD_ID) {
        g.tx_repeat = MM_TRUE;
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
        obj[i] = g.pdo_raw[i] != 0u ? g.pdo_raw[i]
                                    : ((g.pdo_mv[i] / 50u) << 10) | (g.pdo_ma[i] / 10u) |
                                          (i == 0u ? ((1u << 29) | (1u << 26) | (1u << 25)) : 0u); /* DRP, USB comms, DRD */
    send_msg(t, MM_PD_SOURCE_CAP, obj, g.npdo);
}

static void send_snk_caps(mm_u64 t)
{
    mm_u32 pdo = ((5000u / 50u) << 10) | (3000u / 10u) | (1u << 29) | (1u << 26) | (1u << 25);
    if (g.snk_npdo != 0u) send_msg(t, MM_PD_SINK_CAP, g.snk_pdo, g.snk_npdo);
    else send_msg(t, MM_PD_SINK_CAP, &pdo, 1u);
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
    tx_id_next();
    tx_done(at, MM_PD_HDR_TYPE(h), MM_PD_HDR_NDO(h), MM_FALSE);
    transmit_next(at);
}

void mm_pd_partner_vbus_taken(mm_u64 t)
{
    if (g.st != ST_SRC_HARD_RESET) return;
    /* the tester owns VBUS from here: its off, tSrcRecover and on again
     * would undo what the test set */
    mm_rp2350_ev_cancel(&g.ev_policy);
    logf_pd(t, "Hard Reset VBUS cycle stopped: %s", "the tester set VBUS");
}

void mm_pd_partner_sent(mm_u64 t, const struct mm_pd_frame *f)
{
    mm_u16 h = mm_pd_header(f);
    if (g.after_pending && f->sop == MM_PD_SOP && MM_PD_HDR_TYPE(h) == MM_PD_GOODCRC && MM_PD_HDR_NDO(h) == 0u) {
        g.after_pending = MM_FALSE;
        mm_rp2350_ev_arm(&g.ev_after, t + mm_rp2350_us_to_cycles(g.after_us));
    }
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

static mm_bool vconn_on(void)
{
    return g.vconn_now >= 0 ? (g.vconn_now ? MM_TRUE : MM_FALSE)
                            : ((g.role == MM_PD_ROLE_SRC && g.vconn) ? MM_TRUE : MM_FALSE);
}

static void set_vconn(mm_u64 t, int on)
{
    g.vconn_now = on;
    logf_pd(t, "VCONN %s", on ? "on" : "off");
    mm_typec_partner_vconn(t);
}

static void to_ready(mm_u64 t)
{
    set_st(t, g.role == MM_PD_ROLE_SRC ? ST_SRC_READY : ST_SNK_READY);
}

/* a VCONN_Swap is accepted: hand VCONN over */
static void vconn_swap(mm_u64 t)
{
    if (vconn_on()) {
        set_st(t, ST_VCS_WAIT_OFF);
        arm_ms(t, 200u); /* tVCONNSourceTimeout */
    } else {
        set_st(t, ST_VCS_ON);
        arm_ms(t, 5u);
    }
}

static void swap_over(mm_u64 t)
{
    mm_typec_hold(t, MM_FALSE);
}

/* A PR_Swap done: PE_SRC_Startup and PE_SNK_Startup reset the protocol layer
 * (PD R3.2 9.2.3.1, 9.2.4.1), MessageIDs start over on both sides */
static void pr_swap_done(mm_u64 t)
{
    swap_over(t);
    g.tx_id = 0u;
    g.rx_id = -1;
}

/* ---- hard reset ---- */

static void hard_reset(mm_u64 t, const char *why)
{
    logf_pd(t, "Hard Reset (%s)", why);
    g.dp_entered = MM_FALSE; /* modes are exited */
    g.dp_config = 0u;
    g.dps = DPS_NONE;
    mm_rp2350_ev_cancel(&g.ev_vdm);
    protocol_reset();
    swap_over(t);
    g.caps_count = 0u;
    g.dfp = g.role == MM_PD_ROLE_SRC ? MM_TRUE : MM_FALSE;
    if (g.vconn_now >= 0) {
        g.vconn_now = -1; /* back to the source */
        mm_typec_partner_vconn(t);
    }
    if (g.role == MM_PD_ROLE_SRC) {
        set_st(t, ST_SRC_HARD_RESET);
        arm_ms(t, 30u); /* tPSHardReset: VBUS off */
        g.after_pending = MM_FALSE;
        mm_rp2350_ev_cancel(&g.ev_after);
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
        /* nCapsCount applies before a contract; with one, a lost message is
         * a transmission error like any other (PD R3.2 6.8.1, 8.3.3.2.3) */
        if (g.st == ST_SRC_SEND_CAPS && type == MM_PD_SOURCE_CAP && !ctrl && !g.readvertise) {
            if (++g.caps_count < 50u) arm_us(t, g.t_caps_retry_us);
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
        g.accept_t = t;
        arm_us(t, g.t_src_transition_us); /* tSrcTransition */
    } else if (ctrl && type == MM_PD_PS_RDY && g.st == ST_SRC_TRANSITION) {
        set_st(t, ST_SRC_READY);
        logf_pd(t, "contract: %lu mV", (unsigned long)g.contract_mv);
        dps_maybe_start(t);
    } else if (type == MM_PD_REQUEST && !ctrl && g.st == ST_SNK_WAIT_ACCEPT) {
        arm_ms(t, 30u); /* tSenderResponse */
    } else if (ctrl && (type == T_PR_SWAP || type == T_DR_SWAP || type == T_VCONN_SWAP) &&
               (g.st == ST_PRS_SEND || g.st == ST_DRS_SEND || g.st == ST_VCS_SEND)) {
        arm_ms(t, 30u); /* tSenderResponse */
    } else if (ctrl && type == MM_PD_ACCEPT && (g.st == ST_VCS_WAIT_OFF || g.st == ST_VCS_ON)) {
        vconn_swap(t); /* its Accept to the port's VCONN_Swap is through */
    } else if (ctrl && type == MM_PD_PS_RDY && g.st == ST_VCS_ON) {
        to_ready(t);
    } else if (ctrl && type == MM_PD_ACCEPT && g.st == ST_PRS_SRC_OFF) {
        g.accept_t = t;
        arm_us(t, g.t_prs_vbus_off_us); /* tSrcTransition, then VBUS off */
    } else if (ctrl && type == MM_PD_ACCEPT && g.st == ST_PRS_SNK_WAIT_OFF) {
        arm_ms(t, 750u); /* tPSSourceOff */
    } else if (ctrl && type == MM_PD_ACCEPT && g.st == ST_DRS_SEND) {
        /* not reached: an Accept of ours is an answer */
    } else if (ctrl && type == MM_PD_PS_RDY && g.st == ST_PRS_WAIT_NEW_SRC) {
        arm_ms(t, 480u); /* tPSSourceOn */
    } else if (ctrl && type == MM_PD_PS_RDY && g.st == ST_PRS_SRC_ON) {
        pr_swap_done(t);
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
    case ST_SRC_TRANSITION: {
        mm_u64 due = g.accept_t + mm_rp2350_us_to_cycles(g.t_ps_rdy_us);
        if (mm_rp2350_vbus_source(MM_RP2350_VBUS_PARTNER) != g.contract_mv) {
            src_vbus(at, g.contract_mv);
            if (g.t_ps_rdy_us == 0u) arm_ms(at, 20u);
            else mm_rp2350_ev_arm(&g.ev_policy, due > at ? due : at);
        } else if (g.t_ps_rdy_us != 0u && due > at) {
            mm_rp2350_ev_arm(&g.ev_policy, due);
        } else {
            send_ctrl(at, MM_PD_PS_RDY);
        }
        break;
    }
    case ST_SRC_HARD_RESET:
        if (mm_rp2350_vbus_source(MM_RP2350_VBUS_PARTNER) != 0u) {
            src_vbus(at, 0u);
            arm_ms(at, 700u); /* tSrcRecover */
        } else {
            src_vbus(at, 5000u);
            g.contract_mv = 5000u;
            set_st(at, ST_SRC_SEND_CAPS);
            arm_us(at, g.t_first_caps_us);
        }
        break;
    case ST_PRS_SRC_OFF:
        if (mm_rp2350_vbus_source(MM_RP2350_VBUS_PARTNER) != 0u) {
            src_vbus(at, 0u);
            arm_ms(at, 5u);
        } else if (mm_rp2350_vbus_mv() > 800u) {
            arm_ms(at, 5u); /* down to vSafe0V */
        } else if (g.t_prs_ps_rdy_us != 0u && g.accept_t + mm_rp2350_us_to_cycles(g.t_prs_ps_rdy_us) > at) {
            mm_rp2350_ev_arm(&g.ev_policy, g.accept_t + mm_rp2350_us_to_cycles(g.t_prs_ps_rdy_us));
        } else if (find_rule(0, header(MM_PD_PS_RDY, 0u, 0u), 1u << A_SKIP) != 0) {
            /* a stalled swap: Rp stays, no PS_RDY (the swap hold ends with
             * the port's Error Recovery or a Hard Reset) */
            logf_pd(at, "fault: %s not sent, Rp kept", "PS_RDY");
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
    case ST_VCS_ON:
        set_vconn(at, 1);
        send_ctrl(at, MM_PD_PS_RDY);
        break;
    case ST_SNK_WAIT_CAPS:
    case ST_SNK_WAIT_ACCEPT:
    case ST_SNK_WAIT_PS_RDY:
    case ST_PRS_SEND:
    case ST_DRS_SEND:
    case ST_VCS_SEND:
    case ST_VCS_WAIT_OFF:
    case ST_PRS_WAIT_NEW_SRC:
    case ST_PRS_SNK_WAIT_OFF:
        logf_pd(at, "timed out in %s", k_state[g.st]);
        if (g.st == ST_PRS_SEND || g.st == ST_DRS_SEND || g.st == ST_VCS_SEND) {
            to_ready(at);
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
    if (pos != 0u && pos <= g.npdo && (g.pdo_raw[pos - 1u] >> 28) == 0xcu) { /* a PPS APDO */
        mm_u32 apdo = g.pdo_raw[pos - 1u];
        mm_u32 out_mv = ((rdo >> 9) & 0xfffu) * 20u, ma = (rdo & 0x7fu) * 50u;
        if (out_mv < ((apdo >> 8) & 0xffu) * 100u || out_mv > ((apdo >> 17) & 0xffu) * 100u ||
            ma > (apdo & 0x7fu) * 50u) {
            logf_pd(t, "Request for PPS %lu mV at %lu mA: Reject", (unsigned long)out_mv, (unsigned long)ma);
            send_ctrl(t, MM_PD_REJECT);
            set_st(t, ST_SRC_READY);
            return;
        }
        g.contract_mv = out_mv;
        logf_pd(t, "Request for PPS %lu mV at %lu mA: Accept", (unsigned long)out_mv, (unsigned long)ma);
        set_st(t, ST_SRC_TRANSITION);
        send_ctrl(t, MM_PD_ACCEPT);
        return;
    }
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

/* Requests PDO `req` of the Source_Capabilities it holds (or the first) */
static void snk_request(mm_u64 t)
{
    mm_u32 pos = g.req <= g.src_npdo ? g.req : 1u;
    mm_u32 pdo, ma, rdo;
    if (g.rdo != 0u) {
        pos = (g.rdo >> 28) & 7u;
        if (pos == 0u || pos > g.src_npdo) pos = 1u; /* the voltage it expects; the RDO goes as given */
    }
    pdo = g.src_pdo[pos - 1u];
    ma = (pdo & 0x3ffu);
    rdo = g.rdo != 0u ? g.rdo : (pos << 28) | (ma << 10) | ma | (1u << 25); /* USB communications capable */
    if (g.rdo != 0u) ma = (g.rdo >> 10) & 0x3ffu;
    mm_rp2350_ev_cancel(&g.ev_policy);
    g.contract_mv = ((pdo >> 10) & 0x3ffu) * 50u;
    logf_pd(t, "Requests PDO %lu: %lu mV, %lu mA", (unsigned long)pos, (unsigned long)g.contract_mv,
            (unsigned long)(ma * 10u));
    set_st(t, ST_SNK_WAIT_ACCEPT);
    send_msg(t, MM_PD_REQUEST, &rdo, 1u);
}

static void snk_caps(mm_u64 t, const struct mm_pd_frame *f)
{
    mm_u32 n = MM_PD_HDR_NDO(mm_pd_header(f)), i;
    if (n > MAX_PDO) n = MAX_PDO;
    for (i = 0; i < n; i++) g.src_pdo[i] = mm_pd_object(f, i);
    g.src_npdo = n;
    snk_request(t);
}

/* an answer to its own PR_Swap, DR_Swap or VCONN_Swap */
static void swap_answer(mm_u64 t, mm_u32 type)
{
    mm_bool pr = g.st == ST_PRS_SEND ? MM_TRUE : MM_FALSE;
    mm_rp2350_ev_cancel(&g.ev_policy);
    if (type != MM_PD_ACCEPT) {
        logf_pd(t, "%s refused", pr ? "PR_Swap" : g.st == ST_VCS_SEND ? "VCONN_Swap" : "DR_Swap");
        to_ready(t);
        return;
    }
    if (g.st == ST_VCS_SEND) {
        vconn_swap(t);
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

/* ---- structured VDMs ---- */

#define SVID_PD 0xff00u
#define SVID_DP 0xff01u
#define VDM_REQ 0u
#define VDM_ACK 1u
#define VDM_NAK 2u

static const char *vdm_cmd_name(mm_u32 cmd)
{
    static const char *const names[] = {"?", "Discover_Identity", "Discover_SVIDs", "Discover_Modes", "Enter_Mode",
                                        "Exit_Mode", "Attention"};
    if (cmd < 7u) return names[cmd];
    if (cmd == 16u) return "DP_Status_Update";
    if (cmd == 17u) return "DP_Configure";
    return "?";
}

static const char *vdm_type_name(mm_u32 type)
{
    static const char *const names[] = {"REQ", "ACK", "NAK", "BUSY"};
    return names[type & 3u];
}

/* the DP status VDO: UFP_D connected, enabled once configured, HPD */
static mm_u32 dp_status(void)
{
    return 2u | (g.dp_config != 0u ? (1u << 3) : 0u) | (g.hpd ? (1u << 7) : 0u);
}

static void vdm_send(mm_u64 t, mm_u32 svid, mm_u32 pos, mm_u32 type, mm_u32 cmd, const mm_u32 *vdo, mm_u32 n)
{
    mm_u32 obj[MAX_PDO], i;
    obj[0] = (svid << 16) | (1u << 15) | (1u << 13) | ((pos & 7u) << 8) | (type << 6) | (cmd & 0x1fu);
    for (i = 0; i < n && i + 1u < MAX_PDO; i++) obj[i + 1u] = vdo[i];
    logf_pd(t, "VDM -> %s %s (SVID %04lx)", vdm_cmd_name(cmd), vdm_type_name(type), (unsigned long)svid);
    send_msg(t, MM_PD_VENDOR_DEFINED, obj, n + 1u);
}

/* ---- DisplayPort source: the partner starts discovery ---- */

static void dps_stop(mm_u64 t, const char *why)
{
    logf_pd(t, "DisplayPort source: discovery stopped (%s)", why);
    g.dps = DPS_NONE;
    mm_rp2350_ev_cancel(&g.ev_vdm);
}

static void dps_send(mm_u64 t)
{
    mm_u32 vdo;
    switch (g.dps) {
    case DPS_ID: vdm_send(t, SVID_PD, 0u, VDM_REQ, 1u, 0, 0u); break;
    case DPS_SVIDS: vdm_send(t, SVID_PD, 0u, VDM_REQ, 2u, 0, 0u); break;
    case DPS_MODES: vdm_send(t, SVID_DP, 0u, VDM_REQ, 3u, 0, 0u); break;
    case DPS_ENTER: vdm_send(t, SVID_DP, 1u, VDM_REQ, 4u, 0, 0u); break;
    case DPS_STATUS:
        vdo = 1u; /* DFP_D connected */
        vdm_send(t, SVID_DP, 1u, VDM_REQ, 16u, &vdo, 1u);
        break;
    case DPS_CONFIG:
        vdo = 2u | (g.dps_pin << 8); /* the other side as UFP_D, one pin assignment */
        vdm_send(t, SVID_DP, 1u, VDM_REQ, 17u, &vdo, 1u);
        break;
    default:
        return;
    }
    mm_rp2350_ev_arm(&g.ev_vdm, t + mm_rp2350_us_to_cycles(30000u)); /* tVDMSenderResponse */
}

static void on_vdm_timer(void *ctx, mm_u64 at)
{
    (void)ctx;
    if (g.dps == DPS_START) {
        g.dps = DPS_ID;
        logf_pd(at, "DisplayPort source: discovery starts%s", "");
        dps_send(at);
    } else if (g.dps != DPS_NONE && g.dps != DPS_DONE) {
        dps_stop(at, "no answer within tVDMSenderResponse");
    }
}

/* a contract is in place: as a DFP it may start */
static void dps_maybe_start(mm_u64 t)
{
    if (!g.dp_source || !g.dfp || g.dps != DPS_NONE) return;
    g.dps = DPS_START;
    mm_rp2350_ev_arm(&g.ev_vdm, t + mm_rp2350_us_to_cycles(50000u));
}

/* an answer to its own VDM */
static void dps_answer(mm_u64 t, const struct mm_pd_frame *f, mm_u32 type, mm_u32 cmd)
{
    static const mm_u32 k_cmd[] = {0u, 0u, 1u, 2u, 3u, 4u, 16u, 17u};
    mm_u32 ndo = MM_PD_HDR_NDO(mm_pd_header(f)), i;
    if (g.dps < DPS_ID || g.dps > DPS_CONFIG || cmd != k_cmd[g.dps]) return;
    if (type != VDM_ACK) {
        char why[48];
        snprintf(why, sizeof(why), "%s %s", vdm_cmd_name(cmd), vdm_type_name(type));
        dps_stop(t, why);
        return;
    }
    mm_rp2350_ev_cancel(&g.ev_vdm);
    if (g.dps == DPS_ID && (ndo < 2u || !(mm_pd_object(f, 1u) & (1u << 26)))) {
        dps_stop(t, "no modal operation in its identity");
        return;
    }
    if (g.dps == DPS_SVIDS) {
        mm_bool dp = MM_FALSE;
        for (i = 1; i < ndo; i++)
            if ((mm_pd_object(f, i) >> 16) == SVID_DP || (mm_pd_object(f, i) & 0xffffu) == SVID_DP) dp = MM_TRUE;
        if (!dp) {
            dps_stop(t, "no DisplayPort SVID");
            return;
        }
    }
    if (g.dps == DPS_MODES) {
        mm_u32 caps = ndo >= 2u ? mm_pd_object(f, 1u) : 0u;
        mm_u32 pins = (caps & (1u << 6)) ? (caps >> 16) & 0xffu : (caps >> 8) & 0xffu;
        if (!(caps & 1u) || !(pins & 0x1cu)) {
            dps_stop(t, "no UFP_D mode with pin assignment C, D or E");
            return;
        }
        g.dps_pin = (pins & 0x04u) ? 0x04u : (pins & 0x10u) ? 0x10u : 0x08u;
    }
    if (g.dps == DPS_CONFIG) {
        g.dps = DPS_DONE;
        logf_pd(t, "DisplayPort source: configured, pin assignment %c", (char)('A' + __builtin_ctz(g.dps_pin)));
        return;
    }
    g.dps++;
    dps_send(t);
}

/* a structured VDM the partner received on SOP */
static void vdm_rx(mm_u64 t, const struct mm_pd_frame *f)
{
    mm_u32 hdr = mm_pd_object(f, 0u);
    mm_u32 svid = hdr >> 16, pos = (hdr >> 8) & 7u, type = (hdr >> 6) & 3u, cmd = hdr & 0x1fu;
    mm_u32 vdo[6];
    if (!(hdr & (1u << 15))) {
        not_supported(t); /* unstructured */
        return;
    }
    logf_pd(t, "VDM <- %s %s (SVID %04lx, object %lu)", vdm_cmd_name(cmd), vdm_type_name(type), (unsigned long)svid,
            (unsigned long)pos);
    if (type != VDM_REQ) { /* an answer to something it asked */
        dps_answer(t, f, type, cmd);
        return;
    }
    if (cmd == 1u && svid == SVID_PD) {
        vdo[0] = (1u << 30) | (2u << 27) | (g.dp ? (1u << 26) : 0u) | (2u << 21) | 0x1209u; /* ID header */
        vdo[1] = 0u;                                                                            /* cert stat */
        vdo[2] = (0x0001u << 16) | 0x0100u;                                                     /* product */
        vdo[3] = (3u << 29) | (1u << 24) | (g.dp ? (1u << 3) : 0u);                             /* UFP VDO */
        vdm_send(t, svid, 0u, VDM_ACK, cmd, vdo, 4u);
    } else if (cmd == 2u && svid == SVID_PD && g.dp) {
        vdo[0] = SVID_DP << 16;
        vdm_send(t, svid, 0u, VDM_ACK, cmd, vdo, 1u);
    } else if (cmd == 3u && svid == SVID_DP && g.dp) {
        vdo[0] = 1u | (1u << 2) | (1u << 6) | (g.dp_pins << 16); /* UFP_D, DP, receptacle, pins */
        vdm_send(t, svid, 0u, VDM_ACK, cmd, vdo, 1u);
    } else if (cmd == 4u && svid == SVID_DP && g.dp && pos == 1u) {
        g.dp_entered = MM_TRUE;
        vdm_send(t, svid, pos, VDM_ACK, cmd, 0, 0u);
        logf_pd(t, "DisplayPort mode entered%s", "");
    } else if (cmd == 5u && svid == SVID_DP && g.dp_entered) {
        g.dp_entered = MM_FALSE;
        g.dp_config = 0u;
        vdm_send(t, svid, pos, VDM_ACK, cmd, 0, 0u);
        logf_pd(t, "DisplayPort mode exited%s", "");
    } else if (cmd == 16u && svid == SVID_DP && g.dp_entered) {
        vdo[0] = dp_status();
        vdm_send(t, svid, pos, VDM_ACK, cmd, vdo, 1u);
    } else if (cmd == 17u && svid == SVID_DP && g.dp_entered && MM_PD_HDR_NDO(mm_pd_header(f)) >= 2u) {
        mm_u32 cfg = mm_pd_object(f, 1u), pins = (cfg >> 8) & 0xffu;
        if ((cfg & 3u) == 0u || (pins != 0u && (pins & (pins - 1u)) == 0u && (pins & g.dp_pins) != 0u)) {
            g.dp_config = (cfg & 3u) ? cfg : 0u;
            vdm_send(t, svid, pos, VDM_ACK, cmd, 0, 0u);
            if (g.dp_config)
                logf_pd(t, "DisplayPort configured: pin assignment %c", (char)('A' + __builtin_ctz(pins)));
            else
                logf_pd(t, "DisplayPort configuration back to USB%s", "");
        } else {
            vdm_send(t, svid, pos, VDM_NAK, cmd, 0, 0u);
        }
    } else {
        vdm_send(t, svid, pos, VDM_NAK, cmd, 0, 0u);
    }
}

/* ---- the cable plug (SOP') ---- */

static void cable_send(mm_u64 t, enum mm_pd_sop sop, mm_u16 type_ndo_ext, mm_u32 id, const mm_u32 *obj, mm_u32 ndo)
{
    struct mm_pd_frame f;
    mm_u16 h = (mm_u16)(type_ndo_ext | (1u << 8) | ((mm_u32)g.rev << 6) | ((id & 7u) << 9) | ((ndo & 7u) << 12));
    build(&f, h, obj, ndo);
    f.sop = sop;
    mm_typec_pd_partner_send(t, &f);
}

/* the cable's Discover Identity answer after the VDM header: ID header,
 * cert stat, product, then the cable VDO(s) */
static mm_u32 cable_identity(mm_u32 *obj)
{
    mm_u32 cur = (g.cable_ma >= 5000u ? 2u : 1u) << 5;
    obj[1] = 0u;
    obj[2] = (0x0002u << 16) | 0x0100u;
    if (!g.cable_active) {
        obj[0] = (3u << 27) | (2u << 21) | 0x1209u;                 /* passive cable, plug */
        obj[3] = (2u << 19) | (1u << 13) | cur | 2u;                /* 20 V, USB 3.2 Gen 2 */
        return 4u;
    }
    obj[0] = (4u << 27) | (2u << 21) | 0x1209u;                     /* active cable, plug */
    obj[3] = (3u << 21) | (2u << 19) | (1u << 13) | (3u << 11) | cur | (1u << 4) | (1u << 3) | 2u;
    /* VDO 1.3, USB-C, latency < 10 ns, both ends active and VCONN-powered,
     * VBUS through, SOP'' present, USB 3.2 Gen 2 */
    obj[4] = (85u << 24) | (95u << 16) | (1u << 3) | 1u;            /* active cable VDO 2: copper, 2 lanes */
    return 5u;
}

void mm_pd_cable_rx(mm_u64 t, const struct mm_pd_frame *f)
{
    mm_u16 h;
    mm_u32 type, ndo;
    int far = f->sop == MM_PD_SOP2 ? 1 : 0; /* SOP'': the far plug of an active cable */
    const char *who = far ? "cable far plug" : "cable plug";
    if (f->sop == MM_PD_CABLE_RESET) {
        logf_pd(t, "cable: Cable_Reset%s", "");
        g.after_pending = MM_FALSE;
    mm_rp2350_ev_cancel(&g.ev_after);
    g.cable_tx_id[0] = g.cable_tx_id[1] = 0u;
        g.cable_rx_id[0] = g.cable_rx_id[1] = -1;
        return;
    }
    if (far && !g.cable_active) return; /* a passive cable has no SOP'' */
    if (!f->crc_ok) return;
    h = mm_pd_header(f);
    type = MM_PD_HDR_TYPE(h);
    ndo = MM_PD_HDR_NDO(h);
    if (type == MM_PD_GOODCRC && ndo == 0u) return; /* it does not wait for any */
    cable_send(t, f->sop, MM_PD_GOODCRC, MM_PD_HDR_ID(h), 0, 0u);
    if ((int)MM_PD_HDR_ID(h) == g.cable_rx_id[far] && !(type == MM_PD_SOFT_RESET && ndo == 0u)) return;
    g.cable_rx_id[far] = (int)MM_PD_HDR_ID(h);
    logf_pd(t, "%s <- %s id=%lu", who, mm_pd_msg_name(h), (unsigned long)MM_PD_HDR_ID(h));
    if (type == MM_PD_SOFT_RESET && ndo == 0u) {
        g.cable_tx_id[far] = 0u;
        cable_send(t, f->sop, MM_PD_ACCEPT, g.cable_tx_id[far]++, 0, 0u);
        return;
    }
    if (type == MM_PD_VENDOR_DEFINED && ndo != 0u && !MM_PD_HDR_EXT(h)) {
        mm_u32 hdr = mm_pd_object(f, 0u), obj[6];
        mm_u32 cmd = hdr & 0x1fu;
        if ((hdr & (1u << 15)) && ((hdr >> 6) & 3u) == VDM_REQ && cmd == 1u && (hdr >> 16) == SVID_PD && !far) {
            mm_u32 n = cable_identity(&obj[1]);
            obj[0] = (hdr & ~0xffu) | (VDM_ACK << 6) | cmd;
            logf_pd(t, "%s VDM -> Discover_Identity ACK (%s, %lu mA)", who, g.cable_active ? "active" : "passive",
                    (unsigned long)g.cable_ma);
            cable_send(t, f->sop, MM_PD_VENDOR_DEFINED, g.cable_tx_id[far]++, obj, n + 1u);
        } else if ((hdr & (1u << 15)) && ((hdr >> 6) & 3u) == VDM_REQ) {
            obj[0] = (hdr & ~0xffu) | (VDM_NAK << 6) | cmd;
            logf_pd(t, "%s VDM -> %s NAK", who, vdm_cmd_name(cmd));
            cable_send(t, f->sop, MM_PD_VENDOR_DEFINED, g.cable_tx_id[far]++, obj, 1u);
        }
    }
}

mm_bool mm_pd_partner_vconn(void)
{
    return vconn_on();
}

/* messages that only ever answer a request (its own Get_* and the like) */
static mm_bool is_answer(mm_u16 h)
{
    static const char *const names[] = {"Sink_Capabilities", "Status", "Source_Capabilities_Extended",
                                        "Sink_Capabilities_Extended", "Manufacturer_Info", "Battery_Capabilities",
                                        "Battery_Status", "PPS_Status", "Country_Codes", "Country_Info", "Revision",
                                        "Source_Info"};
    const char *name = mm_pd_msg_name(h);
    mm_u32 i;
    if (MM_PD_HDR_NDO(h) == 0u && !MM_PD_HDR_EXT(h)) return MM_FALSE;
    for (i = 0; i < sizeof(names) / sizeof(names[0]); i++)
        if (strcmp(name, names[i]) == 0) return MM_TRUE;
    /* Source_Capabilities to a source: the answer to its Get_Source_Cap */
    return (g.role == MM_PD_ROLE_SRC && strcmp(name, "Source_Capabilities") == 0) ? MM_TRUE : MM_FALSE;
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
    if (ctrl && (type == MM_PD_NOT_SUPPORTED || type == MM_PD_REJECT) && g.dps >= DPS_ID && g.dps <= DPS_CONFIG) {
        dps_stop(t, type == MM_PD_REJECT ? "Reject" : "Not_Supported");
        return;
    }
    /* swaps */
    if ((g.st == ST_PRS_SEND || g.st == ST_DRS_SEND || g.st == ST_VCS_SEND) && ctrl &&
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
    if (ctrl && type == T_VCONN_SWAP && ready()) {
        mm_rp2350_ev_cancel(&g.ev_policy);
        set_st(t, vconn_on() ? ST_VCS_WAIT_OFF : ST_VCS_ON); /* armed once the Accept is through */
        send_ctrl(t, MM_PD_ACCEPT);
        return;
    }
    if (ctrl && type == MM_PD_PS_RDY && g.st == ST_VCS_WAIT_OFF) {
        mm_rp2350_ev_cancel(&g.ev_policy);
        set_vconn(t, 0);
        to_ready(t);
        return;
    }
    if (ctrl && type == MM_PD_PS_RDY && g.st == ST_PRS_WAIT_NEW_SRC) {
        mm_rp2350_ev_cancel(&g.ev_policy);
        pr_swap_done(t);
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
    if (!ctrl && !MM_PD_HDR_EXT(h) && type == MM_PD_VENDOR_DEFINED) {
        vdm_rx(t, f);
        return;
    }
    if (is_answer(h)) {
        /* an answer to one of its own requests: taken, nothing to say */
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
        dps_maybe_start(t);
    } else if (ctrl && type == MM_PD_GET_SINK_CAP) {
        send_snk_caps(t);
    } else if (ctrl && (type == MM_PD_NOT_SUPPORTED || type == MM_PD_REJECT || type == MM_PD_ACCEPT)) {
        /* an answer to something it sent */
    } else {
        not_supported(t);
    }
}

static void on_after(void *ctx, mm_u64 at)
{
    (void)ctx;
    if (strcmp(g.after_send, "answer") == 0) policy_rx(at, &g.delayed); /* the usual answer, late */
    else if (!send_cmd(at, g.after_send)) logf_pd(at, "fault: cannot send %s now", g.after_send);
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
        tx_id_next();
        logf_pd(t, "<- GoodCRC id=%lu", (unsigned long)MM_PD_HDR_ID(h));
        tx_done(t, MM_PD_HDR_TYPE(th), MM_PD_HDR_NDO(th), MM_TRUE);
        transmit_next(t);
        return;
    }
    r = find_rule(1, h, (1u << A_NO_GOODCRC) | (1u << A_SILENT));
    if (r != 0 && r->action == A_NO_GOODCRC) {
        logf_pd(t, "<- %s id=%lu, fault: no GoodCRC", mm_pd_msg_name(h), (unsigned long)MM_PD_HDR_ID(h));
        return;
    }
    if (r != 0) {
        logf_pd(t, "<- %s id=%lu, fault: no GoodCRC, taken all the same", mm_pd_msg_name(h),
                (unsigned long)MM_PD_HDR_ID(h));
    } else {
        /* GoodCRC first, built from its own roles */
        r = find_rule(1, h, (1u << A_GCRC_BAD_CRC) | (1u << A_GCRC_BAD_ID));
        build(&ack, header(MM_PD_GOODCRC, 0u, MM_PD_HDR_ID(h) + (r != 0 && r->action == A_GCRC_BAD_ID ? 1u : 0u)),
              0, 0u);
        if (r != 0 && r->action == A_GCRC_BAD_CRC) ack.crc_ok = MM_FALSE;
        if (r != 0) logf_pd(t, "fault: GoodCRC to %s %s", mm_pd_msg_name(h),
                            r->action == A_GCRC_BAD_CRC ? "with a bad CRC" : "with the next MessageID");
        mm_typec_pd_partner_send(t, &ack);
    }
    if ((int)MM_PD_HDR_ID(h) == g.rx_id && !(MM_PD_HDR_TYPE(h) == MM_PD_SOFT_RESET && MM_PD_HDR_NDO(h) == 0u)) {
        logf_pd(t, "<- %s id=%lu again, dropped", mm_pd_msg_name(h), (unsigned long)MM_PD_HDR_ID(h));
        return;
    }
    g.rx_id = (int)MM_PD_HDR_ID(h);
    logf_pd(t, "<- %s id=%lu rev=%lu", mm_pd_msg_name(h), (unsigned long)MM_PD_HDR_ID(h),
            (unsigned long)MM_PD_HDR_REV(h) + 1u);
    r = find_rule(1, h, (1u << A_IGNORE) | (1u << A_REJECT) | (1u << A_NOT_SUPPORTED) | (1u << A_WAIT) |
                            (1u << A_DELAY) | (1u << A_HARD_RESET) | (1u << A_SEND));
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
            mm_rp2350_ev_cancel(&g.ev_policy); /* it has the message: its own wait is over */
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
        case A_SEND:
            logf_pd(t, "fault: %s %lu us after the GoodCRC to %s, nothing else", r->send, (unsigned long)r->arg,
                    mm_pd_msg_name(h));
            mm_rp2350_ev_cancel(&g.ev_policy); /* it has the message: its own wait is over */
            strcpy(g.after_send, r->send);
            g.after_us = r->arg;
            g.after_pending = MM_TRUE;
            g.delayed = *f; /* for send=answer */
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
    mm_rp2350_ev_init(&g.ev_after, on_after, 0);
    mm_rp2350_ev_init(&g.ev_vdm, on_vdm_timer, 0);
}

void mm_pd_partner_role(mm_u64 t, int role)
{
    init_once();
    g.role = role;
    g.dfp = role == MM_PD_ROLE_SRC ? MM_TRUE : MM_FALSE;
    g.dp_entered = MM_FALSE;
    g.dp_config = 0u;
    g.dps = DPS_NONE;
    mm_rp2350_ev_cancel(&g.ev_vdm);
    g.cable_tx_id[0] = g.cable_tx_id[1] = 0u;
    g.cable_rx_id[0] = g.cable_rx_id[1] = -1;
    protocol_reset();
    mm_rp2350_ev_cancel(&g.ev_policy);
    g.caps_count = 0u;
    g.contract_mv = 5000u;
    g.vconn_now = -1;
    if (!g.pd || role == MM_PD_ROLE_NONE) {
        g.st = ST_OFF;
        return;
    }
    if (role == MM_PD_ROLE_SRC) {
        set_st(t, ST_SRC_SEND_CAPS);
        arm_us(t, g.t_first_caps_us); /* tFirstSourceCap */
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
    mm_u32 mv[MAX_PDO], ma[MAX_PDO], raw[MAX_PDO], n = 0u;
    const char *p = v;
    while (*p != '\0') {
        char *end = 0;
        if (n >= MAX_PDO) return MM_FALSE;
        if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) { /* a whole PDO */
            raw[n] = (mm_u32)strtoul(p, &end, 16);
            if (end == p + 2 || raw[n] == 0u) return MM_FALSE;
            mv[n] = (raw[n] >> 30) == 0u ? ((raw[n] >> 10) & 0x3ffu) * 50u : 0u; /* fixed only */
            ma[n] = (raw[n] >> 30) == 0u ? (raw[n] & 0x3ffu) * 10u : 0u;
        } else {
            raw[n] = 0u;
            mv[n] = (mm_u32)strtoul(p, &end, 0);
            if (end == p || *end != ':') return MM_FALSE;
            p = end + 1;
            ma[n] = (mm_u32)strtoul(p, &end, 0);
            if (end == p) return MM_FALSE;
        }
        n++;
        p = end;
        if (*p == ',') p++;
        else if (*p != '\0') return MM_FALSE;
    }
    /* A list in mV:mA starts at vSafe5V; one given as whole PDOs is sent as
     * it is, a malformed one for a sink to refuse included. */
    if (n == 0u || (raw[0] == 0u && mv[0] != 5000u)) return MM_FALSE;
    memcpy(g.pdo_mv, mv, sizeof(mv));
    memcpy(g.pdo_ma, ma, sizeof(ma));
    memcpy(g.pdo_raw, raw, sizeof(raw));
    g.npdo = n;
    return MM_TRUE;
}

/* `send 0x<header>[,0x<object>...]`: a message as given; only the
 * MessageID is its own */
static mm_bool send_raw(mm_u64 t, const char *v)
{
    struct outmsg m;
    const char *p = v;
    char *end = 0;
    mm_u32 w[1u + MAX_PDO], n = 0u;
    while (*p != '\0') {
        if (n >= 1u + MAX_PDO) return MM_FALSE;
        w[n++] = (mm_u32)strtoul(p, &end, 16);
        if (end == p) return MM_FALSE;
        p = end;
        if (*p == ',') p++;
        else if (*p != '\0') return MM_FALSE;
    }
    if (n == 0u || w[0] > 0xffffu || g.outq_n >= OUTQ) return MM_FALSE;
    memset(&m, 0, sizeof(m));
    m.header = (mm_u16)(w[0] & ~(7u << 9));
    m.ndo = n - 1u;
    if (m.ndo) memcpy(m.obj, w + 1, m.ndo * sizeof(mm_u32));
    g.outq[g.outq_n++] = m;
    transmit_next(t);
    return MM_TRUE;
}

/* `send SOP1:0x<header>[,0x<object>...]`: once, as given, on SOP' and the
 * like; no GoodCRC is waited for */
static mm_bool send_sop(mm_u64 t, enum mm_pd_sop sop, const char *v)
{
    struct mm_pd_frame f;
    const char *p = v;
    char *end = 0;
    mm_u32 w[1u + MAX_PDO], n = 0u;
    while (*p != '\0') {
        if (n >= 1u + MAX_PDO) return MM_FALSE;
        w[n++] = (mm_u32)strtoul(p, &end, 16);
        if (end == p) return MM_FALSE;
        p = end;
        if (*p == ',') p++;
        else if (*p != '\0') return MM_FALSE;
    }
    if (n == 0u || w[0] > 0xffffu) return MM_FALSE;
    build(&f, (mm_u16)w[0], w + 1, n - 1u);
    f.sop = sop;
    mm_typec_pd_partner_send(t, &f);
    return MM_TRUE;
}

static mm_bool send_cmd(mm_u64 t, const char *value)
{
    static const struct { const char *name; enum mm_pd_sop sop; } sops[] = {
        {"SOP1:", MM_PD_SOP1}, {"SOP2:", MM_PD_SOP2}, {"SOP1_DBG:", MM_PD_SOP1_DBG}, {"SOP2_DBG:", MM_PD_SOP2_DBG}};
    mm_u32 k;
    for (k = 0u; k < sizeof(sops) / sizeof(sops[0]); k++)
        if (strncmp(value, sops[k].name, strlen(sops[k].name)) == 0)
            return send_sop(t, sops[k].sop, value + strlen(sops[k].name));
    if (strcmp(value, "Cable_Reset") == 0) {
        struct mm_pd_frame f;
        memset(&f, 0, sizeof(f));
        f.sop = MM_PD_CABLE_RESET;
        f.crc_ok = MM_TRUE;
        mm_typec_pd_partner_send(t, &f);
        return MM_TRUE;
    }
    if (strcmp(value, "Get_Source_Cap") == 0) send_ctrl(t, MM_PD_GET_SOURCE_CAP);
    else if (strcmp(value, "Get_Sink_Cap") == 0) send_ctrl(t, MM_PD_GET_SINK_CAP);
    else if (strcmp(value, "Get_Source_Cap_Extended") == 0) send_ctrl(t, MM_PD_GET_SOURCE_CAP_EXT);
    else if (strcmp(value, "Get_Status") == 0) send_ctrl(t, 0x12u);
    else if (strcmp(value, "VCONN_Swap") == 0) {
        if (!ready()) return MM_FALSE;
        set_st(t, ST_VCS_SEND);
        send_ctrl(t, T_VCONN_SWAP);
    }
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
    else if (strcmp(value, "Source_Capabilities") == 0) {
        /* A source re-advertising from Ready, as one does after a change of
         * what it can supply (PD R3.2 §8.3.3.2.3) or when it repeats an
         * advertisement a sink's own message collided with. */
        if (g.st != ST_SRC_READY) return MM_FALSE;
        set_st(t, ST_SRC_SEND_CAPS);
        g.readvertise = MM_TRUE;
        arm_ms(t, 1u);
    } else if (strcmp(value, "Request") == 0) {
        if (g.st != ST_SNK_READY || g.src_npdo == 0u) return MM_FALSE;
        snk_request(t);
    } else if (strcmp(value, "Sink_Capabilities") == 0) send_snk_caps(t);
    else if (value[0] == '0' && (value[1] == 'x' || value[1] == 'X')) return send_raw(t, value);
    else {
        mm_u32 type;
        for (type = 1u; type < 0x20u; type++) {
            if (type != MM_PD_GOODCRC && strcmp(mm_pd_msg_name(header(type, 0u, 0u)), value) == 0) {
                send_ctrl(t, type); /* any other control message, as it is */
                return MM_TRUE;
            }
        }
        return MM_FALSE;
    }
    return MM_TRUE;
}

mm_bool mm_pd_partner_set(const char *name, const char *value, char *err, size_t err_len)
{
    mm_u64 t = mm_rp2350_now_cycles();
    init_once();
    if (strcmp(name, "pdos") == 0) {
        if (!parse_pdos(value)) {
            snprintf(err, err_len, "pdos: mV:mA,... (the first 5000 mV) or 0x<PDO>,...");
            return MM_FALSE;
        }
    } else if (strcmp(name, "snk_pdos") == 0) {
        mm_u32 w[MAX_PDO], n = 0u;
        const char *p = value;
        char *end = 0;
        while (*p != '\0' && n < MAX_PDO) {
            w[n] = (mm_u32)strtoul(p, &end, 16);
            if (end == p || w[n] == 0u) break;
            n++;
            p = end;
            if (*p == ',') p++;
            else if (*p != '\0') break;
        }
        if (*p != '\0' && strcmp(value, "default") != 0) {
            snprintf(err, err_len, "snk_pdos: default, or 0x<PDO>,... (at most %u)", (unsigned)MAX_PDO);
            return MM_FALSE;
        }
        if (strcmp(value, "default") == 0) n = 0u;
        memcpy(g.snk_pdo, w, n * sizeof(mm_u32));
        g.snk_npdo = n;
    } else if (strcmp(name, "cable") == 0) {
        if (strcmp(value, "passive") == 0) g.cable_active = 0;
        else if (strcmp(value, "active") == 0) g.cable_active = 1;
        else {
            snprintf(err, err_len, "cable: passive or active");
            return MM_FALSE;
        }
    } else if (strcmp(name, "dp_pins") == 0) {
        mm_u32 m = 0u;
        const char *c;
        for (c = value; *c != '\0'; c++) {
            if (*c < 'C' || *c > 'E') {
                snprintf(err, err_len, "dp_pins: letters from C, D, E (UFP_D pin assignments)");
                return MM_FALSE;
            }
            m |= 1u << (*c - 'A');
        }
        if (m == 0u) {
            snprintf(err, err_len, "dp_pins: at least one of C, D, E");
            return MM_FALSE;
        }
        g.dp_pins = m;
    } else if (strcmp(name, "fault") == 0) {
        if (strcmp(value, "clear") == 0) g.nrules = 0u;
        else if (!parse_rule(value)) {
            snprintf(err, err_len, "fault: clear, or rx:<message>:no_goodcrc|silent|goodcrc_bad_crc|goodcrc_bad_id|"
                                   "ignore|reject|not_supported|wait|delay=<ms>|hard_reset|send=<message>[@us][:n], "
                                   "tx:<message>:bad_crc|bad_id|skip|replace=<message>[:n] (at most %u)",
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
            snprintf(err, err_len, "send: a control message by name, Soft_Reset, Hard_Reset, Discover_Identity, "
                                   "PR_Swap, DR_Swap, VCONN_Swap (from a contract), Request (from a ready contract), "
                                   "Source_Capabilities (from a ready source), Sink_Capabilities, "
                                   "0x<header>[,0x<object>...]");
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
        else if (strcmp(name, "dp") == 0) g.dp = v ? 1 : 0;
        else if (strcmp(name, "dp_source") == 0) g.dp_source = v ? 1 : 0;
        else if (strcmp(name, "vconn") == 0) g.vconn = v ? 1 : 0;
        else if (strcmp(name, "cable_ma") == 0 && (v == 3000 || v == 5000)) g.cable_ma = (mm_u32)v;
        else if (strcmp(name, "hpd") == 0) {
            mm_bool changed = (g.hpd != (v ? 1 : 0)) ? MM_TRUE : MM_FALSE;
            g.hpd = v ? 1 : 0;
            if (changed && g.dp_entered) {
                mm_u32 st = dp_status();
                vdm_send(t, SVID_DP, 1u, VDM_REQ, 6u, &st, 1u); /* Attention */
            }
        }
        else if (strcmp(name, "rev") == 0 && v >= 2 && v <= 4) g.rev = (int)v - 1;
        else if (strcmp(name, "req") == 0 && v >= 1 && v <= 7) g.req = (mm_u32)v;
        else if (strcmp(name, "rdo") == 0 && v <= 0xffffffffL) g.rdo = (mm_u32)v;
        else if (strcmp(name, "t_receive_us") == 0 && v > 0) g.t_receive_us = (mm_u32)v;
        else if (strcmp(name, "t_first_caps_us") == 0 && v > 0) g.t_first_caps_us = (mm_u32)v;
        else if (strcmp(name, "t_caps_retry_us") == 0 && v > 0) g.t_caps_retry_us = (mm_u32)v;
        else if (strcmp(name, "t_src_transition_us") == 0 && v > 0) g.t_src_transition_us = (mm_u32)v;
        else if (strcmp(name, "t_ps_rdy_us") == 0) g.t_ps_rdy_us = (mm_u32)v;
        else if (strcmp(name, "t_prs_vbus_off_us") == 0 && v > 0) g.t_prs_vbus_off_us = (mm_u32)v;
        else if (strcmp(name, "t_prs_ps_rdy_us") == 0) g.t_prs_ps_rdy_us = (mm_u32)v;
        else {
            snprintf(err, err_len, "partner settings: partner, rp, flip, emarker, src_mv, debounce_ms, vbus_on_ms, "
                                   "drp_ms, pd, rev, pdos, snk_pdos, req, rdo, t_receive_us, t_first_caps_us, t_caps_retry_us, "
                                   "t_src_transition_us, t_ps_rdy_us, t_prs_vbus_off_us, t_prs_ps_rdy_us, dp, dp_source, dp_pins, hpd, vconn, cable, cable_ma, fault, "
                                   "send, inject");
            return MM_FALSE;
        }
    }
    logf_pd(t, "%s = %s", name, value);
    return MM_TRUE;
}
