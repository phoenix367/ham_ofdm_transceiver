#include <string.h>

#include <stdio.h>
#include "station.h"
#include "packets.h"
#include "rom_modes.h"

static const double QOS_MAX_AIR_S[3] = { 4.0, 6.0, 8.0 };
static const int DET_T[3] = { DET_T_NORMAL, DET_T_ROBUST, DET_T_EXTREME };
static const int SYM_TILE[3] = { SYM_TILE_NORMAL, SYM_TILE_ROBUST,
                                 SYM_TILE_EXTREME };

#define AFC_DEADBAND_HZ 12.0
#define AFC_GAIN 0.5

/* Adaptive reply timer (RFC 6298 shape, applied to the OVERHEAD only --
 * the air-time term is computed exactly, see station.h). */
#define RTO_ALPHA 0.125      /* srtt gain */
#define RTO_BETA 0.25        /* rttvar gain */
#define RTO_K 4.0            /* variance multiplier */
#define RTO_MIN_SLACK 0.5    /* s, floor on the learned overhead */
#define RTO_MAX_SLACK 30.0   /* s, ceiling (EXTREME turnarounds are slow) */
#define RTO_MAX_BACKOFF 8.0

/* The mode an exchange's overhead is learned under: the SLOWER of our
 * frame's and the expected reply's (link_mode_t grows slower), because
 * the overhead is mostly the two decode latencies (station.h). */
static int rto_mode_of(const station_t *st)
{
    int a = st->last_tx_rung >= 0 ? (int)ladder_mode(st->last_tx_rung)
                                  : (int)MODE_EXTREME;
    int b = (int)ladder_mode(st->reply_rung_guess);
    return a > b ? a : b;
}

static double rto_slack(const station_t *st, int m)
{
    double s = st->rto_have[m] ? st->rto_srtt[m] + RTO_K * st->rto_rttvar[m]
                               : st->turnaround + st->timeout_margin;
    s *= st->rto_backoff > 1.0 ? st->rto_backoff : 1.0;
    if (s < RTO_MIN_SLACK)
        s = RTO_MIN_SLACK;
    if (s > RTO_MAX_SLACK)
        s = RTO_MAX_SLACK;
    return s;
}

/* One round-trip observation, Karn-gated by the caller. */
static void rto_sample(station_t *st, double overhead)
{
    int m = st->rto_mode;
    if (overhead < 0.0)
        overhead = 0.0;
    if (!st->rto_have[m]) {
        st->rto_srtt[m] = overhead;
        st->rto_rttvar[m] = overhead / 2.0;
        st->rto_have[m] = 1;
    } else {
        double d = st->rto_srtt[m] - overhead;
        if (d < 0.0)
            d = -d;
        st->rto_rttvar[m] = (1.0 - RTO_BETA) * st->rto_rttvar[m] + RTO_BETA * d;
        st->rto_srtt[m] = (1.0 - RTO_ALPHA) * st->rto_srtt[m]
                          + RTO_ALPHA * overhead;
    }
    st->rto_backoff = 1.0;
}

double estimate_air_time(int rung_idx, int payload_len)
{
    link_mode_t mode = ladder_mode(rung_idx);
    int symbol_len = CP_LEN + SYM_TILE[mode] * FFT_BINS;
    int preamble = 3 * DET_T[mode] * FFT_BINS + symbol_len;
    int n_hdr = (conv_cc_elements(CC_R13, HEADER_BITS) + N_DATA_CARRIERS - 1)
                / N_DATA_CARRIERS;
    int bits = 20 + 8 * payload_len + 16;
    int mu = ladder_mod(rung_idx) == MOD_QAM16
                 ? 4 : (ladder_mod(rung_idx) == MOD_QPSK ? 2 : 1);
    int cap = N_DATA_CARRIERS * mu;
    int coded = conv_cc_elements(ladder_spd(rung_idx), bits);
    int n_data = (coded + cap - 1) / cap;
    return (double)(preamble + (n_hdr + n_data) * symbol_len) / 12000.0;
}

static double rng_uniform(station_t *st, double lo, double hi)
{
    st->rng = st->rng * 6364136223846793005ull + 1442695040888963407ull;
    return lo + (hi - lo) * ((double)(st->rng >> 11) / 9007199254740992.0);
}

/* --- shared message store (see ST_POOL_SLOTS in station.h) ------------
 * A free list over fixed-size slots: O(1), no fragmentation, and slots
 * never move, so a held message stays contiguous for the fragment
 * arithmetic that reads it. */

static void pool_init(station_t *st)
{
    int i;
    for (i = 0; i < ST_POOL_SLOTS; i++)
        st->pool_next[i] = i + 1 < ST_POOL_SLOTS ? i + 1 : -1;
    st->pool_head = 0;
    st->pool_used = 0;
    st->pool_hwm = 0;
    for (i = 0; i < 3 * ST_MAX_MSGS; i++)
        st->qslot[i / ST_MAX_MSGS][i % ST_MAX_MSGS] = -1;
    for (i = 0; i < ST_DELIVERED_MAX; i++)
        st->delivered_slot[i] = -1;
    st->cur_prio.slot = -1;
    st->cur_bulk.slot = -1;
}

/* Peak slots live in ANY station this process has run, and the number of
 * allocations refused. ST_POOL_SLOTS has to cover the first; the second
 * must stay 0 or messages were silently dropped. Diagnostic only -- two
 * ints, and the only reason the default is a measurement rather than a
 * guess. */
static int g_pool_peak, g_pool_fail, g_pool_dbl;

int station_pool_peak(void) { return g_pool_peak; }
int station_pool_refused(void) { return g_pool_fail; }
int station_pool_double_free(void) { return g_pool_dbl; }

int station_pool_free(const station_t *st)
{
    return ST_POOL_SLOTS - st->pool_used;
}

static int pool_alloc(station_t *st)
{
    int s = st->pool_head;
    if (s < 0) {
        g_pool_fail++;
        return -1;
    }
    st->pool_head = st->pool_next[s];
    if (++st->pool_used > st->pool_hwm)
        st->pool_hwm = st->pool_used;
    if (st->pool_used > g_pool_peak)
        g_pool_peak = st->pool_used;
    return s;
}

static void pool_free(station_t *st, int s)
{
    int k;
    if (s < 0)
        return;
    /* A slot freed twice ends up on the free list twice, and the next
     * two allocations then hand the SAME payload to two owners -- which
     * would present as a corrupted message, not as a crash. The list is
     * ST_POOL_SLOTS long; walking it is far cheaper than that bug. Every
     * release also sets its handle to -1, so this should never fire. */
    for (k = st->pool_head; k >= 0; k = st->pool_next[k])
        if (k == s) {
            g_pool_dbl++;
            return;
        }
    st->pool_next[s] = st->pool_head;
    st->pool_head = s;
    st->pool_used--;
}

/* payload of a held message, or NULL once its slot has gone back.
 *
 * It used to return st->pool[-1] for a released message, and the burst
 * transmit paths memcpy'd from it straight into a packet -- an
 * out-of-bounds READ that went on the air. At the default ST_MSG_MAX
 * the underflow lands inside link_ctl_t and is invisible; at the
 * shipping 3328/4096 it is 3 kB outside the object. Reproduced under
 * ASan from ordinary wire traffic (a data frame, an ack, a partial
 * bitmap). The callers must check. */
static uint8_t *msg_data(station_t *st, const st_msg_t *m)
{
    return m->slot >= 0 ? st->pool[m->slot] : 0;
}

/* Drop the burst state as a UNIT.
 *
 * Clearing only .active left window_left, stream_ok and the bitmaps
 * behind, and burst_stream_ready() does not test .active -- so the next
 * poll re-entered burst_send_stream against a message that had already
 * been released. The transfer id survives so a new transfer does not
 * reuse the id the peer still has state for. */
static void burst_disengage(station_t *st)
{
    int id = st->btx.id;
    memset(&st->btx, 0, sizeof(st->btx));
    st->btx.id = id;
}

/* The message an engaged burst carries: cur_bulk, or cur_prio for a
 * long INTERACTIVE message (btx.prio). Every burst path reads, releases
 * and counts it through here. */
static st_msg_t *btx_msg(station_t *st)
{
    return st->btx.prio ? &st->cur_prio : &st->cur_bulk;
}

/* Skip a sequence number (the give-up jump, station.h): the peer will
 * discard what it holds of our legacy messages, so every one in flight
 * starts over from its first byte. Never called with a fragment
 * pending -- its old seq would follow the jump. */
static void seq_jump(station_t *st)
{
    st->seq = (st->seq + 1) & 3;
    if (st->cur_prio.active)
        st->cur_prio.off = 0;
    if (st->cur_bulk.active && !(st->btx.active && !st->btx.prio))
        st->cur_bulk.off = 0;
}

/* finish with a message and give its slot back */
static void msg_release(station_t *st, st_msg_t *m)
{
    pool_free(st, m->slot);
    m->slot = -1;
    m->active = 0;
    m->len = 0;
    m->off = 0;
}

const uint8_t *station_delivered(const station_t *st, int i)
{
    if (i < 0 || i >= st->delivered_n || st->delivered_slot[i] < 0)
        return 0;
    return st->pool[st->delivered_slot[i]];
}

void station_delivered_reset(station_t *st)
{
    int i;
    for (i = 0; i < st->delivered_n; i++) {
        pool_free(st, st->delivered_slot[i]);
        st->delivered_slot[i] = -1;
        st->delivered_len[i] = 0;
        st->delivered_src[i] = 0;
    }
    st->delivered_n = 0;
}

/* what the legacy ack path does to a message a burst is still sending;
 * exposed for the regression test, which cannot reach it any other way */
void msg_release_for_test(station_t *st)
{
    msg_release(st, &st->cur_bulk);
}

void station_abort_bulk(station_t *st)
{
    if (st->btx.active && !st->btx.prio) {
        st->btx_poison |= 1 << st->btx.id;  /* the peer may hold part */
        burst_disengage(st);
    }
    /* the in-flight legacy fragment refers to the message being freed:
     * left active, its ack would advance a dead struct and release a
     * slot that a later message may already own */
    st->pending.active = 0;
    if (st->cur_bulk.active)
        st->stats.msgs_dropped[QOS_BULK]++;
    msg_release(st, &st->cur_bulk);
}

int station_drop_traffic(station_t *st)
{
    int q, n = 0;
    /* the peer may hold part of a legacy message: the give-up rule,
     * a sequence jump, makes it discard that -- after clearing the
     * pending fragment, whose old seq must not follow the jump */
    int partial = st->pending.active || st->cur_prio.off > 0
                  || (st->cur_bulk.off > 0
                      && !(st->btx.active && !st->btx.prio));

    if (st->btx.active) {        /* ... and a burst it holds by its id */
        st->btx_poison |= 1 << st->btx.id;
        burst_disengage(st);
    }
    st->pending.active = 0;
    if (partial)
        seq_jump(st);
    if (st->cur_prio.active) {
        st->stats.msgs_dropped[st->cur_prio.qos]++;
        msg_release(st, &st->cur_prio);
        n++;
    }
    if (st->cur_bulk.active) {
        st->stats.msgs_dropped[QOS_BULK]++;
        msg_release(st, &st->cur_bulk);
        n++;
    }
    for (q = 0; q < 3; q++)
        while (st->qcount[q] > 0) {
            int pos = st->qhead[q];
            pool_free(st, st->qslot[q][pos]);
            st->qslot[q][pos] = -1;
            st->qhead[q] = (pos + 1) % ST_MAX_MSGS;
            st->qcount[q]--;
            st->stats.msgs_dropped[q]++;
            n++;
        }
    /* nothing owed either: no ack, bitmap or capability record goes out
     * for a board with nobody behind it */
    st->reply_due = 0;
    st->brx.ack_due = 0;
    st->caps_kick = 0;
    st->caps_reply_due = 0;
    st->caps_inflight = 0;
    /* and no reply timer for a frame whose message is gone: its lapse
     * would charge a loss to the ladder */
    st->await_until = -1.0;
    st->expects_reply = 0;
    st->streak = 0;
    {   /* the peers the station is not talking to owe nothing either */
        int i;
        for (i = 0; i < ST_PEERS; i++) {
            st->peers[i].caps_kick = 0;
            st->peers[i].caps_reply_due = 0;
            st->peers[i].caps_inflight = 0;
            st->peers[i].brx.ack_due = 0;
        }
    }
    st->stats.dropped += n;
    return n;
}

void station_init(station_t *st, const station_phy_t *phy, uint64_t seed)
{
    memset(st, 0, sizeof(*st));
    pool_init(st);
    ctl_init(&st->ctl);
    st->phy = *phy;
    st->last_rx_seq = -1;
    st->last_tx_rung = -1;
    st->await_until = -1.0;
    st->turnaround = 0.3;
    st->timeout_margin = 2.0;
    st->backoff_lo = 1.0;
    st->backoff_hi = 6.0;
    st->afc_max_trim_hz = 150.0;
    st->rng = seed ? seed : 1;
    st->diag_last_rung = -1;
    st->rto_backoff = 1.0;
    /* what we declare: everything the link layer implements. The
     * firmware ORs in CAP_BCAST; an operator or a test masks bits out
     * (a station with streaming switched off declares it). */
    st->my_caps = CAP_STREAM | CAP_EXT | CAP_LDPC | CAP_BURST;
    st->my_win_max = BURST_STREAM_MAX;
    st->my_max_rung = ladder_n() - 1;
    st->caps_next_t = 0.0; /* optimistic until a bitmap says otherwise */
    st->max_tries = ST_MAX_TRIES;
    st->ai = -1;           /* station addressing: no active peer yet */
}

static void diag(station_t *st, int ev, int a, int b, int c, int d,
                 double t)
{
    if (st->diag_cb)
        st->diag_cb(st->diag_ctx, ev, a, b, c, d, t);
}

void station_set_diag(station_t *st,
                      void (*cb)(void *ctx, int ev, int a, int b, int c,
                                 int d, double t),
                      void *ctx)
{
    st->diag_cb = cb;
    st->diag_ctx = ctx;
}

/* ===================== station addressing ============================
 * (ST_PEERS in station.h). Everything here is inert with my_id 0. */

static int addr_on(const station_t *st) { return st->my_id != 0; }

/* bytes the source prefix adds to every link frame's payload */
static int addr_bytes(const station_t *st) { return st->my_id ? 1 : 0; }

/* the head of queue q may go to the active peer */
static int q_ready(const station_t *st, int q)
{
    if (!st->qcount[q])
        return 0;
    return !addr_on(st) || st->qdst[q][st->qhead[q]] == st->peer_id;
}

/* Priority traffic that may go out ahead of an engaged burst. None
 * while the burst carries the interactive message itself: it holds
 * cur_prio, and what is queued waits behind it. */
static int prio_ahead(const station_t *st)
{
    if (st->btx.active && st->btx.prio)
        return 0;
    return st->cur_prio.active || q_ready(st, QOS_CONTROL)
           || q_ready(st, QOS_INTERACTIVE);
}

/* traffic for the ACTIVE peer (the transmit decision's view) */
static int has_traffic_active(const station_t *st)
{
    return st->pending.active || st->cur_prio.active || st->cur_bulk.active
           || st->btx.active || q_ready(st, 0) || q_ready(st, 1)
           || q_ready(st, 2);
}

/* Nothing in flight, owed or half-reassembled with the active peer: the
 * only state in which the station may switch to another. Every term is
 * load-bearing -- a switch with any of them set would carry it to the
 * wrong peer (test_link "addressing: quiet"). */
static int st_quiet(const station_t *st)
{
    return !st->pending.active && !st->cur_prio.active
           && !st->cur_bulk.active && !st->btx.active
           && !(st->brx.active && !st->brx.done) && !st->brx.ack_due
           && !st->reply_due && !st->caps_reply_due && !st->caps_inflight
           && !st->caps_kick && st->await_until < 0.0
           && !st->assembly_len[0] && !st->assembly_len[1];
}

/* keep in step with st_link_t's saved fields */
static void link_save(const station_t *st, st_link_t *m)
{
    m->ctl = st->ctl;
    m->seq = st->seq;
    m->last_rx_seq = st->last_rx_seq;
    m->last_tx_rung = st->last_tx_rung;
    m->peer = st->peer;
    m->caps_reply_due = st->caps_reply_due;
    m->caps_sent = st->caps_sent;
    m->caps_confirmed = st->caps_confirmed;
    m->caps_inflight = st->caps_inflight;
    m->caps_tries = st->caps_tries;
    m->caps_seq = st->caps_seq;
    m->caps_kick = st->caps_kick;
    m->caps_next_t = st->caps_next_t;
    m->btx = st->btx;
    m->btx_poison = st->btx_poison;
    m->brx = st->brx;
    memcpy(m->rto_srtt, st->rto_srtt, sizeof(m->rto_srtt));
    memcpy(m->rto_rttvar, st->rto_rttvar, sizeof(m->rto_rttvar));
    m->rto_backoff = st->rto_backoff;
    memcpy(m->rto_have, st->rto_have, sizeof(m->rto_have));
    m->rto_ambiguous = st->rto_ambiguous;
    m->peer_lost = st->peer_lost;
    m->streak = st->streak;
    m->last_cfo_hz = st->last_cfo_hz;
    m->has_cfo = st->has_cfo;
}

static void link_load(station_t *st, const st_link_t *m)
{
    st->ctl = m->ctl;
    st->seq = m->seq;
    st->last_rx_seq = m->last_rx_seq;
    st->last_tx_rung = m->last_tx_rung;
    st->peer = m->peer;
    st->caps_reply_due = m->caps_reply_due;
    st->caps_sent = m->caps_sent;
    st->caps_confirmed = m->caps_confirmed;
    st->caps_inflight = m->caps_inflight;
    st->caps_tries = m->caps_tries;
    st->caps_seq = m->caps_seq;
    st->caps_kick = m->caps_kick;
    st->caps_next_t = m->caps_next_t;
    st->btx = m->btx;
    st->btx_poison = m->btx_poison;
    st->brx = m->brx;
    memcpy(st->rto_srtt, m->rto_srtt, sizeof(st->rto_srtt));
    memcpy(st->rto_rttvar, m->rto_rttvar, sizeof(st->rto_rttvar));
    st->rto_backoff = m->rto_backoff;
    memcpy(st->rto_have, m->rto_have, sizeof(st->rto_have));
    st->rto_ambiguous = m->rto_ambiguous;
    st->peer_lost = m->peer_lost;
    st->streak = m->streak;
    st->last_cfo_hz = m->last_cfo_hz;
    st->has_cfo = m->has_cfo;
}

/* a never-met peer: the defaults station_init gives the per-peer fields */
static void link_fresh(st_link_t *m, int id, double t)
{
    memset(m, 0, sizeof(*m));
    m->id = id;
    m->heard_t = -1.0;
    m->sent_t = -1.0;
    m->touch_t = t;
    ctl_init(&m->ctl);
    m->last_rx_seq = -1;
    m->last_tx_rung = -1;
    m->rto_backoff = 1.0;
}

static int peer_find(const station_t *st, int id)
{
    int i;
    for (i = 0; i < ST_PEERS; i++)
        if (st->peers[i].id == id)
            return i;
    return -1;
}

/* A table entry for a new peer: a free one, else the least recently used
 * among those idle past ST_PEER_FORGET_S (never the active one). -1 when
 * the table is full of peers that may still remember us -- evicting one
 * of those could reset a sequence number it would take for a duplicate. */
static int peer_alloc(station_t *st, int id, double t)
{
    int i, best = -1;
    for (i = 0; i < ST_PEERS; i++)
        if (st->peers[i].id == 0) {
            best = i;
            break;
        }
    if (best < 0)
        for (i = 0; i < ST_PEERS; i++) {
            const st_link_t *m = &st->peers[i];
            if (i == st->ai || t - m->touch_t <= ST_PEER_FORGET_S)
                continue;
            if (best < 0 || m->touch_t < st->peers[best].touch_t)
                best = i;
        }
    if (best >= 0)
        link_fresh(&st->peers[best], id, t);
    return best;
}

/* make table entry idx the active peer (quiet checked by the caller) */
static void peer_switch(station_t *st, int idx)
{
    if (idx == st->ai)
        return;
    if (st->ai >= 0)
        link_save(st, &st->peers[st->ai]);
    link_load(st, &st->peers[idx]);
    st->ai = idx;
    st->peer_id = st->peers[idx].id;
    st->diag_last_rung = -1;      /* report the new peer's rung afresh */
    st->stats.peer_switches++;
}

/* Expire what an active peer silent for ST_PARTIAL_STALE_S left half
 * received -- called only when ANOTHER station wants the channel. */
static void st_expire(station_t *st, double t)
{
    st_link_t *m;
    int had;
    if (!addr_on(st) || st->ai < 0)
        return;
    m = &st->peers[st->ai];
    if (m->heard_t >= 0.0 && t - m->heard_t <= ST_PARTIAL_STALE_S)
        return;
    had = st->assembly_len[0] + st->assembly_len[1];
    if (had > 0) {
        /* its next fragment carries last + 1 and would be appended to
         * nothing: drop its frames until the sequence jumps */
        m->rx_poison = 1;
        st->assembly_len[0] = 0;
        st->assembly_len[1] = 0;
        st->stats.rx_discards++;
        diag(st, ST_EV_RX_DISCARD, st->last_rx_seq, -2, had, 0, t);
    }
    if (st->brx.active && !st->brx.done) {
        int id = st->brx.id;
        memset(&st->brx, 0, sizeof(st->brx));
        st->brx.id = id;
    }
    st->brx.ack_due = 0;
    st->reply_due = 0;
}

/* Switch to peer `id` if the station is quiet (expiring a stale partial
 * first). 1 = `id` is now active. */
static int st_try_switch(station_t *st, int id, double t)
{
    int idx;
    if (id == st->peer_id && st->ai >= 0)
        return 1;
    if (!st_quiet(st))
        st_expire(st, t);
    if (!st_quiet(st))
        return 0;
    idx = peer_find(st, id);
    if (idx < 0)
        idx = peer_alloc(st, id, t);
    if (idx < 0)
        return 0;
    peer_switch(st, idx);
    return 1;
}

/* who the transmitter should serve next: the head of the highest-QoS
 * queue, else a peer whose capability probe was kicked; 0 = nobody */
static int next_dst(const station_t *st)
{
    int q, i;
    for (q = 0; q < 3; q++)
        if (st->qcount[q])
            return st->qdst[q][st->qhead[q]];
    for (i = 0; i < ST_PEERS; i++)
        if (i != st->ai && st->peers[i].id && st->peers[i].caps_kick)
            return st->peers[i].id;
    return 0;
}

/* drop the head of queue q (its destination cannot be reached) */
static void drop_head(station_t *st, int q, double t)
{
    int pos = st->qhead[q];
    diag(st, ST_EV_GIVEUP, q, st->qlen[q][pos], 0, 0, t);
    pool_free(st, st->qslot[q][pos]);
    st->qslot[q][pos] = -1;
    st->qhead[q] = (pos + 1) % ST_MAX_MSGS;
    st->qcount[q]--;
    st->stats.dropped++;
    st->stats.msgs_dropped[q]++;
}

/* data_encode with the source prefix when addressing is on */
static int st_data_encode(const station_t *st, uint32_t reserved,
                          const uint8_t *payload, int len, uint8_t *out)
{
    uint8_t tmp[256];
    if (!addr_on(st))
        return data_encode(reserved, payload, len, out);
    tmp[0] = (uint8_t)st->my_id;
    if (len > 255)
        len = 255;
    if (len > 0)
        memcpy(tmp + 1, payload, (size_t)len);
    return data_encode(reserved, tmp, len + 1, out);
}

/* every station frame is built here: the header seed takes the
 * destination (packets.c), set immediately before the build that
 * encodes it */
static int st_build(station_t *st, const uint8_t *bits, int n, int typ,
                    int rung, int16_t *out, int out_cap)
{
    packets_set_tx_addr(addr_on(st) ? st->peer_id : 0);
    return st->phy.build(st->phy.ctx, bits, n, typ, rung, out, out_cap);
}

static int st_build_burst(station_t *st, const uint8_t *blocks, int pkt_n,
                          int n_blocks, int typ, int rung, int resync,
                          int16_t *out, int out_cap)
{
    packets_set_tx_addr(addr_on(st) ? st->peer_id : 0);
    return st->phy.build_burst(st->phy.ctx, blocks, pkt_n, n_blocks, typ,
                               rung, resync, out, out_cap);
}

static int valid_id(int id) { return id >= 1 && id <= ST_ADDR_MAX; }

int station_set_id(station_t *st, int id)
{
    if (id != 0 && !valid_id(id))
        return -1;
    if (id == st->my_id)
        return 0;
    station_drop_traffic(st);
    st->assembly_len[0] = 0;
    st->assembly_len[1] = 0;
    memset(st->peers, 0, sizeof(st->peers));
    {   /* the per-peer fields start over: whatever they held belonged to
         * a conversation under the old identity */
        st_link_t fresh;
        link_fresh(&fresh, 0, 0.0);
        link_load(st, &fresh);
    }
    st->ai = -1;
    st->peer_id = 0;
    st->my_id = id;
    if (st->default_dst == id)
        st->default_dst = 0;
    packets_set_rx_addr(id);
    return 0;
}

int station_set_dst(station_t *st, int id)
{
    if (id != 0 && !valid_id(id))
        return -1;
    st->default_dst = id;
    return 0;
}

int station_select(station_t *st, int id, double t)
{
    if (!addr_on(st))
        return 1;                 /* one peer: it is always "selected" */
    if (!valid_id(id) || id == st->my_id)
        return 0;
    return st_try_switch(st, id, t);
}

int station_peer_link(const station_t *st, int id, st_link_t *out)
{
    int idx = id ? peer_find(st, id) : -1;
    if (idx < 0)
        return 0;
    *out = st->peers[idx];
    if (idx == st->ai)
        link_save(st, out);       /* the live fields, not the stale copy */
    return 1;
}

int station_peer_tx_rung(const station_t *st, int id, double t)
{
    st_link_t l;
    int r;
    if (!addr_on(st) || (id == st->peer_id && st->ai >= 0))
        return station_tx_rung(st, t);
    if (!station_peer_link(st, id, &l))
        return -1;
    r = ctl_tx_rung_for_class(&l.ctl, t, 2);
    if (r > st->my_max_rung)
        r = st->my_max_rung;
    if (l.peer.valid && l.peer.max_rung >= 0 && r > l.peer.max_rung)
        r = l.peer.max_rung;
    return r;
}

int station_peer_at(const station_t *st, int n)
{
    int i;
    for (i = 0; i < ST_PEERS; i++)
        if (st->peers[i].id && n-- == 0)
            return st->peers[i].id;
    return 0;
}

int station_set_ident(station_t *st, const char *call, const char *qth)
{
    uint8_t v[CALL_QTH_BYTES];
    int set = call != 0;
    if (set && call_qth_pack(call, qth, v) != 0)
        return -1;
    if (set == st->my_ident_set
        && (!set || memcmp(v, st->my_ident, CALL_QTH_BYTES) == 0))
        return 0;                     /* no change: nothing to push */
    st->my_ident_set = set;
    if (set)
        memcpy(st->my_ident, v, CALL_QTH_BYTES);
    else
        memset(st->my_ident, 0, CALL_QTH_BYTES);
    if (st->peer.valid)
        st->caps_reply_due = 1;       /* push the new record */
    return 0;
}

int station_peer_ident(const station_t *st, int id,
                       char call[BEACON_CALL_MAX + 1], char qth[7])
{
    const st_caps_t *c = &st->peer;   /* unaddressed: the one peer */
    if (addr_on(st) && !(st->ai >= 0 && id == st->peer_id)) {
        int idx = id ? peer_find(st, id) : -1;
        if (idx < 0)
            return -1;
        c = &st->peers[idx].peer;     /* saved when it stopped being active */
    }
    if (!c->valid || !c->has_ident)
        return -1;
    return call_qth_unpack(c->ident, call, qth);
}

int station_frame_src(const station_t *st, const uint8_t *bits, int nbits)
{
    int i, v = 0;
    if (!addr_on(st) || nbits < 36 + 8)
        return 0;
    for (i = 0; i < 8; i++)
        v = (v << 1) | (bits[20 + i] & 1);
    return v;
}

int station_delivered_src(const station_t *st, int i)
{
    if (i < 0 || i >= st->delivered_n)
        return 0;
    return st->delivered_src[i];
}

const char *station_diag_name(int ev)
{
    static const char *names[] = {
        "TX", "RX", "TIMEOUT", "RUNG", "BURST_ENGAGE", "BURST_FRAG",
        "BURST_ACKTX", "BURST_ACKRX", "BURST_PROBE", "BURST_DONE",
        "BURST_STREAM", "BURST_SRX", "BURST_SOFF", "RTO",
        "BURST_WIN", "BURST_REFRAG", "CAPS", "GIVEUP", "RX_DISCARD",
    };
    return ev >= 0 && ev < (int)(sizeof(names) / sizeof(names[0]))
               ? names[ev]
               : "?";
}

static const char *diag_flags_name(int f)
{
    switch (f) {
    case 0: return "data";
    case FLAG_LAST_FRAGMENT: return "last-frag";
    case FLAG_NO_DATA: return "no-data";
    case FLAG_BURST_ACK: return "burst-ack";
    case FLAG_PRIO_STREAM: return "stream";
    case FLAG_PRIO_STREAM | FLAG_LAST_FRAGMENT: return "stream+last";
    case FLAG_BURST_DATA: return "burst-data";
    case FLAG_CAPS: return "caps";
    default: return "?";
    }
}

static const char *diag_typ_name(int t)
{
    switch (t) {
    case PKT_TYP_BEACON: return "beacon";
    case PKT_TYP_DATA: return "data";
    case PKT_TYP_EXT_DATA: return "ext-data";
    case PKT_TYP_BCAST: return "bcast";
    case PKT_TYP_BCSTAT: return "bcast-stats";
    default: return "?";
    }
}

void station_diag_format(int ev, int a, int b, int c, int d,
                         char *out, int cap)
{
    switch (ev) {
    case ST_EV_TX:
        snprintf(out, (size_t)cap, "tx: rung %d, %s frame, flags %s, "
                 "%d B payload", a, diag_typ_name(b), diag_flags_name(c),
                 d);
        break;
    case ST_EV_RX:
        snprintf(out, (size_t)cap, "rx: flags %s, seq %d, ack %d, "
                 "snr %+.1f dB", diag_flags_name(a), b, c, d / 10.0);
        break;
    case ST_EV_TIMEOUT:
        snprintf(out, (size_t)cap, "TIMEOUT at rung %d -> %d consecutive "
                 "loss(es)%s", b, a,
                 c == 2 ? " (channel busy with other stations, forgiven)"
                 : c ? " (first burst-ack miss, forgiven)" : "");
        break;
    case ST_EV_RUNG:
        {
            char from[16];
            /* -1 is "no rung yet", not rung minus one */
            if (a < 0)
                snprintf(from, sizeof(from), "none");
            else
                snprintf(from, sizeof(from), "%d", a);
            if (d < 0)
                snprintf(out, (size_t)cap, "rung %s -> %d (losses %d, no "
                         "peer report -- request stands)", from, b, c);
            else
                snprintf(out, (size_t)cap, "rung %s -> %d (losses %d, "
                         "cap %d)", from, b, c, d);
        }
        break;
    case ST_EV_BURST_ENGAGE:
        snprintf(out, (size_t)cap, "burst engage: %d frag(s) x %d B, "
                 "transfer %d", a, b, c);
        break;
    case ST_EV_BURST_FRAG:
        snprintf(out, (size_t)cap, "burst frag %d%s, window left %d",
                 a, b ? " +ack-request" : "", c);
        break;
    case ST_EV_BURST_ACKTX:
        snprintf(out, (size_t)cap, "bitmap ack sent (transfer %d, %d B)",
                 a, b);
        break;
    case ST_EV_BURST_ACKRX:
        snprintf(out, (size_t)cap, "bitmap ack: %d/%d frag(s) delivered",
                 a, b);
        break;
    case ST_EV_BURST_PROBE:
        snprintf(out, (size_t)cap, "%s -> 1-frame probe (transfer %d)",
                 b ? "burst window unanswered" : "burst timeout", a);
        break;
    case ST_EV_BURST_DONE:
        snprintf(out, (size_t)cap, "burst transfer %s",
                 a ? "received whole" : "fully acked");
        break;
    case ST_EV_BURST_STREAM:
        snprintf(out, (size_t)cap, "STREAMED %d block(s) behind one "
                 "preamble, %d samples (%.1f s air), resync %d", a, b,
                 b / 12000.0, c);
        break;
    case ST_EV_BURST_SRX:
        snprintf(out, (size_t)cap, "stream rx: %d of %d block(s) decoded",
                 a, b);
        break;
    case ST_EV_BURST_SOFF:
        snprintf(out, (size_t)cap, "streaming OFF for this transfer: %s",
                 a == ST_SOFF_BUILD ? "the PHY refused to build"
                 : a == ST_SOFF_NOACK ? "the peer's walk did not follow"
                 : a == ST_SOFF_TIMEOUT ? "windows kept timing out"
                 : "?");
        break;
    case ST_EV_RTO:
        snprintf(out, (size_t)cap, "reply timer: srtt %d ms, var %d ms "
                 "-> budget %d ms (air term %d ms)", a, b, c, d);
        break;
    case ST_EV_BURST_WIN:
        snprintf(out, (size_t)cap, "burst window %d of %d (ceiling), "
                 "%d frag(s), %d s air", b, a, c, d);
        break;
    case ST_EV_BURST_REFRAG:
        snprintf(out, (size_t)cap, "frag %d B exceeds the air cap at "
                 "rung %d (%d frags) -> disengage, legacy path", a, b, c);
        break;
    case ST_EV_CAPS:
        if (a == 3)
            snprintf(out, (size_t)cap, "caps: no answer after %d tries -- "
                     "defaults apply", b);
        else
            snprintf(out, (size_t)cap, "caps %s: %s%s%s%s%s%s msg %d B, "
                     "window %d", a == 2 ? "received" : a == 1 ? "sent (reply)"
                                                                : "sent",
                     (b & CAP_STREAM) ? "stream " : "",
                     (b & CAP_EXT) ? "ext " : "", (b & CAP_LDPC) ? "ldpc " : "",
                     (b & CAP_BURST) ? "burst " : "",
                     (b & CAP_BCAST) ? "bcast " : "",
                     (b & CAP_BC_STATS) ? "bcstats " : "", c, d);
        break;
    case ST_EV_GIVEUP:
        snprintf(out, (size_t)cap, "message DROPPED: %d B %s message, "
                 "%d B acknowledged, no answer after %d tr%s", b,
                 a == QOS_CONTROL ? "control"
                 : a == QOS_INTERACTIVE ? "interactive" : "bulk",
                 d, c, c == 1 ? "y" : "ies");
        break;
    case ST_EV_RX_DISCARD:
        if (b == -2)
            snprintf(out, (size_t)cap, "silent peer's partial message "
                     "expired for another station: discarded %d B", c);
        else
            snprintf(out, (size_t)cap, "peer's sequence jumped %d -> %d: "
                     "discarded %d B of a message it gave up on", a, b, c);
        break;
    default:
        snprintf(out, (size_t)cap, "%s a=%d b=%d c=%d d=%d",
                 station_diag_name(ev), a, b, c, d);
        break;
    }
}

/* report a tx-rung change with the controller inputs that caused it */
static void diag_rung(station_t *st, int rung, double t)
{
    if (st->diag_cb && rung != st->diag_last_rung) {
        link_diag_t d;
        ctl_diag(&st->ctl, t, &d);
        diag(st, ST_EV_RUNG, st->diag_last_rung, rung, d.losses, d.cap, t);
    }
    st->diag_last_rung = rung;
}

void station_set_freq_trim(station_t *st,
                           void (*trim_cb)(void *ctx, double hz),
                           void *ctx, double max_trim_hz, int anchor)
{
    st->freq_trim_cb = trim_cb;
    st->trim_ctx = ctx;
    if (max_trim_hz > 0.0)
        st->afc_max_trim_hz = max_trim_hz;
    st->afc_anchor = anchor;
    st->afc_total_hz = 0.0; /* new actuator starts at its rest frequency */
}

double station_freq_trim(station_t *st, double hz)
{
    double nt = st->afc_total_hz + hz, delta;
    if (nt > st->afc_max_trim_hz)
        nt = st->afc_max_trim_hz;
    if (nt < -st->afc_max_trim_hz)
        nt = -st->afc_max_trim_hz;
    delta = nt - st->afc_total_hz;
    if (delta != 0.0) {
        if (st->freq_trim_cb)
            st->freq_trim_cb(st->trim_ctx, delta);
        st->afc_total_hz = nt;
    }
    return delta;
}

double station_freq_trim_total(const station_t *st)
{
    return st->afc_total_hz;
}

int station_submit(station_t *st, const uint8_t *data, int len, int qos)
{
    return station_submit_to(st, st->default_dst, data, len, qos);
}

int station_submit_to(station_t *st, int dst, const uint8_t *data, int len,
                      int qos)
{
    int pos, slot;
    if (len > ST_MSG_MAX || st->qcount[qos] >= ST_MAX_MSGS)
        return -1;
    if (addr_on(st) && (!valid_id(dst) || dst == st->my_id))
        return -1;           /* addressed: it must name another station */
    slot = pool_alloc(st);
    if (slot < 0)
        return -1; /* store full: the same back-pressure as a full queue */
    pos = (st->qhead[qos] + st->qcount[qos]) % ST_MAX_MSGS;
    memcpy(st->pool[slot], data, (size_t)len);
    st->qslot[qos][pos] = slot;
    st->qlen[qos][pos] = len;
    st->qdst[qos][pos] = addr_on(st) ? dst : 0;
    st->qcount[qos]++;
    return 0;
}

int station_has_traffic(const station_t *st)
{
    return st->pending.active || st->cur_prio.active || st->cur_bulk.active
           || st->btx.active || st->qcount[0] || st->qcount[1]
           || st->qcount[2];
}

int station_wants_tx(const station_t *st)
{
    int i;
    if (station_has_traffic(st) || st->caps_kick || st->caps_reply_due
        || st->reply_due || st->brx.ack_due)
        return 1;
    for (i = 0; i < ST_PEERS; i++)
        if (i != st->ai && st->peers[i].id && st->peers[i].caps_kick)
            return 1;
    return 0;
}

int station_owes_or_awaits(const station_t *st)
{
    return st->reply_due || st->brx.ack_due || st->caps_reply_due
           || st->await_until >= 0;
}

/* ---- burst (selective-repeat) helpers ---- */

static void pop_msg(station_t *st, int qos, st_msg_t *dst);

static int burst_all_acked(const station_t *st)
{
    int i;
    for (i = 0; i < st->btx.n; i++)
        if (!(st->btx.acked[i >> 3] & (1 << (i & 7))))
            return 0;
    return 1;
}

/* next fragment that is neither acked nor already sent this window */
static int burst_next_candidate(const station_t *st, int from)
{
    int i, idx;
    for (i = 0; i < st->btx.n; i++) {
        idx = (from + i) % st->btx.n;
        if (!(st->btx.acked[idx >> 3] & (1 << (idx & 7)))
            && !(st->btx.sent[idx >> 3] & (1 << (idx & 7))))
            return idx;
    }
    return -1;
}

static int burst_candidates_left(const station_t *st)
{
    int i, c = 0;
    for (i = 0; i < st->btx.n; i++)
        if (!(st->btx.acked[i >> 3] & (1 << (i & 7)))
            && !(st->btx.sent[i >> 3] & (1 << (i & 7))))
            c++;
    return c;
}

/* Air time of one streamed window: the fixed preamble+header is paid
 * once, then n_blocks data blocks. (estimate_air_time charges the fixed
 * cost per frame, so subtract it back out for the blocks after the
 * first -- that saving is the whole point of streaming.) */
/* Air time of one streamed window, from the BUILDER rather than a model.
 *
 * The model this replaces was wrong three ways, all in the same
 * direction: estimate_air_time(rung, 0) is not the fixed cost (a 36-bit
 * packet still fills data symbols, so those were subtracted from every
 * block), the callers pass the FRAGMENT size while a block carries
 * BURST_SUBHDR + fragment, and the ZC resync symbols were not counted at
 * all. Measured against tx_burst_len, a window the model called 28.6 s
 * was really 37.0 s -- so BURST_WIN_MAX_AIR_S, whose whole purpose is
 * "a single transmission must never outlast a plausible fade", was
 * being enforced against a number 23 % short.
 *
 * payload_len is the fragment size, as the callers have it. */
static double stream_air_time(int rung_idx, int payload_len, int n_blocks)
{
    int pkt_n = 36 + 8 * (BURST_SUBHDR + payload_len);
    int samples = tx_burst_len(ladder_mode(rung_idx), pkt_n,
                               ladder_mod(rung_idx), ladder_spd(rung_idx),
                               n_blocks, BURST_STREAM_RESYNC);
    if (samples <= 0)          /* bad argument: refuse by over-reporting */
        return 1e9;
    return (double)samples / 12000.0;
}

double stream_air_time_pub(int rung_idx, int payload_len, int n_blocks)
{
    return stream_air_time(rung_idx, payload_len, n_blocks);
}

/* Largest window that stays inside the air-time cap. Never returns 0:
 * one fragment must always be sendable, whatever it costs. */
static int burst_win_air_cap(int rung_idx, int payload_len, int want)
{
    while (want > 1
           && stream_air_time(rung_idx, payload_len, want)
                  > BURST_WIN_MAX_AIR_S)
        want--;
    return want;
}

/* engage burst mode for the current/next bulk message if eligible */
/* The rung this station will actually TRANSMIT at: the controller's
 * choice clamped by our own ceiling and by the fastest rung the peer
 * declared it accepts. The controller keeps its own view -- clamping
 * inside ctl would poison the offset learning with rungs it never
 * chose. */
static int st_tx_rung(const station_t *st, double t, int qos)
{
    int r = ctl_tx_rung_for_class(&st->ctl, t, qos);
    if (r > st->my_max_rung)
        r = st->my_max_rung;
    if (st->peer.valid && st->peer.max_rung >= 0
        && r > st->peer.max_rung)
        r = st->peer.max_rung;
    return r;
}

/* a frame carrying no user data: never above ST_ACK_RUNG_MAX (station.h) */
static int ack_rung_cap(int rung)
{
    return rung > ST_ACK_RUNG_MAX ? ST_ACK_RUNG_MAX : rung;
}

static int st_ack_rung(const station_t *st, double t)
{
    return ack_rung_cap(st_tx_rung(st, t, QOS_CONTROL));
}

int station_tx_rung(const station_t *st, double t)
{
    return st_tx_rung(st, t, 2 /* bulk: the unpenalised class */);
}

/* what we ask the peer to send at: never above our own ceiling. Called
 * only while building a frame, so this is also where the request is
 * recorded as SENT (ctl.req_sent, what the receivers follow). */
static int st_rx_request(station_t *st, double t)
{
    int r = ctl_rx_request(&st->ctl, t);
    if (r > st->my_max_rung)
        r = st->my_max_rung;
    st->ctl.req_sent = r;
    return r;
}

/* ---- capability handshake ---- */

static int caps_encode(const station_t *st, int ack, uint8_t *p)
{
    int f = (st->my_caps | (ack ? CAP_ACK : 0)) & 0xFF;
    /* Streaming is declared from the operator knob, NOT from the PHY
     * hooks: a streaming receiver (demoapp, the firmware) leaves
     * phy.receive_burst NULL by design and walks streams through
     * rxs_continue_burst instead -- the first version masked on the
     * hook and the smoke test promptly ran 29 frames instead of 5,
     * every window sent per-frame against a peer that streams fine. */
    if (!st->burst_stream)
        f &= ~CAP_STREAM;
    p[0] = CAPS_VER;
    p[1] = (uint8_t)f;
    p[2] = (uint8_t)(ST_MSG_MAX & 0xFF);
    p[3] = (uint8_t)(ST_MSG_MAX >> 8);
    p[4] = (uint8_t)(st->my_win_max > 0
                     && st->my_win_max < BURST_STREAM_MAX
                         ? st->my_win_max : BURST_STREAM_MAX);
    p[5] = (uint8_t)ST_POOL_SLOTS;
    p[6] = (uint8_t)(st->fw_ver & 0xFF);
    p[7] = (uint8_t)(st->fw_ver >> 8);
    p[8] = (uint8_t)BURST_MAX_FRAGS;
    p[9] = (uint8_t)(st->my_max_rung + 1);  /* 0 = unspecified */
    p[10] = (uint8_t)st->my_codecs;         /* 0 = we never said */
    if (!st->my_ident_set)
        return CAPS_LEN;      /* no identity: no air time spent on one */
    memcpy(p + CAPS_LEN, st->my_ident, CALL_QTH_BYTES);
    return CAPS_ID_LEN;
}

static int caps_decode(const uint8_t *pkt_bits, int pkt_n, st_caps_t *c)
{
    int plen = (pkt_n - 36) / 8, j, have;
    uint8_t p[CAPS_ID_LEN];
    if (plen < CAPS_LEN)
        return -1;
    have = plen < CAPS_ID_LEN ? plen : CAPS_ID_LEN;
    for (j = 0; j < have; j++) {
        int v = 0, b;
        for (b = 0; b < 8; b++)
            v = (v << 1) | (pkt_bits[20 + 8 * j + b] & 1);
        p[j] = (uint8_t)v;
    }
    if (p[0] != CAPS_VER)
        return -1;
    c->flags = p[1] & ~CAP_ACK;       /* the ACK bit is the leg, not a cap */
    c->msg_max = p[2] | (p[3] << 8);
    c->win_max = p[4];
    c->pool_slots = p[5];
    c->fw_ver = p[6] | (p[7] << 8);
    c->max_frags = p[8];
    c->max_rung = p[9] - 1;           /* 0 on the wire = -1: no ceiling */
    c->codecs = p[10];                /* 0 = its host never said */
    if (plen >= CAPS_ID_LEN) {        /* the identity, when it is whole */
        char call[BEACON_CALL_MAX + 1], qth[7];
        if (call_qth_unpack(p + CAPS_LEN, call, qth) == 0) {
            memcpy(c->ident, p + CAPS_LEN, CALL_QTH_BYTES);
            c->has_ident = 1;
        }
    }
    return 0;
}

/* Is it time to ask? Only when there is bulk to carry (a chat message
 * gains nothing from knowing the peer's window) and nothing else is in
 * flight, and never twice within the pacing interval. */
static int caps_probe_wanted(station_t *st, double t)
{
    if (st->peer.valid && t - st->peer.t < CAPS_STALE_S)
        return 0;
    if (st->peer.unanswered) {
        if (t < st->caps_next_t)
            return 0;
        st->peer.unanswered = 0;      /* re-probe: the link may be back */
        st->caps_tries = 0;
    }
    if (!(q_ready(st, QOS_BULK) || st->cur_bulk.active || st->caps_kick))
        return 0;
    if (st->btx.active || st->pending.active || st->caps_inflight)
        return 0;
    if (t < st->caps_next_t)
        return 0;
    if (st->caps_tries >= CAPS_TRIES) {
        st->peer.unanswered = 1;
        st->caps_next_t = t + CAPS_RETRY_S;
        diag(st, ST_EV_CAPS, 3, st->caps_tries, 0, 0, t);
        return 0;
    }
    return 1;
}

static int payload_cap(const station_t *st, int rung_idx, double max_air_s);

/* LONG INTERACTIVE MESSAGES ride the burst engine too. Stop-and-wait
 * sends one 27-byte packet per acknowledgment, whatever the rung:
 * measured on the radio stand, a 1000-byte chat line took 38 data frames
 * and 38 acks, 138.5 s, where the same bytes as bulk took ONE streamed
 * window and one bitmap, 9.1 s. So an interactive message that needs
 * more than one stop-and-wait frame is burst when the engine is free --
 * strict priority holds: it goes before bulk, and a waiting control
 * message keeps it on the legacy path. While a BULK burst is engaged it
 * stays legacy and preempts at fragment boundaries, as before. */
static int burst_try_engage(station_t *st, int rung_idx)
{
    st_msg_t *m;
    int n, prio = 0;
    if (st->burst_window < 2 || st->btx.active || st->pending.active)
        return 0;
    if (rung_idx < BURST_MIN_RUNG)
        return 0;
    if (!q_ready(st, QOS_CONTROL)
        && (st->cur_prio.active ? st->cur_prio.qos == QOS_INTERACTIVE
                                : q_ready(st, QOS_INTERACTIVE))) {
        if (!st->cur_prio.active)
            pop_msg(st, QOS_INTERACTIVE, &st->cur_prio);
        if (st->cur_prio.len - st->cur_prio.off
            <= payload_cap(st, rung_idx, QOS_MAX_AIR_S[QOS_INTERACTIVE]))
            return 0;   /* (what is left of) it fits one frame */
        prio = 1;
    } else if (st->cur_prio.active || q_ready(st, QOS_CONTROL)
               || q_ready(st, QOS_INTERACTIVE)) {
        return 0;
    }
    m = prio ? &st->cur_prio : &st->cur_bulk;
    if (!m->active) {
        if (!q_ready(st, QOS_BULK))
            return 0;
        pop_msg(st, QOS_BULK, m);
    }
    {
        int fs = burst_frag_size_for_rung(rung_idx);
        n = (m->len + fs - 1) / fs;
        if (n > BURST_MAX_FRAGS)
            return 0; /* too large for one transfer -> legacy fragments */
        st->btx.frag_size = fs;
        st->btx.last_len = m->len - (n - 1) * fs;
    }
    if (m->off > 0 || (prio && st->cur_bulk.active && st->cur_bulk.off > 0)) {
        /* (an interactive burst: a BULK message part-sent on the legacy
         * path starts over too -- the burst's first block makes the peer
         * discard the legacy bulk partial it holds in assembly[0], which
         * a burst shares; the jump below resets both offsets) */
        /* The legacy path STARTED this message (the ladder climbed past
         * BURST_MIN_RUNG mid-message, typically right after an EXTREME
         * bootstrap). The burst resends it from byte 0, so the peer's
         * legacy reassembly of the first part must go: it discards it
         * when the transfer's first block lands, or at the jump on our
         * next legacy frame if none does. Without either, a REFRAG back
         * to legacy resumed at the old offset into a reassembly the
         * burst had overwritten, and the next legacy bulk message landed
         * behind the stale length. */
        seq_jump(st);
    }
    st->btx.active = 1;
    st->btx.prio = prio;
    {   /* next transfer id, skipping any the peer may still hold a
         * partial of (btx_poison). All four suspect takes four
         * abandoned transfers in a row with no bitmap between them --
         * then nothing better is known, and the poison is dropped. */
        int id = st->btx.id, k;
        for (k = 0; k < 4; k++) {
            id = (id + 1) & 3;
            if (!(st->btx_poison & (1 << id)))
                break;
        }
        if (k == 4) {
            st->btx_poison = 0;
            id = (st->btx.id + 1) & 3;
        }
        st->btx.id = id;
    }
    st->btx.n = n;
    {   /* start optimistic: cover the whole transfer if the operator
         * ceiling and the air-time cap allow it, so a short transfer on
         * a good channel costs exactly one acknowledgment */
        int w = st->burst_window;
        if (w > BURST_STREAM_MAX)
            w = BURST_STREAM_MAX;
        if (st->my_win_max > 0 && w > st->my_win_max)
            w = st->my_win_max;
        if (st->peer.valid && st->peer.win_max > 0 && w > st->peer.win_max)
            w = st->peer.win_max;
        if (w > n)
            w = n;
        int ab = addr_bytes(st);
        st->btx.win = burst_win_air_cap(rung_idx, st->btx.frag_size + ab, w);
        diag(st, ST_EV_BURST_WIN, st->burst_window, st->btx.win, n,
             (int)stream_air_time(rung_idx, st->btx.frag_size + ab,
                                  st->btx.win), 0.0);
    }
    st->btx.window_left = st->btx.win;
    st->stats.last_burst_win = st->btx.win;
    st->btx.cursor = 0;
    st->btx.miss = 0;
    st->btx.tries = 0;
    /* every transfer starts streaming, unless the peer DECLARED it
     * cannot follow a stream (its record without CAP_STREAM) */
    st->btx.stream_ok = st->burst_stream && st->phy.build_burst != 0
                        && !(st->peer.valid
                             && !(st->peer.flags & CAP_STREAM));
    st->btx.streamed_n = 0;
    st->btx.stream_strikes = 0;
    memset(st->btx.acked, 0, sizeof(st->btx.acked));
    memset(st->btx.sent, 0, sizeof(st->btx.sent));
    return 1;
}

/* Hand the head of a queue to `dst`. Ownership of the slot MOVES, so
 * this no longer copies the payload at all. */
static void pop_msg(station_t *st, int qos, st_msg_t *dst)
{
    int pos = st->qhead[qos];
    pool_free(st, dst->slot);  /* dst is inactive here; releases a leak */
    dst->slot = st->qslot[qos][pos];
    dst->len = st->qlen[qos][pos];
    dst->off = 0;
    dst->qos = qos;
    dst->dst = st->qdst[qos][pos];
    dst->active = 1;
    st->qslot[qos][pos] = -1;
    st->qhead[qos] = (st->qhead[qos] + 1) % ST_MAX_MSGS;
    st->qcount[qos]--;
}

/* Air-time budget -> payload cap.  The budget has to be judged on the
 * WHOLE frame, not on the payload's own transmission time: at the low
 * rungs the fixed preamble+header (16.8 s at EXTREME) already exceeds
 * every QoS budget, so splitting a message cannot bring a frame under
 * budget -- it only pays that fixed cost once per fragment.  Measured
 * before this guard: a 22-byte message at rung 0 went out as six
 * 5-byte frames (6x16.8 s of preamble) instead of one 38 s frame,
 * ~4x the air time.  Where the fixed cost already blows the budget,
 * fragmenting buys nothing, so send the largest packet the format
 * allows; elsewhere the original rate-based cap is unchanged. */
static int payload_cap(const station_t *st, int rung_idx, double max_air_s)
{
    /* the source prefix rides in the same 27-byte packet */
    int ab = addr_bytes(st), v;
    if (estimate_air_time(rung_idx, 1 + ab) >= max_air_s)
        return 27 - ab;
    v = link_max_payload_bytes(rung_idx, max_air_s) - ab;
    return v < 1 ? 1 : v;
}

/* ---- streamed bursts ----
 * A whole window behind one preamble+header instead of one preamble per
 * fragment. Everything above the PHY is unchanged: the packets are the
 * same bytes a per-frame burst would send, with bit 7 of the sub-header's
 * index byte marking them as streamed.
 *
 * Deliberate restriction: a stream carries only FULL-SIZE fragments. The
 * receiver learns the message length from the last fragment's own length
 * (`brx.last_len`), and every block of a stream must be the same size for
 * one header to describe them, so the short final fragment always travels
 * as an ordinary frame. It costs one frame per transfer and keeps the
 * packet format byte-identical. */
static int burst_stream_ready(const station_t *st)
{
    return st->burst_stream && st->btx.active && st->btx.stream_ok
           && st->phy.build_burst
           && st->btx.window_left >= BURST_STREAM_MIN;
}

/* give up on streaming for the rest of this transfer */
static void burst_stream_off(station_t *st, int reason, double t)
{
    if (!st->btx.stream_ok)
        return;
    st->btx.stream_ok = 0;
    st->btx.streamed_n = 0;
    diag(st, ST_EV_BURST_SOFF, reason, 0, 0, 0, t);
}

void burst_stream_off_pub(station_t *st, int reason, double t)
{
    burst_stream_off(st, reason, t);
}

/* bits in one streamed packet: 20 reserved + payload + 16 CRC */
#define ST_STREAM_PKT_BITS (36 + 8 * (BURST_SUBHDR + 253))

/* File scope so a linker script can place it by name: at
 * BURST_STREAM_MAX 16 this is 33 kB, which the radio image parks in
 * D2 (a function-local static gets a compiler-numbered section that
 * cannot be matched portably -- the same lesson as g_bc_blocks). */
static uint8_t g_stream_blocks[BURST_STREAM_MAX * ST_STREAM_PKT_BITS];

/* Build and hand over one streamed window. Returns the sample count, or 0
 * to mean "not this time" -- every such exit leaves the burst state
 * untouched so the caller just sends the next fragment as its own frame. */
static int burst_send_stream(station_t *st, int rung_idx, int16_t *out,
                             int out_cap, double t)
{
    uint8_t *blocks = g_stream_blocks;
    uint8_t payload[BURST_SUBHDR + 253];
    int idxs[BURST_STREAM_MAX];
    lc_word_t lc;
    int fs = st->btx.frag_size;
    int ab = addr_bytes(st);
    int pkt_n = 36 + 8 * (ab + BURST_SUBHDR + fs);
    int count = 0, i, k, n;

    /* the EXT header's len is 8 bits of payload BYTES */
    if (ab + BURST_SUBHDR + fs > 255 || pkt_n > ST_STREAM_PKT_BITS)
        return 0;

    /* full-size fragments not yet acked and not yet sent in this window;
     * the short tail is excluded on purpose (see the note above) */
    for (i = 0; i < st->btx.n && count < BURST_STREAM_MAX
                && count < st->btx.window_left; i++) {
        int idx = (st->btx.cursor + i) % st->btx.n;
        if (st->btx.acked[idx >> 3] & (1 << (idx & 7)))
            continue;
        if (st->btx.sent[idx >> 3] & (1 << (idx & 7)))
            continue;
        if (idx == st->btx.n - 1 && st->btx.last_len != fs)
            continue;
        idxs[count++] = idx;
    }
    if (count < BURST_STREAM_MIN)
        return 0;
    /* same collapse hazard as the per-frame path: a stream of stale-
     * sized blocks at a collapsed rung is even longer than one frag.
     * Refusing here falls back to one frame, which the frag-path air
     * check then vets. */
    if (stream_air_time(rung_idx, fs + ab, count) > BURST_WIN_MAX_AIR_S)
        return 0;

    lc.seq = st->btx.id;
    lc.ack = st->last_rx_seq >= 0 ? st->last_rx_seq : 0;
    lc.req_rung = st_rx_request(st, t);
    lc.snr_db = ctl_filtered_snr(&st->ctl, t);
    lc.freq_corr_hz = 0.0;
    lc.flags = FLAG_BURST_DATA;
    for (k = 0; k < count; k++) {
        int idx = idxs[k];
        payload[0] = (uint8_t)(idx | BURST_SUB_STREAMED);
        /* the ack request rides on the last block AND on the first: a peer
         * that cannot follow the stream decodes only block 0, and without
         * this it would never reply at all -- the sender would learn of
         * the failure by timeout instead of by a bitmap that says
         * "1 of 8", which is the signal the fallback wants. A peer that
         * does follow the stream still sends exactly one ack, after every
         * block of the burst has been processed. */
        payload[1] = (uint8_t)((k == count - 1 || k == 0 ? 0x80 : 0)
                               | st->btx.n);
        payload[2] = (uint8_t)fs;
        {
            const uint8_t *src = msg_data(st, btx_msg(st));
            if (!src)
                return 0;            /* released under us: send nothing */
            memcpy(payload + BURST_SUBHDR, src + idx * fs, (size_t)fs);
        }
        n = st_data_encode(st, lc_pack(&lc), payload, BURST_SUBHDR + fs,
                           blocks + (size_t)k * pkt_n);
        if (n != pkt_n)
            return 0; /* size assumption broken: send frames instead */
    }

    n = st_build_burst(st, blocks, pkt_n, count, PKT_TYP_EXT_DATA, rung_idx,
                       BURST_STREAM_RESYNC, out, out_cap);
    if (n <= 0) {
        /* the PHY refused (too long for the buffer, bad rung, ...) --
         * one strike is enough here, the refusal is deterministic */
        burst_stream_off(st, ST_SOFF_BUILD, t);
        return 0;
    }

    for (k = 0; k < count; k++) {
        st->btx.sent[idxs[k] >> 3] |= (uint8_t)(1 << (idxs[k] & 7));
        /* report the ack_req bit that actually went out, not just
         * "is last": the receiver uses it as the end-of-burst signal, so
         * a diagnostic that disagrees with the wire is worse than none */
        diag(st, ST_EV_BURST_FRAG, idxs[k], k == count - 1 || k == 0,
             st->btx.window_left, 0, t);
    }
    st->btx.cursor = idxs[count - 1] + 1;
    st->btx.window_left = 0; /* the last block carried the ack request */
    st->btx.tries++;
    st->btx.streamed_n = count;
    diag_rung(st, rung_idx, t);
    diag(st, ST_EV_BURST_STREAM, count, n, BURST_STREAM_RESYNC, 0, t);
    diag(st, ST_EV_TX, rung_idx, PKT_TYP_EXT_DATA, lc.flags,
         BURST_SUBHDR + fs, t);
    st->stats.tx_frames++;
    st->stats.last_rung = rung_idx;
    st->last_tx_rung = rung_idx;
    st->reply_due = 0;
    st->expects_reply = 1;
    st->reply_rung_guess = ack_rung_cap(st_rx_request(st, t) - 2);
    if (st->reply_rung_guess < 0)
        st->reply_rung_guess = 0;
    st->reply_len_guess = (st->btx.n + 7) / 8 + ab;
    return n;
}

/* priority stream preempts bulk at fragment boundaries */
static st_frag_t *take_fragment(station_t *st, int rung_idx)
{
    st_msg_t *src;
    int cap, chunk_len, q;

    if (st->pending.active)
        return &st->pending;
    /* a burst carrying the interactive message owns cur_prio: nothing
     * goes on the legacy path until it ends -- queued control and
     * interactive messages wait behind it, bulk always did */
    if (st->btx.active && st->btx.prio)
        return 0;
    if (!st->cur_prio.active)
        for (q = QOS_CONTROL; q <= QOS_INTERACTIVE; q++)
            if (q_ready(st, q)) {
                pop_msg(st, q, &st->cur_prio);
                break;
            }
    if (!st->cur_prio.active && !st->cur_bulk.active
        && q_ready(st, QOS_BULK))
        pop_msg(st, QOS_BULK, &st->cur_bulk);

    src = st->cur_prio.active ? &st->cur_prio
                              : (st->cur_bulk.active ? &st->cur_bulk : 0);
    if (!src)
        return 0;

    cap = payload_cap(st, rung_idx, QOS_MAX_AIR_S[src->qos]);
    chunk_len = src->len - src->off;
    if (chunk_len > cap)
        chunk_len = cap;
    st->seq = (st->seq + 1) & 3;
    memcpy(st->pending.chunk, msg_data(st, src) + src->off,
           (size_t)chunk_len);
    st->pending.chunk_len = chunk_len;
    st->pending.last = src->off + chunk_len >= src->len;
    st->pending.qos = src->qos;
    st->pending.seq = st->seq;
    st->pending.stream = src == &st->cur_prio;
    st->pending.first_try = 1;
    st->pending.tries = 0;
    st->pending.active = 1;
    return &st->pending;
}

/* ---- retransmission limit (ST_MAX_TRIES) ---- */

/* Tries allowed per frame right now; 0 = unlimited. */
static int tries_limit(const station_t *st)
{
    /* addressed, "unlimited" is not offered: one dead peer would hold
     * the station -- and so every other peer -- forever */
    int mt = st->max_tries <= 0 && addr_on(st) ? ST_MAX_TRIES : st->max_tries;
    if (mt <= 0)
        return 0;
    if (st->peer_lost && mt > ST_LOST_TRIES)
        return ST_LOST_TRIES;
    return mt;
}

/* Could the peer be holding PART of a message of ours? True while a
 * multi-fragment message is in flight on the stop-and-wait path: some
 * of it acknowledged, or its current fragment not the last. A CAPS
 * frame must not go out then (see the sequence-skip note in
 * station.h). */
static int legacy_partial(const station_t *st)
{
    const st_frag_t *p = &st->pending;
    if (st->cur_prio.active
        && (st->cur_prio.off > 0 || (p->active && p->stream && !p->last)))
        return 1;
    if (st->cur_bulk.active && !(st->btx.active && !st->btx.prio)
        && (st->cur_bulk.off > 0 || (p->active && !p->stream && !p->last)))
        return 1;
    return 0;
}

/* bytes of the burst's message the peer's bitmaps hold */
static int burst_acked_bytes(const station_t *st)
{
    int i, na = 0;
    for (i = 0; i < st->btx.n; i++)
        if (st->btx.acked[i >> 3] & (1 << (i & 7)))
            na += i == st->btx.n - 1 ? st->btx.last_len : st->btx.frag_size;
    return na;
}

void station_tx_progress(const station_t *st, int *done, int *len)
{
    *done = *len = 0;
    if (!st->cur_bulk.active)
        return;
    *len = st->cur_bulk.len;
    /* a burst covers the whole message from byte 0 (it resends a
     * legacy-started one), so its bitmap is the whole answer; the
     * legacy path advances `off` only when a fragment is ACKED */
    *done = st->btx.active && !st->btx.prio ? burst_acked_bytes(st)
                                            : st->cur_bulk.off;
}

void station_rx_progress(const station_t *st, int *done, int *len)
{
    int i, have = 0;
    *done = *len = 0;
    if (st->brx.active && !st->brx.done) {
        for (i = 0; i < st->brx.n; i++)
            if (st->brx.have[i >> 3] & (1 << (i & 7)))
                have += i == st->brx.n - 1 ? st->brx.last_len
                                           : st->brx.frag_size;
        *done = have;
        *len = st->brx.last_len > 0
               ? (st->brx.n - 1) * st->brx.frag_size + st->brx.last_len
               : st->brx.n * st->brx.frag_size;
        return;
    }
    *done = st->assembly_len[0];   /* the legacy bulk stream */
}

/* Drop message m: its frame has been sent the allowed number of times
 * without an answer. */
static void give_up(station_t *st, st_msg_t *m, int tries, double t)
{
    int acked = m->off;

    if (st->btx.active && m == btx_msg(st)) {
        acked = burst_acked_bytes(st);
        /* the peer may hold part of it under this id */
        st->btx_poison |= 1 << st->btx.id;
        burst_disengage(st);
    } else {
        st->pending.active = 0;
        seq_jump(st);  /* the peer discards what it has of m */
    }
    diag(st, ST_EV_GIVEUP, m->qos, m->len, tries, acked, t);
    st->stats.dropped++;
    st->stats.msgs_dropped[m->qos]++;
    st->peer_lost = 1;
    msg_release(st, m);
}

/* Give up whatever has used its tries. 1 = a message was dropped. */
static int enforce_limit(station_t *st, double t)
{
    int lim = tries_limit(st);
    if (lim <= 0)
        return 0;
    if (st->pending.active && st->pending.tries >= lim) {
        give_up(st, st->pending.stream ? &st->cur_prio : &st->cur_bulk,
                st->pending.tries, t);
        return 1;
    }
    if (st->btx.active && st->btx.tries >= lim) {
        give_up(st, btx_msg(st), st->btx.tries, t);
        return 1;
    }
    return 0;
}

/* Extra wait before retrying an unanswered link (ST_HOLD_MAX_X). */
static double hold_off(const station_t *st)
{
    double x;
    if (st->streak < 2)
        return 0.0;
    x = st->streak == 2 ? 1.0 : st->streak == 3 ? 2.0 : ST_HOLD_MAX_X;
    return x * st->last_air_s;
}

static int poll_tx(station_t *st, double t, int channel_busy,
                   int16_t *out, int out_cap);

int station_poll_tx(station_t *st, double t, int channel_busy,
                    int16_t *out, int out_cap)
{
    int n;
    /* busy time while a reply is awaited (ST_BUSY_FORGIVE_S) */
    if (addr_on(st) && st->polled && channel_busy && st->await_until >= 0.0
        && t > st->last_poll_t)
        st->busy_wait_s += t - st->last_poll_t;
    st->last_poll_t = t;
    st->polled = 1;
    n = poll_tx(st, t, channel_busy, out, out_cap);
    if (n > 0)
        st->last_air_s = (double)n / 12000.0;   /* for hold_off() */
    return n;
}

static int poll_tx(station_t *st, double t, int channel_busy,
                   int16_t *out, int out_cap)
{
    lc_word_t lc;
    static uint8_t pkt_bits[2600]; /* EXT frames: up to 2076 bits */
    uint8_t payload[256];
    int payload_len, pkt_n, rung_idx, qos, flags, seq, expects_reply, n;
    int owes_ack;
    st_frag_t *frag;
    double freq_req = 0.0;

    if (channel_busy)
        return 0; /* carrier sense; keeps a pending timeout alive */
    if (t < st->not_before)
        return 0;
    if (st->await_until >= 0.0) {
        if (t < st->await_until)
            return 0;
        st->await_until = -1.0; /* timeout on an idle channel -> loss */
        st->stats.timeouts++;
        st->rto_backoff = st->rto_backoff < 1.0
                              ? 2.0 : st->rto_backoff * 2.0;
        if (st->rto_backoff > RTO_MAX_BACKOFF)
            st->rto_backoff = RTO_MAX_BACKOFF;
        st->rto_ambiguous = 1; /* Karn: whatever answers next is ambiguous */
        st->rto_pending = 0;
        if (st->caps_inflight) {
            /* a record probe nobody answered. Every station answers
             * one, so the silence is the channel's -- charged below like
             * any other frame's -- and it counts toward CAPS_TRIES;
             * unless other stations held the channel (the busy rule):
             * then the peer could not have answered, and a stranger busy
             * with a third station must not end up `unanswered` for
             * CAPS_RETRY_S, its capabilities and callsign with it */
            st->caps_inflight = 0;
            st->caps_next_t = t + 2.0;
            if (!(addr_on(st)
                  && st->busy_wait_s > st->rto_air_est + ST_BUSY_FORGIVE_S))
                st->caps_tries++;
        }
        if (addr_on(st)
            && st->busy_wait_s > st->rto_air_est + ST_BUSY_FORGIVE_S) {
            /* other stations held the channel while we waited: the peer
             * could not have answered, so this says nothing about the
             * link -- charging it would walk the ladder to EXTREME on
             * third-party traffic, and EXTREME retries would then hold
             * the channel for everyone */
            diag(st, ST_EV_TIMEOUT, st->ctl.consecutive_losses,
                 st->last_tx_rung, 2, 0, t);
        } else if (st->btx.active && st->btx.miss == 0) {
            /* a burst ack window's FIRST miss is forgiven: the bitmap ack
             * is routinely a little late (peer decodes the long frame,
             * waits for carrier release, replies at ITS control rung),
             * and penalizing the controller for that poisons rung
             * offsets and walks consecutive_losses toward the >=4 hard
             * rung-0 -- the observed "rung 0 right after sendfile". The
             * probe still goes out; only a repeated miss counts as a
             * real loss. */
            st->btx.miss = 1;
            st->streak++;
            diag(st, ST_EV_TIMEOUT, st->ctl.consecutive_losses,
                 st->last_tx_rung, 1, 0, t);
        } else {
            if (st->btx.active)
                st->btx.miss++;
            st->streak++;
            ctl_on_timeout(&st->ctl);
            diag(st, ST_EV_TIMEOUT, st->ctl.consecutive_losses,
                 st->last_tx_rung, 0, 0, t);
            if (st->last_tx_rung >= 0)
                ctl_note_outcome(&st->ctl, st->last_tx_rung, 0);
        }
        /* collision backoff, plus the air-time hold-off once the link
         * has stayed silent (ST_HOLD_MAX_X) */
        st->not_before = t + rng_uniform(st, st->backoff_lo, st->backoff_hi)
                         + hold_off(st);
        if (st->pending.active)
            st->pending.first_try = 0;
        /* the last allowed try went unanswered: drop now rather than
         * after the hold-off, so the host hears of it at once */
        if (enforce_limit(st, t))
            return 0;
        if (st->btx.active) {
            /* A streamed window that timed out counts toward abandoning
             * streaming for this transfer -- including the forgiven
             * first timeout, because forgiveness is about not poisoning
             * the rate controller, not about discarding the evidence.
             * (Clearing streamed_n on the forgiven miss would hide the
             * second strike, since by then the window is long gone.)
             *
             * MEASURED, do not "improve" this into a gentler response:
             * halving the window on each timeout instead of striking out
             * makes a fading channel dramatically worse -- 196
             * transmissions and 72 timeouts against 134 and 9 for the
             * strike-out path, because the window collapses to 1 and
             * never recovers while streaming keeps being attempted. When
             * a fade is what is breaking the burst, the right answer is
             * to stop streaming, not to stream less. */
            if (st->btx.streamed_n > 0) {
                if (++st->btx.stream_strikes >= BURST_STREAM_STRIKES)
                    burst_stream_off(st, ST_SOFF_TIMEOUT, t);
                st->btx.streamed_n = 0;
            }
            st->btx.window_left = 1; /* probe: one frame, ack requested */
            memset(st->btx.sent, 0, sizeof(st->btx.sent));
            diag(st, ST_EV_BURST_PROBE, st->btx.id, 0, 0, 0, t);
        }
        return 0;
    }

    owes_ack = (st->last_rx_seq >= 0 && st->reply_due) || st->brx.ack_due;
    /* addressed: nothing for the active peer -> serve the next one */
    if (addr_on(st) && !owes_ack && !has_traffic_active(st)
        && !st->caps_kick && !st->caps_reply_due) {
        int dst = next_dst(st);
        if (dst && dst != st->peer_id) {
            if (!st_try_switch(st, dst, t)) {
                if (st_quiet(st) && peer_find(st, dst) < 0) {
                    /* quiet, yet no table room for it: unreachable */
                    int q;
                    for (q = 0; q < 3; q++)
                        if (st->qcount[q]
                            && st->qdst[q][st->qhead[q]] == dst) {
                            drop_head(st, q, t);
                            break;
                        }
                    st->stats.rx_refused++;
                }
                return 0;
            }
            owes_ack = (st->last_rx_seq >= 0 && st->reply_due)
                       || st->brx.ack_due;
        }
    }
    {
        /* a kicked or owed capability exchange is a reason to transmit
         * even with every queue empty -- the kick path carried no
         * traffic and this early-out silently swallowed it: a held
         * broadcast probed for 180 s with tx_frames 0 */
        if (!owes_ack && !has_traffic_active(st)
            && !st->caps_kick && !st->caps_reply_due)
            return 0;
    }

    /* burst acknowledgment duty (bitmap of received fragments) */
    if (st->brx.ack_due) {
        int nb = (st->brx.n + 7) / 8;
        memcpy(payload, st->brx.have, (size_t)nb);
        lc.seq = st->seq;
        lc.ack = st->brx.id;
        lc.req_rung = st_rx_request(st, t);
        lc.snr_db = ctl_filtered_snr(&st->ctl, t);
        lc.freq_corr_hz = 0.0;
        lc.flags = FLAG_BURST_ACK;
        pkt_n = st_data_encode(st, lc_pack(&lc), payload, nb, pkt_bits);
        rung_idx = st_ack_rung(st, t);
        n = st_build(st, pkt_bits, pkt_n, PKT_TYP_DATA, rung_idx, out,
                     out_cap);
        if (n <= 0)
            return 0;
        st->brx.ack_due = 0;
        diag_rung(st, rung_idx, t);
        diag(st, ST_EV_BURST_ACKTX, st->brx.id, nb, 0, 0, t);
        diag(st, ST_EV_TX, rung_idx, PKT_TYP_DATA, lc.flags, nb, t);
        st->stats.tx_frames++;
        st->stats.last_rung = rung_idx;
        st->last_tx_rung = rung_idx;
        st->reply_due = 0;
        st->expects_reply = 0;
        return n;
    }

    /* capability handshake: leg 2 when owed, leg 1 when bulk is waiting
     * and the peer is a stranger. Control rung: it must get through.
     * Never in the middle of a multi-fragment message: the frame takes
     * a sequence number, and a lost one would read at the peer as the
     * give-up jump (station.h) and discard what it has of the message.
     * A reply owed meanwhile waits for the message's last fragment. */
    if (!st->caps_disabled && !legacy_partial(st)
        && (st->caps_reply_due || caps_probe_wanted(st, t))) {
        int reply = st->caps_reply_due;
        int clen = caps_encode(st, reply, payload);
        st->seq = (st->seq + 1) & 3;
        lc.seq = st->seq;
        lc.ack = st->last_rx_seq >= 0 ? st->last_rx_seq : 0;
        lc.req_rung = st_rx_request(st, t);
        lc.snr_db = ctl_filtered_snr(&st->ctl, t);
        lc.freq_corr_hz = 0.0;
        lc.flags = FLAG_CAPS;
        pkt_n = st_data_encode(st, lc_pack(&lc), payload, clen,
                               pkt_bits);
        rung_idx = st_ack_rung(st, t);
        n = st_build(st, pkt_bits, pkt_n, PKT_TYP_DATA, rung_idx, out,
                     out_cap);
        if (n <= 0)
            return 0;
        st->caps_reply_due = 0;
        st->caps_kick = 0;
        st->caps_sent = 1;
        st->caps_inflight = 1;
        st->caps_seq = lc.seq;
        if (!reply)
            st->caps_next_t = t + 2.0;
        diag_rung(st, rung_idx, t);
        diag(st, ST_EV_CAPS, reply ? 1 : 0, payload[1] & ~CAP_ACK,
             ST_MSG_MAX, BURST_STREAM_MAX, t);
        diag(st, ST_EV_TX, rung_idx, PKT_TYP_DATA, lc.flags, clen, t);
        st->stats.tx_frames++;
        st->stats.last_rung = rung_idx;
        st->last_tx_rung = rung_idx;
        st->reply_due = 0;
        st->expects_reply = 1;
        st->reply_rung_guess = ack_rung_cap(st_rx_request(st, t));
        /* the peer's record may carry its identity: budget for it --
         * a reply shorter than budgeted only answers early */
        st->reply_len_guess = CAPS_ID_LEN + addr_bytes(st);
        return n;
    }

    /* A kick that no probe will honour must not keep the transmitter
     * running. caps_probe_wanted() returns 0 on its FIRST line for a
     * peer we already know, and a kick -- set by the broadcast
     * hold-and-probe while that peer was still a stranger -- is then
     * moot. It used to survive, pass the early-out above, fall through
     * to the message path and emit a no-data frame every air time
     * forever: measured on the stand at 117 frames in 108 s with
     * nothing attached, the peer decoding every one and correctly
     * answering none. (A kick deferred by a message in flight is
     * not moot: that message is traffic, so nothing idles, and the
     * kick fires once its last fragment is acknowledged.) */
    if (!legacy_partial(st))
        st->caps_kick = 0;

    /* frames that have used their tries are dropped, not sent again */
    if (enforce_limit(st, t))
        return 0;

    /* A window is out (window_left 0) and no reply timer runs: a peer
     * frame that was NOT its bitmap cleared the timer, as any decoded
     * frame does. A peer that heard the ack request sends the bitmap
     * before anything else (brx.ack_due is its first transmit duty), so
     * this one did not -- and the timeout probe that was to recover the
     * window can no longer fire. Without this the transfer waited for a
     * bitmap that never came, for ever, holding cur_bulk and every bulk
     * message behind it (radio stand, 2026-11-29: three file parts held
     * 40 min, never resent, never dropped). Probe now: one fragment
     * with the ack request, counted as a try, so the retransmission
     * limit still bounds a peer that talks but never answers. Not
     * charged to the ladder: it says nothing about the channel. Control
     * and interactive traffic go first, as they do past an engaged
     * burst anyway (below); the probe follows them. */
    if (st->btx.active && st->btx.window_left == 0
        && st->await_until < 0.0 && !prio_ahead(st)) {
        st->btx.window_left = 1;
        memset(st->btx.sent, 0, sizeof(st->btx.sent));
        diag(st, ST_EV_BURST_PROBE, st->btx.id, 1, 0, 0, t);
    }

    /* burst transmit: up to window_left back-to-back fragments, the last
     * one carrying the ack request */
    rung_idx = st_tx_rung(st, t, QOS_BULK);
    if (!st->btx.active && burst_try_engage(st, rung_idx))
        diag(st, ST_EV_BURST_ENGAGE, st->btx.n, st->btx.frag_size,
             st->btx.id, 0, t);
    if (burst_stream_ready(st)) {
        n = burst_send_stream(st, rung_idx, out, out_cap, t);
        if (n > 0)
            return n; /* 0 = not this time; fall through to one frame */
    }
    if (st->btx.active && st->btx.window_left > 0) {
        int idx = burst_next_candidate(st, st->btx.cursor);
        int flen, ack_req;
        if (idx < 0) { /* window exhausted; wait for the ack */
            st->btx.window_left = 0;
        } else if (estimate_air_time(rung_idx, addr_bytes(st) + BURST_SUBHDR
                       + (idx == st->btx.n - 1 ? st->btx.last_len
                                               : st->btx.frag_size))
                   > BURST_FRAG_MAX_AIR_S) {
            /* The rung has collapsed under a transfer engaged higher up,
             * and this fragment's air time now violates the carrier-
             * sense constants (see BURST_FRAG_MAX_AIR_S). Disengage:
             * cur_bulk stays active, so the legacy stop-and-wait path
             * below -- whose payloads ARE air-time capped -- carries the
             * message until the ladder recovers, and burst re-engages
             * with frag_size sized for the rung the link actually has.
             * This transfer's ack bitmap is forfeit; a rung collapse is
             * rare and correctness on the air beats resend savings. */
            diag(st, ST_EV_BURST_REFRAG, st->btx.frag_size, rung_idx,
                 st->btx.n, 0, t);
            st->btx_poison |= 1 << st->btx.id;   /* peer may hold part */
            burst_disengage(st);
        } else {
            flen = idx == st->btx.n - 1 ? st->btx.last_len
                                        : st->btx.frag_size;
            ack_req = st->btx.window_left == 1
                      || burst_candidates_left(st) == 1;
            payload[0] = (uint8_t)idx;
            payload[1] = (uint8_t)((ack_req ? 0x80 : 0) | st->btx.n);
            payload[2] = (uint8_t)st->btx.frag_size;
            {
                const uint8_t *src = msg_data(st, btx_msg(st));
                if (!src) {          /* released under us */
                    burst_disengage(st);
                    return 0;
                }
                memcpy(payload + BURST_SUBHDR,
                       src + idx * st->btx.frag_size, (size_t)flen);
            }
            lc.seq = st->btx.id;
            lc.ack = st->last_rx_seq >= 0 ? st->last_rx_seq : 0;
            lc.req_rung = st_rx_request(st, t);
            lc.snr_db = ctl_filtered_snr(&st->ctl, t);
            lc.freq_corr_hz = 0.0;
            lc.flags = FLAG_BURST_DATA;
            pkt_n = st_data_encode(st, lc_pack(&lc), payload,
                                   BURST_SUBHDR + flen, pkt_bits);
            n = st_build(st, pkt_bits, pkt_n, PKT_TYP_EXT_DATA, rung_idx,
                         out, out_cap);
            if (n <= 0)
                return 0;
            diag_rung(st, rung_idx, t);
            diag(st, ST_EV_BURST_FRAG, idx, ack_req, st->btx.window_left,
                 0, t);
            diag(st, ST_EV_TX, rung_idx, PKT_TYP_EXT_DATA, lc.flags,
                 BURST_SUBHDR + flen, t);
            st->btx.cursor = idx + 1;
            st->btx.sent[idx >> 3] |= (uint8_t)(1 << (idx & 7));
            st->btx.window_left--;
            if (ack_req) {
                st->btx.window_left = 0;
                st->btx.tries++;     /* one more unanswered ask */
            }
            st->stats.tx_frames++;
            st->stats.last_rung = rung_idx;
            st->last_tx_rung = rung_idx;
            st->reply_due = 0;
            st->expects_reply = ack_req;
            /* the bitmap ack comes at the PEER's control rung, which can
             * sit below what we request -- budget two rungs conservative
             * and for the actual bitmap size, not a 1-byte frame */
            st->reply_rung_guess = ack_rung_cap(st_rx_request(st, t) - 2);
            if (st->reply_rung_guess < 0)
                st->reply_rung_guess = 0;
            st->reply_len_guess = (st->btx.n + 7) / 8 + addr_bytes(st);
            return n;
        }
    }

    /* While a burst is engaged it OWNS cur_bulk. Falling through to the
     * legacy path re-sent the same message from the start, into the same
     * reassembly buffer the burst was filling -- and if that path
     * completed the message, nothing cleared btx.active and the station
     * reported traffic forever. Reachable whenever window_left has hit 0
     * (the ack-requesting fragment is out) and any decoded frame clears
     * await_until. Control and interactive traffic may still go; an owed
     * ack may still go; the bulk message may not -- it waits for its
     * bitmap, its timeout probe, or (the timer cleared by a frame that
     * was not the bitmap) the unanswered-window probe above. */
    if (st->btx.active && !owes_ack && !prio_ahead(st))
        return 0;

    if (st->pending.active)
        qos = st->pending.qos;
    else if (q_ready(st, 0))
        qos = QOS_CONTROL;
    else if (q_ready(st, 1))
        qos = QOS_INTERACTIVE;
    else if (q_ready(st, 2))
        qos = QOS_BULK;
    else
        qos = QOS_CONTROL;
    rung_idx = st_tx_rung(st, t,
                          has_traffic_active(st) ? qos : QOS_CONTROL);

    frag = take_fragment(st, rung_idx);
    if (frag) {
        if (!frag->first_try)
            st->stats.retransmissions++;
        if (frag->chunk_len > 0) {
            memcpy(payload, frag->chunk, (size_t)frag->chunk_len);
            payload_len = frag->chunk_len;
        } else {
            payload[0] = 0;
            payload_len = 1;
        }
        flags = (frag->last ? FLAG_LAST_FRAGMENT : 0)
                | (frag->stream ? FLAG_PRIO_STREAM : 0);
        seq = frag->seq;
        expects_reply = 1;
    } else {
        /* No fragment, and nothing owed: a no-data frame here would
         * acknowledge something already acknowledged. Silence is the
         * right output, and this is the backstop for any future flag
         * that gets us past the early-out with nothing to send. */
        if (!owes_ack)
            return 0;
        /* the dummy byte of a no-data frame: addressed, the source byte
         * takes its place, so an ack costs nothing more */
        payload[0] = 0;
        payload_len = addr_on(st) ? 0 : 1;
        flags = FLAG_NO_DATA;
        seq = st->seq;
        expects_reply = 0;
        rung_idx = ack_rung_cap(rung_idx);
    }

    /* addressed, only the ANCHOR asks for frequency corrections: two
     * non-anchors netting against each other walk off together */
    if (st->freq_trim_cb && st->has_cfo && (!addr_on(st) || st->afc_anchor)
        && (st->last_cfo_hz > AFC_DEADBAND_HZ
            || st->last_cfo_hz < -AFC_DEADBAND_HZ)) {
        freq_req = -st->last_cfo_hz;
        if (freq_req > FREQ_MAX_HZ)
            freq_req = FREQ_MAX_HZ;
        if (freq_req < -FREQ_MAX_HZ)
            freq_req = -FREQ_MAX_HZ;
    }

    lc.seq = seq;
    lc.ack = st->last_rx_seq >= 0 ? st->last_rx_seq : 0;
    lc.req_rung = st_rx_request(st, t);
    lc.snr_db = ctl_filtered_snr(&st->ctl, t);
    lc.freq_corr_hz = freq_req;
    lc.flags = flags;

    pkt_n = st_data_encode(st, lc_pack(&lc), payload, payload_len, pkt_bits);
    n = st_build(st, pkt_bits, pkt_n, PKT_TYP_DATA, rung_idx, out, out_cap);
    if (n <= 0)
        return 0;

    diag_rung(st, rung_idx, t);
    diag(st, ST_EV_TX, rung_idx, PKT_TYP_DATA, lc.flags, payload_len, t);
    if (frag)
        frag->tries++;
    st->stats.tx_frames++;
    st->stats.last_rung = rung_idx;
    st->last_tx_rung = rung_idx;
    st->reply_due = 0;
    st->expects_reply = expects_reply;
    /* a 1-byte reply is an ack, which the peer caps (a peer without the
     * cap answers faster, so the budget stays conservative) */
    st->reply_rung_guess = ack_rung_cap(st_rx_request(st, t));
    st->reply_len_guess = 1;
    return n;
}

void station_on_tx_end(station_t *st, double t)
{
    st->tx_end_t = t;
    st->busy_wait_s = 0.0;
    if (addr_on(st) && st->ai >= 0) {
        st->peers[st->ai].sent_t = t;
        st->peers[st->ai].touch_t = t;
        st->peers[st->ai].n_tx++;
    }
    if (st->expects_reply) {
        double slack;
        st->rto_mode = rto_mode_of(st);
        slack = rto_slack(st, st->rto_mode);
        /* A reply that follows a STREAMED window is answered only after
         * the peer's end-of-stream commit -- measured at up to ~2.5 s
         * in one rxs_push on the boards -- plus its carrier-sense
         * release. That overhead is bimodal (~70 ms after short frames,
         * seconds after a full window), and RFC-6298 smoothing tracks
         * the common case: on the 68 kB stand run the learned budget
         * fell to 1.2 s and 13 of 34 windows timed out on acks that
         * arrived ~5 s later, each costing a forgiven miss and a probe.
         * The stall is physics, not latency to learn, so it gets a
         * fixed allowance instead of poisoning the estimator. */
        if (st->btx.active && st->btx.streamed_n > 0)
            slack += RTO_STREAM_COMMIT_S;
        st->rto_air_est = estimate_air_time(st->reply_rung_guess,
                                            st->reply_len_guess > 0
                                                ? st->reply_len_guess : 1);
        st->await_until = t + st->rto_air_est + slack;
        st->rto_pending = 1;
        diag(st, ST_EV_RTO, (int)(st->rto_srtt[st->rto_mode] * 1000.0),
             (int)(st->rto_rttvar[st->rto_mode] * 1000.0),
             (int)((st->rto_air_est + slack) * 1000.0),
             (int)(st->rto_air_est * 1000.0), t);
    } else {
        st->await_until = -1.0;
        st->rto_pending = 0;
    }
    st->not_before = t + st->turnaround / 2.0;
}

/* Does a decoded packet say "more blocks follow me in this recording"?
 * Only the streamed-fragment marker does, and only on a burst fragment. */
int station_frame_streamed(const station_t *st, const uint8_t *bits,
                           int nbits, int *ack_req)
{
    lc_word_t lc;
    uint32_t reserved = 0;
    int i, v = 0, off = 20 + 8 * addr_bytes(st);

    if ((nbits - 36) / 8 < addr_bytes(st) + BURST_SUBHDR)
        return 0;
    for (i = 0; i < 20; i++)
        reserved = (reserved << 1) | (bits[i] & 1);
    lc_unpack(reserved, &lc);
    if (lc.flags != FLAG_BURST_DATA)
        return 0;
    for (i = 0; i < 8; i++)
        v = (v << 1) | (bits[off + i] & 1);
    if (ack_req)                      /* sub-header byte 1, bit 7 */
        *ack_req = bits[off + 8] & 1;
    return (v & BURST_SUB_STREAMED) != 0;
}

/* Decode a streamed burst: re-run the recording through the PHY's burst
 * receiver and feed every block that passed CRC to the ordinary fragment
 * path. Block 0 is demodulated twice (once to discover the marker) --
 * cheap next to the burst itself, and it keeps the single-frame path,
 * which every other frame type uses, completely untouched. */
static int station_rx_stream(station_t *st, const int16_t *samples, int n,
                             double t)
{
    static uint8_t blocks[BURST_STREAM_MAX * 2600];
    static int ok[BURST_STREAM_MAX];
    int pkt_n = 0, k, got, nok, done = 0;
    double snr_db = -30.0, cfo_hz = 0.0;

    got = st->phy.receive_burst(st->phy.ctx, samples, n, BURST_STREAM_MAX,
                                BURST_STREAM_RESYNC, blocks, &pkt_n, ok,
                                &snr_db, &cfo_hz);
    if (got <= 0 || pkt_n <= 0)
        return -1; /* no lock: let the caller use the single-frame result */
    if (got > BURST_STREAM_MAX)
        got = BURST_STREAM_MAX;

    nok = 0;
    for (k = 0; k < got; k++)
        nok += ok[k] ? 1 : 0;
    if (nok == 0)
        return -1; /* nothing survived: keep the single-frame decode */

    diag(st, ST_EV_BURST_SRX, nok, got, 0, 0, t);
    for (k = 0; k < got; k++) {
        if (!ok[k])
            continue; /* one bad block costs only itself */
        if (station_on_decoded(st, blocks + (size_t)k * 2600, pkt_n, snr_db,
                               cfo_hz, 0, t))
            done = 1;
    }
    return done;
}

int station_rx_frame(station_t *st, const int16_t *samples, int n, double t)
{
    static uint8_t pkt_bits[2600];
    int pkt_n = 0, harq_combined = 0;
    double snr_db = -30.0, cfo_hz = 0.0;

    if (st->phy.receive(st->phy.ctx, samples, n, pkt_bits, &pkt_n, &snr_db,
                        &cfo_hz, &harq_combined,
                        st->harq_llrs_n ? st->harq_llrs : 0, st->harq_llrs_n,
                        st->harq_llrs, &st->harq_llrs_n) != 0)
        return 0; /* failed decode: fresh LLRs (if any) kept for HARQ */

    /* a streamed burst carries more blocks after this one; without a
     * burst receiver we simply keep the first block, and the sender's
     * bitmap ack will tell it to stop streaming */
    if (st->phy.receive_burst
        && station_frame_streamed(st, pkt_bits, pkt_n, 0)) {
        int r = station_rx_stream(st, samples, n, t);
        if (r >= 0)
            return r;
    }

    return station_on_decoded(st, pkt_bits, pkt_n, snr_db, cfo_hz,
                              harq_combined, t);
}

/* A new data or CAPS frame from the peer carries last_rx_seq + 1 unless
 * the peer gave up on a message (station.h, the sequence skip): then
 * whatever we hold of its messages belongs to one it will never finish,
 * and the next fragment would be appended to it. */
static void rx_seq_check(station_t *st, int seq, double t)
{
    int had;
    if (st->last_rx_seq < 0 || seq == st->last_rx_seq
        || seq == ((st->last_rx_seq + 1) & 3))
        return;
    had = st->assembly_len[0] + st->assembly_len[1];
    if (had > 0) {
        st->assembly_len[0] = 0;
        st->assembly_len[1] = 0;
        st->stats.rx_discards++;
        diag(st, ST_EV_RX_DISCARD, st->last_rx_seq, seq, had, 0, t);
    }
}

static int on_decoded(station_t *st, const uint8_t *pkt_bits, int pkt_n,
                      double snr_db, double cfo_hz, int harq_combined,
                      double t);

/* Addressed: the frame's header already named us (packets.c), and its
 * first payload byte names the sender. A frame from the active peer, or
 * from anyone while the station is quiet, goes on -- minus that byte, so
 * everything below reads the layout it always did. A frame from another
 * station mid-conversation is dropped before it touches any state; its
 * sender times out and tries again. */
int station_on_decoded(station_t *st, const uint8_t *pkt_bits, int pkt_n,
                       double snr_db, double cfo_hz, int harq_combined,
                       double t)
{
    /* on the stack, not static: the radio image's AXI .bss had 2.3 kB
     * to spare and this is 2.6 kB; the main-loop stack (DTCM) has ~56 */
    uint8_t strip[2600];
    st_link_t *m;
    int src;

    if (!addr_on(st))
        return on_decoded(st, pkt_bits, pkt_n, snr_db, cfo_hz,
                          harq_combined, t);
    src = station_frame_src(st, pkt_bits, pkt_n);
    if (!valid_id(src) || src == st->my_id || pkt_n > (int)sizeof(strip)) {
        st->stats.rx_refused++;
        return 0;
    }
    if (src != st->peer_id || st->ai < 0) {
        if (!st_try_switch(st, src, t)) {
            if (st_quiet(st))
                st->stats.rx_refused++;     /* no table room */
            else
                st->stats.rx_busy_drops++;
            return 0;
        }
    }
    m = &st->peers[st->ai];
    if (m->heard_t >= 0.0 && t - m->heard_t > ST_PEER_FORGET_S) {
        /* it may have forgotten us and started its sequence over: a
         * stale last_rx_seq would take its first frame for a duplicate */
        st->last_rx_seq = -1;
        m->rx_poison = 0;
    }
    m->heard_t = t;
    m->touch_t = t;
    m->last_snr = snr_db;
    m->n_rx++;
    memcpy(strip, pkt_bits, 20);
    memcpy(strip + 20, pkt_bits + 28, (size_t)(pkt_n - 28));
    return on_decoded(st, strip, pkt_n - 8, snr_db, cfo_hz, harq_combined,
                      t);
}

static int on_decoded(station_t *st, const uint8_t *pkt_bits, int pkt_n,
                      double snr_db, double cfo_hz, int harq_combined,
                      double t)
{
    int done = 0;
    lc_word_t lc;
    uint32_t reserved;
    int i, payload_len;

    if (harq_combined)
        st->stats.harq_combines++;
    st->harq_llrs_n = 0;
    st->peer_lost = 0;           /* whatever it says, the peer is there */

    reserved = 0;
    for (i = 0; i < 20; i++)
        reserved = (reserved << 1) | (pkt_bits[i] & 1);
    lc_unpack(reserved, &lc);
    payload_len = (pkt_n - 36) / 8;

    st->stats.rx_frames++;
    ctl_on_rx_frame(&st->ctl, snr_db, &lc, t);
    diag(st, ST_EV_RX, lc.flags, lc.seq, lc.ack, (int)(snr_db * 10.0), t);
    /* round-trip observation: everything beyond the reply's computed air
     * time is the overhead we are trying to learn. Karn's rule -- an
     * exchange that involved a retransmission cannot be attributed to a
     * particular transmission, so it updates nothing (and leaves the
     * backoff in place until a clean exchange clears it). */
    if (st->rto_pending) {
        if (!st->rto_ambiguous && !(st->btx.active && st->btx.streamed_n > 0))
            rto_sample(st, (t - st->tx_end_t) - st->rto_air_est);
        else if (!st->rto_ambiguous)
            /* A streamed window's timing is not a usable sample, but the
             * exchange was still CLEAN -- and rto_sample was the only
             * place that reset the backoff, so a single timed-out window
             * ratcheted it to the 8x ceiling and left it there for the
             * rest of the transfer, costing ~30 s of dead air per lost
             * ack instead of ~2. */
            st->rto_backoff = 1.0;
        st->rto_ambiguous = 0;
        st->rto_pending = 0;
    }
    st->await_until = -1.0; /* got a frame; the exchange continues */

    /* EVERY frame carries an ack, so retire the pending fragment here
     * rather than after the dispatch below: the CAPS, BURST_ACK and
     * BURST_DATA branches all return early, so an ack riding on one of
     * them used to be thrown away -- while the peer's transmit path had
     * already cleared its own reply_due and believed it had answered.
     * Bidirectional traffic then cost one retransmission per frame the
     * peer sent, uncounted (first_try is only cleared on timeout). */
    if (st->pending.active && lc.ack == st->pending.seq) {
        st_msg_t *acked = st->pending.stream ? &st->cur_prio : &st->cur_bulk;
        acked->off += st->pending.chunk_len;
        if (st->pending.last) {
            st->stats.msgs_acked[acked->qos]++;
            msg_release(st, acked);
        }
        st->pending.active = 0;
        st->streak = 0;
        ctl_on_ack(&st->ctl);
        if (st->last_tx_rung >= 0)
            ctl_note_outcome(&st->ctl, st->last_tx_rung, 1);
    }

    st->last_cfo_hz = cfo_hz;
    st->has_cfo = 1;

    if (st->freq_trim_cb && lc.freq_corr_hz != 0.0 && !st->afc_anchor) {
        double delta = AFC_GAIN * lc.freq_corr_hz;
        double nt = st->afc_total_hz + delta;
        if (nt > st->afc_max_trim_hz)
            nt = st->afc_max_trim_hz;
        if (nt < -st->afc_max_trim_hz)
            nt = -st->afc_max_trim_hz;
        delta = nt - st->afc_total_hz;
        if (delta != 0.0) {
            st->freq_trim_cb(st->trim_ctx, delta);
            st->afc_total_hz = nt;
            st->stats.afc_trims++;
        }
    }

    st->caps_inflight = 0;            /* whatever came, it is an answer */
    if (st->caps_sent && lc.ack == st->caps_seq && !st->caps_confirmed) {
        st->caps_confirmed = 1;       /* leg 3: they hold our record */
    }

    /* capability record: store it, answer it once, and let it decide
     * what we will try against this peer */
    if (lc.flags == FLAG_CAPS && !st->caps_disabled) {
        st_caps_t c;
        memset(&c, 0, sizeof(c));
        if (caps_decode(pkt_bits, pkt_n, &c) == 0) {
            c.valid = 1;
            c.t = t;
            st->peer = c;
            st->caps_tries = 0;
            if (pkt_bits[20 + 8 + 0] & 1)      /* p[1] bit 7 = CAP_ACK */
                st->caps_confirmed = 1;
            else
                st->caps_reply_due = 1;
            diag(st, ST_EV_CAPS, 2, c.flags & ~CAP_ACK, c.msg_max,
                 c.win_max, t);
        }
        rx_seq_check(st, lc.seq, t);   /* CAPS frames take a seq too */
        if (st->ai >= 0)
            st->peers[st->ai].rx_poison = 0;
        st->last_rx_seq = lc.seq;
        st->reply_due = 1;            /* a CAPS frame is always answered */
        return 0;
    }

    /* burst ACK: bitmap of received fragments for transfer lc.ack */
    if (lc.flags == FLAG_BURST_ACK) {
        if (st->btx.active && lc.ack == st->btx.id) {
            int nb = (st->btx.n + 7) / 8, b, i2, before = 0, na = 0;
            for (i2 = 0; i2 < st->btx.n; i2++)
                if (st->btx.acked[i2 >> 3] & (1 << (i2 & 7)))
                    before++;
            for (b = 0; b < nb && 20 + 8 * b + 8 <= pkt_n - 16; b++) {
                int v = 0, j;
                for (j = 0; j < 8; j++)
                    v = (v << 1) | (pkt_bits[20 + 8 * b + j] & 1);
                st->btx.acked[b] |= (uint8_t)v;
            }
            for (i2 = 0; i2 < st->btx.n; i2++)
                if (st->btx.acked[i2 >> 3] & (1 << (i2 & 7)))
                    na++;
            diag(st, ST_EV_BURST_ACKRX, na, st->btx.n, 0, 0, t);
            /* any bitmap is an answer: the retry count starts over,
             * and the peer's reassembly is now THIS transfer, so no
             * older id can still be a partial there */
            st->btx.tries = 0;
            st->streak = 0;
            st->btx_poison = 0;
            /* did the stream actually land? A peer that cannot follow one
             * decodes only its first block, so a window of >=3 that gains
             * at most one fragment is the signature of a receiver reading
             * the burst as a single frame. */
            if (st->btx.streamed_n > 0) {
                if (na - before <= 1 && st->btx.streamed_n >= 3) {
                    if (++st->btx.stream_strikes >= BURST_STREAM_STRIKES)
                        burst_stream_off(st, ST_SOFF_NOACK, t);
                } else {
                    st->btx.stream_strikes = 0;
                }
                st->btx.streamed_n = 0;
            }
            st->btx.miss = 0;
            if (burst_all_acked(st)) {
                st_msg_t *done_m = btx_msg(st);   /* before the reset */
                diag(st, ST_EV_BURST_DONE, 0, st->btx.id, 0, 0, t);
                burst_disengage(st);
                st->stats.msgs_acked[done_m->qos]++;
                msg_release(st, done_m);
                ctl_on_ack(&st->ctl);
                if (st->last_tx_rung >= 0)
                    ctl_note_outcome(&st->ctl, st->last_tx_rung, 1);
            } else {
                st->btx.window_left = st->btx.win > 0 ? st->btx.win
                                                      : st->burst_window;
                memset(st->btx.sent, 0, sizeof(st->btx.sent));
            }
        }
        return 0;
    }

    /* burst data fragment: place by index, ack on request */
    if (lc.flags == FLAG_BURST_DATA) {
        int plen = (pkt_n - 36) / 8, j, b2;
        uint8_t hdr2[BURST_SUBHDR];
        if (plen < BURST_SUBHDR)
            return 0;
        for (j = 0; j < BURST_SUBHDR; j++) {
            int v = 0, b;
            for (b = 0; b < 8; b++)
                v = (v << 1) | (pkt_bits[20 + 8 * j + b] & 1);
            hdr2[j] = (uint8_t)v;
        }
        {
            /* bit 7 of the index byte marks a streamed fragment; the rest
             * of the packet is identical to a per-frame burst fragment,
             * so this branch handles both without caring which it was */
            int idx = hdr2[0] & ~BURST_SUB_STREAMED;
            int ack_req = hdr2[1] >> 7, total = hdr2[1] & 0x7F;
            int fs = hdr2[2];
            int dlen = plen - BURST_SUBHDR;
            if (total < 1 || total > BURST_MAX_FRAGS || idx >= total
                || fs < 1 || fs > 253)
                return 0;
            if (!st->brx.active || st->brx.id != lc.seq
                || st->brx.n != total || st->brx.frag_size != fs) {
                /* a transfer starting here owns assembly[0], which the
                 * legacy bulk stream reassembles in too: a legacy
                 * partial left there is a message the sender is not
                 * finishing (a sender only bursts a message it has not
                 * started on the legacy path), and its length would
                 * otherwise put the next legacy message behind it */
                if (st->assembly_len[0] > 0) {
                    st->stats.rx_discards++;
                    diag(st, ST_EV_RX_DISCARD, st->last_rx_seq, -1,
                         st->assembly_len[0], 0, t);
                    st->assembly_len[0] = 0;
                }
                memset(&st->brx, 0, sizeof(st->brx));
                st->brx.active = 1;
                st->brx.id = lc.seq;
                st->brx.n = total;
                st->brx.frag_size = fs;
            }
            if (idx * fs + dlen <= ST_ASM_MAX) {
                for (j = 0; j < dlen; j++) {
                    int v = 0;
                    for (b2 = 0; b2 < 8; b2++)
                        v = (v << 1)
                            | (pkt_bits[20 + 8 * BURST_SUBHDR + 8 * j + b2]
                               & 1);
                    st->assembly[0][idx * fs + j] = (uint8_t)v;
                }
                st->brx.have[idx >> 3] |= (uint8_t)(1 << (idx & 7));
                if (idx == total - 1)
                    st->brx.last_len = dlen;
            }
            if (ack_req)
                st->brx.ack_due = 1;
            /* complete? deliver once, keep state for duplicate acks */
            if (!st->brx.done && st->brx.last_len > 0) {
                int all = 1, i2;
                for (i2 = 0; i2 < total; i2++)
                    if (!(st->brx.have[i2 >> 3] & (1 << (i2 & 7))))
                        all = 0;
                if (all) {
                    int mlen = (total - 1) * st->brx.frag_size
                               + st->brx.last_len;
                    int stored = 0;
                    if (st->delivered_n < ST_DELIVERED_MAX
                        && mlen <= ST_MSG_MAX) {
                        int ds = pool_alloc(st);
                        if (ds >= 0) {
                            memcpy(st->pool[ds], st->assembly[0],
                                   (size_t)mlen);
                            st->delivered_slot[st->delivered_n] = ds;
                            st->delivered_len[st->delivered_n] = mlen;
                            st->delivered_src[st->delivered_n] =
                                st->peer_id;
                            st->delivered_n++;
                            stored = 1;
                        }
                    }
                    if (!stored) {
                        /* Nowhere to put it: the delivered log is full,
                         * the host has not drained, or the store is out
                         * of slots. Marking the transfer done here and
                         * acking the full bitmap told the sender it had
                         * arrived -- the one failure it can never
                         * detect. Give the fragment back instead, so the
                         * bitmap says what is true and the sender
                         * retransmits once the host catches up. */
                        st->brx.have[idx >> 3] &=
                            (uint8_t)~(1 << (idx & 7));
                        st->brx.ack_due = 1;
                        diag(st, ST_EV_BURST_DONE, 2, st->brx.id, mlen,
                             st->delivered_n, t);
                        return 0;
                    }
                    diag(st, ST_EV_BURST_DONE, 1, st->brx.id, 0, 0, t);
                    st->brx.done = 1;
                    return 1;
                }
            }
        }
        return 0;
    }

    /* (the ack was honoured above, before the dispatch) */

    if (!(lc.flags & FLAG_NO_DATA)) {
        if (st->ai >= 0 && st->peers[st->ai].rx_poison
            && lc.seq != st->last_rx_seq) {
            /* an expired partial (st_expire): +1 continues the message
             * whose head is gone -- unanswered, so the sender gives up
             * and jumps; any other step is that jump */
            if (st->last_rx_seq >= 0
                && lc.seq == ((st->last_rx_seq + 1) & 3))
                return 0;
            st->peers[st->ai].rx_poison = 0;
        }
        if (lc.seq != st->last_rx_seq) { /* not a duplicate */
            int stream = (lc.flags & FLAG_PRIO_STREAM) ? 1 : 0;
            int alen;
            rx_seq_check(st, lc.seq, t);
            alen = st->assembly_len[stream];
            for (i = 0; i < payload_len && alen < ST_ASM_MAX; i++) {
                int b, byte = 0;
                for (b = 0; b < 8; b++)
                    byte = (byte << 1) | (pkt_bits[20 + 8 * i + b] & 1);
                st->assembly[stream][alen++] = (uint8_t)byte;
            }
            st->assembly_len[stream] = alen;
            if (lc.flags & FLAG_LAST_FRAGMENT) {
                int stored = 0;
                if (st->delivered_n < ST_DELIVERED_MAX
                    && alen <= ST_MSG_MAX) {
                    int ds = pool_alloc(st);
                    if (ds >= 0) {
                        memcpy(st->pool[ds], st->assembly[stream],
                               (size_t)alen);
                        st->delivered_slot[st->delivered_n] = ds;
                        st->delivered_len[st->delivered_n] = alen;
                        st->delivered_src[st->delivered_n] = st->peer_id;
                        st->delivered_n++;
                        stored = 1;
                    }
                }
                /* The stop-and-wait path has already acknowledged the
                 * fragments, so unlike the burst path it cannot ask for
                 * them again -- but a message dropped here must at
                 * least be VISIBLE rather than counted as delivered. */
                if (!stored)
                    diag(st, ST_EV_RX, -1, alen, st->delivered_n,
                         st->pool_used, t);
                st->assembly_len[stream] = 0;
                if (stored)
                    done++;
            }
        }
        st->last_rx_seq = lc.seq;
        st->reply_due = 1; /* data frames must be answered */
    }
    return done;
}
