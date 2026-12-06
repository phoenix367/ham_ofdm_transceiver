/* Link-layer station -- C twin of ofdm_phy/station.py: QoS queues with
 * priority-stream preemption, segmentation/reassembly, stop-and-wait ARQ
 * with HARQ hooks, rate adaptation, AFC netting, simplex channel access.
 * PHY behind callbacks so it runs over the C fixed PHY or a test stub. */
#ifndef OFDM_STATION_H
#define OFDM_STATION_H

#include <stdint.h>
#include "link.h"

#define QOS_CONTROL 0
#define QOS_INTERACTIVE 1
#define QOS_BULK 2

/* buffer sizing (overridable at build time, e.g. -DST_MSG_MAX=4096 for
 * the demo app's file transfers; cport defaults stay MCU-modest) */
#ifndef ST_MAX_MSGS
#define ST_MAX_MSGS 8
#endif
#ifndef ST_MSG_MAX
#define ST_MSG_MAX 256
#endif
#ifndef ST_ASM_MAX
#define ST_ASM_MAX 4096
#endif
#ifndef ST_DELIVERED_MAX
#define ST_DELIVERED_MAX 16
#endif
/* Slots in the shared message store. Every message the station holds --
 * queued, in flight, or delivered and not yet drained -- occupies one.
 *
 * Before this, each of the 42 positions that COULD hold a message owned
 * ST_MSG_MAX bytes outright: 3x8 queue slots, 16 delivered entries, and
 * the two current messages. That sized RAM by the number of ADDRESSABLE
 * positions rather than by how many messages can exist at once, and at
 * ST_MSG_MAX=4096 it was 172 kB inside a station_t that is otherwise
 * about 25 kB. The positions are still all there; they now hold a slot
 * index instead of a copy.
 *
 * Slots are fixed size and never move, so a message stays contiguous
 * and `data + idx*frag_size` fragment arithmetic still works. A full
 * store fails station_submit, which is the same back-pressure a full
 * queue has always applied. Measured peak across the C suites and the
 * demoapp file transfers is reported in `pool_hwm`. */
#ifndef ST_POOL_SLOTS
#define ST_POOL_SLOTS 12
#endif
#define ST_LLR_MAX 1024

#define FLAG_LAST_FRAGMENT 1
#define FLAG_NO_DATA 2
#define FLAG_PRIO_STREAM 4

/* burst (selective-repeat) extension: flag combinations that are
 * impossible in the legacy protocol become the two burst frame types */
#define FLAG_BURST_DATA (FLAG_NO_DATA | FLAG_PRIO_STREAM)   /* 6 */
#define FLAG_BURST_ACK (FLAG_NO_DATA | FLAG_LAST_FRAGMENT)  /* 3 */
/* Capability handshake. A third impossible flag combination carries a
 * 10-byte record of what a station can do, so the peer's abilities are
 * DECLARED instead of discovered by failing at them (streaming used to
 * be learned from a window that came back one-eighth acked, and the
 * fragment size guessed from OUR limits rather than the receiver's).
 *
 *   A -> B  CAPS            when A has bulk to send and knows nothing
 *   B -> A  CAPS | CAP_ACK  B stores A's record, answers with its own
 *   A -> B  (any frame)     A's ack of B's seq is the third leg: B now
 *                           knows A holds B's record
 *
 * An older peer reads flags 7 as no-data (it ignores the payload and
 * does not reply), so the probe is FORGIVEN by the rate controller and
 * after CAPS_TRIES the peer is assumed legacy and today's defaults
 * apply -- the fallback property streaming already relied on. */
#define FLAG_CAPS (FLAG_NO_DATA | FLAG_LAST_FRAGMENT | FLAG_PRIO_STREAM) /* 7 */
#define CAPS_VER 1
/* GROW-ONLY, and the version does NOT move with it. A record is accepted
 * on CAPS_MIN_LEN so an older 10-byte record from a peer that predates a
 * field still parses (its new fields read as "unspecified"), and an
 * older peer reading OUR longer record takes the prefix it knows and
 * ignores the rest -- the same contract the status frame uses for
 * temp_q8. Bumping CAPS_VER instead would make both directions refuse
 * each other, which is exactly what a capability record must not do. */
#define CAPS_MIN_LEN 10      /* ver flags msg_max(2) win pool fw(2) frags
                              * max_rung+1 (0 = unspecified: older record) */
#define CAPS_LEN 11          /* + codecs: which voice codecs we DECODE */
#define CAP_STREAM (1 << 0)  /* can follow streamed burst windows */
#define CAP_EXT    (1 << 1)  /* EXT_DATA frames (255-byte payloads) */
#define CAP_LDPC   (1 << 2)
#define CAP_BURST  (1 << 3)  /* selective-repeat bursts at all */
#define CAP_BCAST  (1 << 4)  /* receives broadcasts (firmware sets it) */
#define CAP_BC_STATS (1 << 5) /* will ANSWER a broadcast's end-of-block
                               * marker with a stats frame (typ BCSTAT):
                               * frames ok, lost, SNR, desired rung */
#define CAP_IL2    (1 << 6)  /* decodes header ver 3: the SPREADING
                              * interleaver (bits.h), which survives dead
                              * subcarriers at every frame length. A peer
                              * that declared it gets ver-3 frames
                              * (station_tx_fec); everyone else, every
                              * CAPS frame and every broadcast stay on the
                              * article's transpose (ver 1) */
#define CAP_ACK    (1 << 7)  /* this record answers yours */
/* Codec bitmap (record byte 10). Which codecs this station can DECODE --
 * a sender picks one the peer declares rather than transmitting into a
 * receiver that will store bytes it cannot turn into audio. 0 means the
 * peer never said (an older record), which is NOT "none": the caller
 * decides what an unspecified peer gets, and today that is the historical
 * behaviour of sending anyway. */
#define CODEC_LSCODEC_25 (1 << 0)   /* 250 bit/s, ptype BC_PT_LSCODEC_25 */
#define CODEC_CODEC2_700 (1 << 1)
#define CODEC_CODEC2_450 (1 << 2)
#define CAPS_TRIES 2         /* unanswered probes before "legacy peer" */
#define CAPS_RETRY_S 300.0   /* ...and how long that verdict holds */
#define CAPS_STALE_S 900.0   /* a record older than this is re-asked */

typedef struct {
    int valid;      /* a record has been received */
    int legacy;     /* probes went unanswered: assume nothing */
    int flags, msg_max, win_max, pool_slots, fw_ver, max_frags;
    int max_rung;   /* fastest rung the peer accepts; -1 = unspecified */
    int codecs;     /* CODEC_* the peer decodes; 0 = it never said */
    double t;       /* when the record arrived */
} st_caps_t;

#define BURST_FRAG_SIZE 25   /* minimum fragment size (low rungs) */
#define BURST_SUBHDR 3       /* [streamed<<7|frag_idx][ack_req<<7|total][frag_size] */
#define BURST_MAX_FRAGS 127
#define BURST_MIN_RUNG 4     /* engage at NORMAL rungs and above */

/* streamed bursts: a whole window behind ONE preamble+header instead of
 * one preamble per fragment (docs/phy.md). Bit 7 of the sub-header's
 * index byte marks a fragment as part of a stream -- frag_idx only ever
 * needs 7 bits (BURST_MAX_FRAGS 127), and the packet bytes are otherwise
 * unchanged, so a receiver without streaming support still decodes the
 * first block of the burst as an ordinary fragment. */
#define BURST_SUB_STREAMED 0x80
#ifndef BURST_STREAM_RESYNC
#define BURST_STREAM_RESYNC 4  /* ZC resync period, in blocks */
#endif
/* blocks per stream. Sizes two static buffers (TX packet bits ~2.1 kB
 * each, RX reassembly 2.6 kB each), so raising it costs ~4.7 kB/block --
 * check FEASIBILITY.md's RAM budget before turning it up on an MCU. */
#ifndef BURST_STREAM_MAX
#define BURST_STREAM_MAX 8
#endif

/* No burst fragment may be SENT whose air time exceeds this, whatever
 * rung the transfer was engaged at. frag_size is fixed at engage and
 * uniform per transfer, so a transfer engaged at rung 10 with 203-byte
 * frags that collapses to rung 0 would otherwise emit 224-second
 * frames -- which violate every carrier-sense time constant at once
 * (the peer's noise floor climbs through the busy threshold after
 * ~176 s of continuous signal, and the rebase fires at 300 s), so the
 * peer keys over the frame and the link death-spirals. Measured on the
 * two-board 8 kB stress transfer. 45 s clears every legitimately
 * engaged fragment (engage sizes frags FOR its rung) and sits under
 * both constants. */
#define BURST_FRAG_MAX_AIR_S 45.0
#define BURST_STREAM_MIN 2     /* below this a stream saves nothing */
/* consecutive streamed windows that deliver ~nothing before the station
 * gives up and reverts to per-frame bursts for the rest of the transfer */
#define BURST_STREAM_STRIKES 2
/* Reply-timer allowance after a streamed window: the peer commits the
 * whole stream in one rxs_push (~2.5 s measured) and then waits out
 * carrier sense before its bitmap -- a stall, not a latency the RFC-6298
 * estimator should learn (13/34 windows timed out at the learned 1.2 s
 * budget on the 68 kB stand run; the acks arrived ~5 s later). */
#define RTO_STREAM_COMMIT_S 5.0
/* reply-timer overhead estimates, one per link mode (link_mode_t) */
#define ST_RTO_MODES 3

/* One acknowledgment covers a whole window, so a single transmission
 * must never outlast a plausible fade -- everything in it is exposed
 * before any of it is acked. This caps the window by air time whatever
 * else asks for. */
#define BURST_WIN_MAX_AIR_S 30.0

/* RETRANSMISSION LIMIT. A frame that expects an answer is sent at most
 * this many times without one; then the message it carries is DROPPED
 * (stats.dropped, ST_EV_GIVEUP) and the station moves on. There used to
 * be no limit at all: measured on the radio stand, a board whose peer
 * had gone (radios switched off) re-keyed the same 44-second EXTREME
 * fragment every ~70 s for two hours, 124 timeouts and counting, with
 * nothing on the host side able to stop it short of a reset.
 *
 * Counted per TRANSMISSION, not per timeout: a peer frame that does not
 * ack ours clears the reply timer too, and an asymmetric link (we hear
 * them, they do not hear us) retransmits on that path without ever
 * timing out. Per stop-and-wait fragment for legacy traffic; per
 * ack-requesting window or probe for a burst, reset by any bitmap.
 * CAPS frames keep their own limit (CAPS_TRIES).
 *
 * 0 = unlimited (the old behaviour; UP_CFG_MAX_TRIES). */
#ifndef ST_MAX_TRIES
#define ST_MAX_TRIES 8
#endif
/* After a give-up the peer is presumed GONE until any frame of its is
 * decoded again, and every later message gets only this many tries:
 * a queue of ten messages to a dead peer costs ST_MAX_TRIES + 18
 * transmissions instead of 10 x ST_MAX_TRIES. Two, not one, so a single
 * collision does not drop a message to a live peer that merely had
 * nothing to say. */
#define ST_LOST_TRIES 2
/* RETRY HOLD-OFF. The collision backoff (backoff_lo..hi, 1-6 s) is
 * sized for the stations' symmetry, not for the channel: at EXTREME one
 * retry is a 17-44 s frame, so an unanswered station kept the channel
 * ~60 % of the time (44 s keyed per 70 s cycle). From the second
 * consecutive timeout on, the station also waits a multiple of its own
 * last frame's air time -- 1x, 2x, then ST_HOLD_MAX_X x -- while short
 * NORMAL frames (a second or two) barely notice. Measured against a dead
 * peer with three 85-byte messages at EXTREME: keyed 53 % of the time,
 * forever, before; 25 %, and silent after 35 min (12 frames: 8 + 2 + 2),
 * with the limit and the hold-off. Any acknowledgment resets it.
 * Separate from rto_backoff, which stretches the LISTEN window. */
#define ST_HOLD_MAX_X 3.0
/* A message given up MID-WAY leaves the peer holding the fragments it
 * did receive, and stop-and-wait reassembly has no message boundary but
 * the LAST flag: the next message would be appended to the dead one's
 * head and delivered as ONE corrupted message. So a give-up SKIPS a
 * sequence number. Every new data or CAPS frame a receiver decodes from
 * its peer otherwise carries last_rx_seq + 1 (stop-and-wait never
 * advances past an unacknowledged frame); after the skip it reads +2
 * (it had the dropped fragment) or +3 (it had not), and a receiver that
 * sees anything but +1 discards its partial reassemblies
 * (ST_EV_RX_DISCARD). Three rules make that safe, and all three are
 * load-bearing:
 *  - a CAPS frame takes a sequence number but carries no message, so it
 *    is never sent while a multi-fragment message is in flight (a lost
 *    one would read as a jump and truncate that message);
 *  - the receiver discards BOTH streams, so a jump restarts every legacy
 *    message in flight from its first byte (seq_jump);
 *  - a burst that takes over a message the legacy path started resends
 *    it from byte 0 into assembly[0], the legacy bulk buffer, so it
 *    takes the jump too, and the receiver drops a legacy bulk partial
 *    when a new transfer's first block lands. Before this the next
 *    legacy bulk message landed behind the stale length. */

/* ACK RUNG CAP. A frame that carries no user data -- a no-data ack, a
 * bitmap ack, a CAPS record -- goes at most at this rung (QPSK R1/2).
 * Found on the two-Baofeng stand: B->A chats stalled 70-150 s every
 * 3rd-4th message because A's 1-byte bitmap acks at rung 11 decoded at
 * the header and failed the DATA CRC, 5-6 times in a row. The radios'
 * sub-audio high-pass makes the punctured rates fail by CONTENT, and an
 * ack's content does not change between retries: in a one-way transfer
 * the sender's seq is fixed, so only the 2-bit transfer id varies. That
 * fails deterministically for one transfer in four. Nothing adapts it,
 * either: an ack expects no reply, so the ack sender never sees a
 * timeout, and the peer's request keeps naming the high rung its own SNR
 * supports. The peer's ladder collapses to EXTREME before the exchange
 * recovers. Simulated (C tx -> cheby1-10 @315 Hz -> C streaming rx), the
 * failures sit on rungs 9, 11 and 12 at every payload length from 1 to
 * 27 bytes, with both interleavers, unchanged from 25 to 40 dB SNR
 * (a distortion floor, not noise). Rung 7 decodes every content under
 * both interleavers. Rung 8 is clean only under ver 3, and CAPS records
 * are always ver 1. Cost: 0.09 s per ack against rung 11-12.
 *
 * A data frame is NOT capped. Its failures time out at the sender,
 * whose ladder learns from them. A min() with the controller's choice,
 * so a ladder already below this rung (ROBUST, EXTREME) is untouched,
 * and the cap never leaves the NORMAL mode the peer is listening on. */
#ifndef ST_ACK_RUNG_MAX
#define ST_ACK_RUNG_MAX 7
#endif

/* why a station stopped streaming (ST_EV_BURST_SOFF payload) */
#define ST_SOFF_BUILD   1  /* the PHY refused to build the burst */
#define ST_SOFF_NOACK   2  /* windows streamed, ~nothing came back acked */
#define ST_SOFF_TIMEOUT 3  /* streamed windows kept timing out */

/* Only ST_SOFF_NOACK is a statement about the PEER: a bitmap that acks
 * one fragment out of a window of eight is what a receiver unable to
 * follow a stream looks like, and that does not change between
 * transfers. ST_SOFF_TIMEOUT and ST_SOFF_BUILD are statements about the
 * CHANNEL and the local buffers, so they stay per-transfer -- measured:
 * a fading channel produces ST_SOFF_TIMEOUT against a peer that streams
 * perfectly well, and remembering that would disable streaming forever
 * on a capable link.
 *
 * The peer verdict is not permanent either: a deep fade can forge the
 * NOACK signature, so streaming is probed again after this many burst
 * transfers. Wrong "peer cannot stream" costs one window per retry
 * period; a peer that really cannot costs two windows per period
 * instead of two per transfer. */
#define PEER_STREAM_RETRY 8

/* per-transfer fragment size, fixed at engage time (uniform size ->
 * random-access placement at idx*frag_size). Larger fragments ride
 * EXT_DATA frames (255-byte payload cap) and amortize the fixed
 * preamble+header cost -- worth ~3x goodput at the top rungs. */
static inline int burst_frag_size_for_rung(int rung_idx)
{
    return rung_idx >= 10 ? 200 : (rung_idx >= 7 ? 100 : BURST_FRAG_SIZE);
}

typedef struct {
    void *ctx;
    /* build a frame at rung; returns sample count (<= out_cap) or <0 */
    int (*build)(void *ctx, const uint8_t *pkt_bits, int pkt_n, int typ,
                 int rung, int16_t *out, int out_cap);
    /* auto-mode receive; 0 = decoded. HARQ pointers may be NULL. */
    int (*receive)(void *ctx, const int16_t *s, int n,
                   uint8_t *pkt_bits, int *pkt_bits_n,
                   double *snr_db, double *cfo_hz, int *harq_combined,
                   const int64_t *prev_llrs, int prev_n,
                   int64_t *llrs_out, int *llrs_n);

    /* OPTIONAL streamed bursts. Either may be NULL -- the station then
     * uses per-frame bursts, which is also where it falls back to when a
     * stream stops delivering. build_burst emits n_blocks equal-size
     * packets behind one preamble+header (returns samples, <=0 on
     * refusal); receive_burst decodes as many blocks as the buffer holds,
     * writing pkt_bits block-major and one CRC flag per block, and
     * returns the block count examined (<0 = no lock). */
    int (*build_burst)(void *ctx, const uint8_t *blocks, int pkt_n,
                       int n_blocks, int typ, int rung, int resync_every,
                       int16_t *out, int out_cap);
    int (*receive_burst)(void *ctx, const int16_t *s, int n, int max_blocks,
                         int resync_every, uint8_t *pkt_bits, int *pkt_bits_n,
                         int *ok_flags, double *snr_db, double *cfo_hz);
} station_phy_t;

typedef struct {
    int tx_frames, rx_frames, retransmissions, timeouts, harq_combines,
        afc_trims;
    int last_rung;
    /* the window a burst actually engaged with, kept as a STATISTIC:
     * btx.win itself is dropped when the burst disengages, and reading
     * it afterwards only worked while that state was leaking */
    int last_burst_win;
    /* messages abandoned at the retransmission limit (ST_EV_GIVEUP) */
    int dropped;
    /* inbound partial messages discarded because the sender's sequence
     * jumped: it gave up on the message they belonged to */
    int rx_discards;
    /* station addressing: frames dropped because another conversation
     * was in progress (the sender retries), frames refused (bad source,
     * peer table full), and switches of the active peer */
    int rx_busy_drops, rx_refused, peer_switches;
    /* per QoS class: messages the peer acknowledged WHOLE, and messages
     * given up on (retransmission limit, unreachable destination, abort,
     * dropped traffic). A host maps these onto what it submitted -- each
     * class is sent in queue order, one message at a time -- to tell a
     * message DELIVERED from one merely taken off the queue (the queue
     * depth drops when transmission starts). */
    int msgs_acked[3], msgs_dropped[3];
} station_stats_t;

typedef struct {
    int slot;  /* index into station_t.pool, -1 = holds nothing */
    int len, off, qos, active;
    int dst;   /* station addressing: its destination (0 = unaddressed) */
} st_msg_t;

typedef struct {
    uint8_t chunk[32];
    int chunk_len, last, qos, seq, stream, first_try, active;
    int tries;   /* transmissions so far (see ST_MAX_TRIES) */
} st_frag_t;

/* outbound burst transfer (selective repeat) */
typedef struct {
    int active, id, n, last_len, window_left, cursor;
    int frag_size; /* uniform per transfer */
    int miss; /* consecutive ack-window misses (1st is forgiven) */
    uint8_t acked[16];
    uint8_t sent[16]; /* sent in the current window (no re-send
                         within a window before the ack arrives) */
    /* streaming state: stream_ok goes to 0 for the rest of the
     * transfer once the evidence says the peer is not following the
     * stream, and every later window is sent as separate frames */
    int stream_ok, streamed_n, stream_strikes;
    /* fragments behind one acknowledgment for this transfer, fixed
     * at engage: min(operator ceiling, buffer cap, fragment count),
     * then clipped by the air-time cap. Sizing it to the transfer is
     * what makes a short transfer cost exactly one acknowledgment
     * (measured: 9 transmissions -> 6 on a 14 KB file). Resizing it
     * DURING a transfer was tried and reverted -- see the timeout
     * path in station.c. */
    int win;
    /* ack-requesting transmissions (window or probe) since the last
     * bitmap; the burst's retransmission count (ST_MAX_TRIES) */
    int tries;
    /* 1: the burst carries cur_prio -- a long INTERACTIVE message (see
     * burst_try_engage) -- instead of cur_bulk */
    int prio;
} st_btx_t;
/* inbound burst transfer */
typedef struct {
    int active, id, n, last_len, ack_due, done;
    int frag_size; /* learned from the sub-header */
    uint8_t have[16];
} st_brx_t;

/* STATION ADDRESSING (docs/link.md "Addressing"). With my_id 0 -- the
 * default -- nothing below is used and every frame is byte-identical to
 * an unaddressed station's. With an id, link frames carry the source as
 * a 1-byte payload prefix and the destination in the header CRC seed
 * (packets.h), several stations share the channel, and the station talks
 * to ONE of them at a time: the ACTIVE peer, whose link state is the
 * per-peer fields of station_t as before. Every other peer the station
 * knows keeps its link memory -- ladder, sequence numbers, capability
 * record, timer estimates, burst ids -- in this table, so going back to
 * it resumes where it stopped instead of re-bootstrapping at EXTREME.
 * The station switches only when QUIET (nothing in flight, owed or half
 * reassembled with the active peer); a frame from another station
 * meanwhile is dropped before it touches anything, and its sender's ARQ
 * tries again. Fully concurrent sessions would need per-peer reassembly
 * buffers (8 kB each), which the board does not have. */
#ifndef ST_PEERS
#define ST_PEERS 8
#endif
#define ST_ADDR_NONE 0       /* unaddressed / no peer */
#define ST_ADDR_MAX 254      /* ids 1..254; 255 is reserved */
/* An inbound partial held for a peer silent this long is expired when
 * ANOTHER station wants the channel (never otherwise): a burst partial
 * is dropped (the sender cannot complete it and gives up -- lost, never
 * corrupted), a stop-and-wait partial POISONS that peer's stream until
 * its sequence jumps, because its next fragment carries last + 1 and
 * would otherwise be appended to nothing and delivered headless. Above
 * the worst EXTREME retry gap (~260 s). */
#define ST_PARTIAL_STALE_S 300.0
/* A peer not heard from for this long may have forgotten us (evicted
 * from its own table): its receive memory -- last_rx_seq -- is reset on
 * its next frame, so a reset sequence number is never mistaken for a
 * duplicate. Table entries are evicted only after this long with neither
 * a frame heard nor one sent, so the other side has forgotten too. */
#define ST_PEER_FORGET_S 1800.0
/* A reply timeout during which the channel was busy for longer than the
 * reply's air time plus this is not charged to the ladder: with other
 * stations on the channel, the peer could not have answered. */
#define ST_BUSY_FORGIVE_S 2.0

/* The link memory of one peer: the per-peer fields of station_t, saved
 * verbatim when the station switches away and restored when it comes
 * back (link_save/link_load in station.c -- keep the three in step), plus
 * bookkeeping that is always live here. */
typedef struct {
    int id;                 /* 1..254; 0 = free entry */
    double heard_t;         /* last frame decoded from it; <0 = never */
    double sent_t;          /* last frame sent to it; <0 = never */
    double touch_t;         /* last activity of any kind (eviction) */
    double last_snr;
    int n_rx, n_tx;
    int rx_poison;          /* expired stop-and-wait partial: drop its
                             * +1 frames until the sequence jumps */
    /* --- saved per-peer station fields --- */
    link_ctl_t ctl;
    int seq, last_rx_seq, last_tx_rung;
    st_caps_t peer;
    int peer_stream_ok, peer_stream_retry;
    int caps_reply_due, caps_sent, caps_confirmed, caps_inflight;
    int caps_tries, caps_seq, caps_kick;
    double caps_next_t;
    st_btx_t btx;
    int btx_poison;
    st_brx_t brx;
    double rto_srtt[ST_RTO_MODES], rto_rttvar[ST_RTO_MODES], rto_backoff;
    int rto_have[ST_RTO_MODES], rto_ambiguous;
    int peer_lost, streak;
    double last_cfo_hz;
    int has_cfo;
} st_link_t;

typedef struct {
    link_ctl_t ctl;
    station_phy_t phy;

    /* the shared message store and its free list (see ST_POOL_SLOTS) */
    uint8_t pool[ST_POOL_SLOTS][ST_MSG_MAX];
    int pool_next[ST_POOL_SLOTS];
    int pool_head;             /* free-list head, -1 = exhausted */
    int pool_used, pool_hwm;   /* live slots, and the peak ever live */

    int qslot[3][ST_MAX_MSGS]; /* -1 where the queue position is empty */
    int qlen[3][ST_MAX_MSGS];
    int qhead[3], qcount[3];

    st_msg_t cur_prio, cur_bulk;
    st_frag_t pending;
    int seq, last_rx_seq; /* last_rx_seq: -1 = nothing received yet */

    /* burst ARQ: 0/1 = legacy stop-and-wait; >=2 = selective-repeat
     * window for the bulk stream (send burst_window frames, then one
     * bitmap acknowledgment) */
    int burst_window;
    /* stream whole windows behind one preamble when the PHY offers
     * build_burst/receive_burst. Opt-in: 0 keeps the per-frame burst
     * behaviour (and is what every window degrades to on failure). */
    int burst_stream;
    /* peer capability, remembered across transfers (see
     * PEER_STREAM_RETRY): 1 = believed able to follow streamed bursts */
    int peer_stream_ok, peer_stream_retry;
    /* capability handshake (see FLAG_CAPS) */
    st_caps_t peer;        /* what the peer declared */
    int my_caps;           /* what we declare (CAP_*, set by the caller) */
    int my_codecs;         /* CODEC_* we can decode (set by the caller) */
    /* operator knobs, declared in the record and enforced locally:
     * my_win_max caps the streamed window we ASK a peer to follow (and
     * the one we send); my_max_rung is the fastest rung we transmit at
     * or request -- the UP_CFG_RUNG_CEILING key, which was documented
     * for a year and implemented nowhere */
    int my_win_max;        /* 1..BURST_STREAM_MAX */
    int my_max_rung;       /* 0..ladder_n()-1 */
    int caps_reply_due;    /* leg 2 owed */
    int caps_sent;         /* our record has gone out at least once */
    int caps_confirmed;    /* the peer acked the frame that carried it */
    int caps_inflight;     /* a CAPS frame awaits its reply (forgiven) */
    int caps_tries, caps_seq;
    int caps_kick;         /* fire the caps probe without bulk waiting
                            * (a held broadcast probes with CAPS: the
                            * exchange moves the ladder AND fills the
                            * record) -- consumed by the next probe */
    int fw_ver;            /* advertised in the record; caller sets */
    int caps_disabled;     /* test knob: behave like a peer that predates
                            * the handshake (ignore CAPS, never send) */
    int building_caps;     /* a CAPS frame is being built: ver 1 */
    double caps_next_t;    /* not before: retry pacing, legacy re-probe */
    st_btx_t btx;
    /* transfer ids the peer may still hold a PARTIAL reassembly for:
     * set when a transfer is abandoned, never reused while set, cleared
     * by any bitmap (proof the peer's brx moved on). Without it the
     * 2-bit id wraps after four transfers and a stale partial with the
     * same id, count and fragment size -- equal-size file parts -- is
     * merged into the new transfer. */
    int btx_poison;
    st_brx_t brx;

    double await_until; /* <0 = none */
    double not_before;
    int reply_due, expects_reply, reply_rung_guess, last_tx_rung;
    int reply_len_guess; /* expected reply payload bytes (ack bitmap) */

    /* Adaptive reply timer. The budget splits in two: the reply's AIR
     * TIME is computable physics (estimate_air_time, and it swings 40x
     * across the ladder), while everything else -- peer turnaround,
     * decode time, carrier-sense wait, scheduling, and the error in
     * reply_rung_guess -- is latency we can only measure. So the air
     * term stays exact and only the overhead is smoothed, RFC 6298
     * style, with Karn's rule (no sample from an exchange that involved
     * a retransmission) and exponential backoff on loss.
     * turnaround + timeout_margin remain the bootstrap value.
     *
     * The overhead is learned PER MODE (index link_mode_t; an exchange
     * counts under the slower of its two frames' modes, rto_mode): it
     * is dominated by the two decode latencies, ~0.5 s for a NORMAL
     * exchange and several seconds at EXTREME, where the end-of-frame
     * commit alone blocks ~2.3 s. One shared estimate let an EXTREME
     * session leave a NORMAL timeout at RTO_MAX_SLACK -- measured on the
     * radio stand: retries 37 s apart for replies that arrive in ~1 s,
     * and still a 14-19 s budget after 16 clean NORMAL exchanges (Karn
     * keeps the post-timeout exchanges from teaching it). The backoff
     * stays shared: it answers "a reply went missing", not a latency. */
    double tx_end_t, rto_air_est, rto_backoff;
    double rto_srtt[ST_RTO_MODES], rto_rttvar[ST_RTO_MODES];
    int rto_have[ST_RTO_MODES], rto_mode, rto_pending, rto_ambiguous;

    /* retransmission limit and hold-off (ST_MAX_TRIES, ST_HOLD_MAX_X) */
    int max_tries;      /* per frame; 0 = unlimited */
    int peer_lost;      /* a message hit the limit and nothing of the
                         * peer's has been decoded since */
    int streak;         /* consecutive timeouts since the last ack */
    double last_air_s;  /* air time of our last transmission */

    uint8_t assembly[2][ST_ASM_MAX];
    int assembly_len[2];
    int delivered_slot[ST_DELIVERED_MAX];
    int delivered_len[ST_DELIVERED_MAX];
    int delivered_n;

    int64_t harq_llrs[ST_LLR_MAX];
    int harq_llrs_n; /* 0 = none stored */

    /* AFC */
    void (*freq_trim_cb)(void *ctx, double hz);
    void *trim_ctx;
    double afc_max_trim_hz, afc_total_hz;
    int afc_anchor;
    double last_cfo_hz;
    int has_cfo;

    double turnaround, timeout_margin, backoff_lo, backoff_hi;
    uint64_t rng;
    station_stats_t stats;

    /* diagnostics */
    void (*diag_cb)(void *ctx, int ev, int a, int b, int c, int d,
                    double t);
    void *diag_ctx;
    int diag_last_rung; /* last rung reported via ST_EV_RUNG */

    /* station addressing (see ST_PEERS above); my_id 0 = off */
    int my_id;
    int default_dst;          /* where station_submit() sends */
    int peer_id;              /* the ACTIVE peer, 0 = none yet */
    int ai;                   /* its table index, -1 = none */
    st_link_t peers[ST_PEERS];
    int qdst[3][ST_MAX_MSGS]; /* destination of each queued message */
    int delivered_src[ST_DELIVERED_MAX];
    double busy_wait_s;       /* channel busy while awaiting a reply */
    double last_poll_t;
    int polled;
} station_t;

void station_init(station_t *st, const station_phy_t *phy, uint64_t seed);
/* Queue a message. With addressing on it goes to default_dst, and is
 * refused (-1) while that is unset. */
int station_submit(station_t *st, const uint8_t *data, int len, int qos);

/* --- station addressing (ST_PEERS) -------------------------------------
 * station_set_id: 0 = off (the default); 1..ST_ADDR_MAX = this station's
 * id. Changing it starts the link over -- every queued and in-flight
 * message is dropped and every peer forgotten -- and sets the receive
 * address in packets.c, a process-wide global: a program running more
 * than one station over one PHY must set packets_set_rx_addr() to the
 * receiving station's id before each receive. Returns -1 on a bad id. */
int station_set_id(station_t *st, int id);
/* default destination of station_submit(); 0 = none. -1 on a bad id. */
int station_set_dst(station_t *st, int id);
/* queue a message to station `dst` (with addressing off, dst is ignored) */
int station_submit_to(station_t *st, int dst, const uint8_t *data, int len,
                      int qos);
/* the station delivered message i came from (0 when unaddressed) */
int station_delivered_src(const station_t *st, int i);
/* Make `id` the active peer now if the station is quiet (creating its
 * entry if needed). 1 = it is active, 0 = busy or no room. Lets a caller
 * read st->ctl / st->peer as THAT peer's (the broadcast negotiation). */
int station_select(station_t *st, int id, double t);
/* The link memory of peer `id` as of now (the live fields if it is the
 * active one); 0 if unknown. For status displays: read-only. */
int station_peer_link(const station_t *st, int id, st_link_t *out);
/* n-th used table entry's id (for listing), 0 past the end */
int station_peer_at(const station_t *st, int n);
/* station_tx_rung for peer `id` (the active one or a remembered one),
 * clamped by our ceiling and the ceiling it declared; -1 if unknown.
 * Read-only: no controller getter that mutates is called. */
int station_peer_tx_rung(const station_t *st, int id, double t);
/* Does a decoded packet say "more blocks follow me in this recording"
 * (the streamed marker on a burst fragment)? Knows where the sub-header
 * sits when a source byte precedes it; ack_req (may be NULL) gets the
 * sub-header's ack-request bit. The firmware and the demo app walk
 * streams with this, so there is one reading of the format. */
int station_frame_streamed(const station_t *st, const uint8_t *bits,
                           int nbits, int *ack_req);
/* The source id of a decoded link frame (its first payload byte), or 0
 * when unaddressed / too short. */
int station_frame_src(const station_t *st, const uint8_t *bits, int nbits);
/* Anything to transmit for ANY peer, or a capability exchange owed or
 * kicked: the condition under which station_poll_tx can produce a frame. */
int station_wants_tx(const station_t *st);
/* The link holds a turn: a reply is owed to the active peer (an ack, a
 * bitmap, the second CAPS leg) or one of the peer's is awaited. A frame
 * that is not the station's -- a callsign beacon -- keys only when this
 * is 0, so it never delays a reply the peer is timing and never keys
 * over one we are waiting for. */
int station_owes_or_awaits(const station_t *st);

/* --- delivered messages -----------------------------------------------
 * Completed inbound messages accumulate in a bounded log; the caller
 * reads entries [0, delivered_n) and then releases them. Payloads live
 * in the shared store, so the log MUST be reset through this call --
 * zeroing delivered_n by hand strands the slots. */
const uint8_t *station_delivered(const station_t *st, int i);
void station_delivered_reset(station_t *st);

/* Drop the bulk message in flight together with its burst state, and
 * return its storage. A transfer can be abandoned from outside: an
 * operator cancel, or setting up a fresh one over the top. */
void msg_release_for_test(station_t *st);   /* tests only */
void station_abort_bulk(station_t *st);

/* Drop ALL outbound traffic -- every queued message, the ones in flight
 * (legacy and burst), and every reply owed to the peer (ack, bitmap,
 * capability record) -- leaving a station that has nothing to transmit.
 * The radio firmware calls it when its host program goes away (RECEIVE
 * STATE in usb_radio_main.c): a board with nobody behind it must not go
 * on keying the last session's messages. The link identity stays --
 * sequence numbers, ladder, peer record -- because the peer still tracks
 * them; a partly sent message is abandoned by the give-up rules (a
 * sequence jump, a poisoned burst id), so the peer discards what it
 * holds of it. Counted in stats.dropped; returns the messages dropped. */
int station_drop_traffic(station_t *st);

/* Sizing diagnostics for ST_POOL_SLOTS, process-wide across every
 * station: the peak slots ever live, and the number of allocations
 * refused because the store was full (must be 0). */
int station_pool_peak(void);
int station_pool_refused(void);
/* slots released twice -- must be 0; see pool_free() for why it matters */
int station_pool_double_free(void);

/* Slots still free. A caller about to submit several messages at once
 * should check this the way it checks queue depth -- the store is a
 * capacity like any other, and refusing up front beats a partial
 * submission half way through a file. */
int station_pool_free(const station_t *st);
int station_has_traffic(const station_t *st);
/* Progress of the bulk message being SENT: bytes the peer has
 * acknowledged and its length (0, 0 = none in flight). */
void station_tx_progress(const station_t *st, int *done, int *len);
/* Progress of the bulk message being RECEIVED: bytes held and its
 * length. A burst knows its fragment count, so the length is exact once
 * the last fragment is in and n * fragment size (an upper bound) before;
 * a stop-and-wait transfer carries none, so it reads 0 there. 0, 0 =
 * nothing being reassembled. */
void station_rx_progress(const station_t *st, int *done, int *len);
/* Which FEC/interleaver the frame being built right now should use, for
 * the PHY's build callbacks: ST_FEC_CC2 (header ver 3, the spreading
 * interleaver) when the peer DECLARED CAP_IL2 and the frame is not a
 * capability record, else ST_FEC_CC (ver 1). Values match tx.h TX_FEC_*.
 * A CAPS frame is always ver 1: it is what a stranger -- or a peer
 * reflashed to an older image -- has to be able to read. */
#define ST_FEC_CC  0
#define ST_FEC_CC2 2
int station_tx_fec(const station_t *st);
/* The rung the next bulk frame would go out at, as of t: the controller
 * clamped by the operator ceiling and the peer's declared one. This is
 * NOT stats.last_rung, which is a record of the last frame actually
 * transmitted and can be hours stale -- a station idle overnight
 * reported "rung 12" and then sent at rung 0. */
int station_tx_rung(const station_t *st, double t);
/* returns sample count to transmit now, or 0 */
int station_poll_tx(station_t *st, double t, int channel_busy,
                    int16_t *out, int out_cap);
void station_on_tx_end(station_t *st, double t);
/* returns number of messages completed by this burst */
int station_rx_frame(station_t *st, const int16_t *samples, int n, double t);

/* protocol entry after an external PHY decode (e.g. the streaming
 * receiver's events): same semantics as station_rx_frame past the PHY */
int station_on_decoded(station_t *st, const uint8_t *pkt_bits, int pkt_n,
                       double snr_db, double cfo_hz, int harq_combined,
                       double t);

double estimate_air_time(int rung_idx, int payload_len);
/* air time of one streamed window (the fixed preamble+header once, then
 * n_blocks of data) -- exposed for tests and air-time planning */
double stream_air_time_pub(int rung_idx, int payload_len, int n_blocks);
/* test hook: force the streaming fallback with a given reason */
void burst_stream_off_pub(station_t *st, int reason, double t);

/* --- external oscillator fine-tune endpoint ---------------------------
 * In a real setup the reference oscillator is trimmable (VCTCXO DAC,
 * PLL fractional-N word, rig CAT clarifier, ...). Register the actuator
 * here: trim_cb(ctx, hz) must nudge the local LO by the RELATIVE amount
 * `hz` (positive = tune up). The station's AFC netting then drives it
 * from the peer's LC-word frequency requests, keeping the accumulated
 * trim inside +-max_trim_hz. anchor=1 marks this station as the
 * frequency reference: it never auto-trims from peer requests (exactly
 * one side of a link should anchor, or both LOs walk off together);
 * manual trims below still work on an anchor. Pass max_trim_hz <= 0 to
 * keep the current budget (default 150 Hz). */
void station_set_freq_trim(station_t *st,
                           void (*trim_cb)(void *ctx, double hz),
                           void *ctx, double max_trim_hz, int anchor);

/* operator/manual fine-tune through the same budget accounting: clamps
 * so the accumulated trim stays inside the budget, actuates the
 * callback, and returns the delta actually applied (0 if none). */
double station_freq_trim(station_t *st, double hz);

/* accumulated trim currently applied to the oscillator, Hz */
double station_freq_trim_total(const station_t *st);

/* --- diagnostic event stream ------------------------------------------
 * Every internal state switch is reported through an optional callback
 * (args a..d are event-specific, t is protocol time). Costs nothing when
 * unset; meant for debug consoles and flight recorders. */
enum {
    ST_EV_TX = 0,       /* a=rung b=typ c=lc.flags d=payload bytes */
    ST_EV_RX,           /* a=lc.flags b=lc.seq c=lc.ack d=snr_db*10 */
    ST_EV_TIMEOUT,      /* a=losses (after) b=rung c=1 forgiven 1st miss,
                         * 2 forgiven: channel busy (addressing) */
    ST_EV_RUNG,         /* a=old b=new c=losses d=cap (change on tx path) */
    ST_EV_BURST_ENGAGE, /* a=nfrags b=frag_size c=transfer id */
    ST_EV_BURST_FRAG,   /* a=frag idx b=ack_req c=window_left (before) */
    ST_EV_BURST_ACKTX,  /* a=transfer id b=bitmap bytes */
    ST_EV_BURST_ACKRX,  /* a=frags acked (total) b=nfrags */
    ST_EV_BURST_PROBE,  /* 1-frame probe: b 0 = timeout inside a burst,
                         * 1 = window answered by a non-bitmap frame */
    ST_EV_BURST_DONE,   /* a=0 tx-side complete, 1 rx-side delivered */
    ST_EV_BURST_STREAM, /* a=blocks streamed b=samples c=resync period */
    ST_EV_BURST_SRX,    /* a=blocks decoded b=blocks examined */
    ST_EV_BURST_SOFF,   /* streaming abandoned: a=ST_SOFF_* */
    ST_EV_RTO,          /* reply timer: a=srtt ms b=rttvar ms c=budget ms
                           d=air-time term ms */
    ST_EV_BURST_WIN,    /* window chosen at engage: a=ceiling b=used
                           c=fragments d=burst air time, s */
    ST_EV_BURST_REFRAG, /* frag air time over cap at the CURRENT rung:
                         * burst disengaged, legacy path carries the
                         * message. a=frag_size b=rung c=nfrags */
    ST_EV_CAPS,         /* a=0 sent b=1 sent as reply 2=received
                         * 3=peer assumed legacy; b=flags c=msg_max
                         * d=win_max */
    ST_EV_GIVEUP,       /* message dropped at the retransmission limit:
                         * a=qos b=length c=tries d=bytes acked */
    ST_EV_RX_DISCARD,   /* (b = -2: a silent peer's partial expired for
                         * another station -- addressing) inbound
                         * partial message(s) discarded on a
                         * sequence jump: a=last seq b=new seq
                         * c=bytes discarded */
};
void station_set_diag(station_t *st,
                      void (*cb)(void *ctx, int ev, int a, int b, int c,
                                 int d, double t),
                      void *ctx);
const char *station_diag_name(int ev);
/* Render one diagnostic event as a human-readable line ("burst engage:
 * 2 frag(s) x 200 B, transfer 1" rather than "a=2 b=200 c=1"), using
 * the field semantics documented on the enum above. Every console
 * should print THIS -- the raw a..d numbers are write-only. */
void station_diag_format(int ev, int a, int b, int c, int d,
                         char *out, int cap); /* short label, e.g. "RUNG" */

#endif /* OFDM_STATION_H */
