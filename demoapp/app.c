/* ofdm_console: interactive station over a virtual channel device.
 *
 *   ./ofdm_console /tmp/ofdmchan/s1.sock [name]
 *
 * Runs the C fixed-point stack end to end: the streaming receiver
 * (rx_stream) on the device's continuous 12 kHz RX audio, the link-layer
 * station (station.c) for QoS/ARQ/rate adaptation, and the fixed
 * transmitter for outbound frames. Protocol time is derived from received
 * samples, so the driver's time_scale changes wall speed only.
 *
 * Commands:  send <text>      queue an interactive text message
 *            sendfile <path>  transfer a file (bulk class; deflated
 *                             first, so the on-air size is what the
 *                             queue depth limits)
 *            bulk <n>         queue an n-byte test pattern (bulk class)
 *            status           connection status (rung, SNR, CFO, queues)
 *            stats            frame counters
 *            quit
 *
 * Received files are stored as rx_<basename> in the working directory.
 *
 * On a terminal the console is full-screen (tui.c): live status and an
 * events pane above a chat where plain text is a message and /cmd a
 * command. Piped, or with --plain, it is exactly the line console above.
 */
#define _POSIX_C_SOURCE 200809L /* strnlen, localtime_r */

#include <errno.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>
#include <zlib.h>

/* app-level envelope: files travel as
 *   \x03 FILE: <name> \0 <part_idx:u16> <n_parts:u16> <data>
 * (little-endian) split into parts of one station message each; parts
 * arrive in order (FIFO bulk queue).
 *
 * Magic \x04 is the same envelope carrying a DEFLATE stream: the file is
 * compressed once, whole, and the compressed bytes are what get split
 * into parts -- compressing each 3 KB part separately would throw away
 * most of the ratio. A sender keeps \x03 when DEFLATE does not shrink
 * the file.
 *
 * Magics 0x01/0x02 are RETIRED: the same pair with a one-byte part
 * index, whose 255-part cap refused a 68 kB PNG over USB. Do not reuse
 * them.
 *
 * Compression lives here, at the application layer, exactly as Winlink's
 * B2F does it: cport/ stays dependency-free and MCU-portable. An
 * embedded build would swap zlib for miniz or heatshrink; the wire
 * format is plain DEFLATE either way. */
#define FILE_MAGIC_W 0x03
#define FILE_MAGIC_WZ 0x04
#define FILE_IS_MAGIC(m) ((m) == FILE_MAGIC_W || (m) == FILE_MAGIC_WZ)
#define FILE_IS_ZIPPED(m) ((m) == FILE_MAGIC_WZ)
#define FILE_TAG "FILE:"
#define FILE_PART_DATA 3000
#define FILE_MAX_SRC (1 << 19) /* 512 KB source cap before compression */
/* Peer silence past which a bulk transfer probes before committing. Below
 * ctl_tx_rung()'s STALE_S (90 s), so the probe happens BEFORE the first
 * rung of decay rather than after it. */
#define BULK_PROBE_STALE_S 60.0

#include "../cport/src/link.h"
#include "../cport/src/station.h"
#include "../cport/src/tx.h"
#include "../cport/src/rx_stream.h"
#include "../cport/src/usb_proto.h"
#include "usb_host.h"
#include "tui.h"
#include "../cport/src/packets.h"
#include "../cport/src/broadcast.h"
#include "../cport/src/ident.h"

#define FS 12000.0
#define BUSY_WIN 480        /* 40 ms carrier-sense window */
#define BUSY_RATIO 3.0      /* busy when RMS > ratio x tracked noise floor */

static station_t g_st;
static rxs_t *g_rxs[3]; /* one streaming receiver per link mode */
static int g_fd = -1;
static const char *g_name = "station";

static int64_t g_rx_total;          /* samples received = protocol clock */
static double g_busy_acc;           /* running power accumulator */
static int16_t g_busy_ring[BUSY_WIN];
static int g_busy_pos;

static int g_txing;                 /* burst in flight */
/* CALLSIGN BEACON (socket mode; the board's twin is usb_radio_main.c):
 * the identity and timer, a one-shot request (-1 none, else the rung)
 * and whether the transmission in flight is one -- not a station frame,
 * not activity for the ID timer */
static ident_t g_ident;
static int g_ident_req = -1, g_tx_is_id;
static double g_tx_end_t;
static double g_last_snr = -99.0, g_last_cfo;
static int g_rx_ok, g_rx_events;

static int16_t g_frame[600000];
/* streamed bursts: blocks still expected on each mode's receiver */
static int g_burst_left[3], g_burst_miss[3];
/* broadcast (non-ARQ): frames still expected in the current group, and
 * the reassembly buffer. Each group carries its own preamble, so the
 * streaming receiver finds group STARTS unaided -- only the frames after
 * the first need rxs_continue_burst. Note the causal receiver has none of
 * the global-argmax trouble the buffer-based walk has: it commits to a
 * preamble as samples arrive and never sees two at once. */
static int g_bc_left[3];
/* consecutive undecodable blocks that end a broadcast group: the EOS
 * marker rides in a frame, so losing that frame would otherwise leave the
 * receiver walking phantom blocks to the end of the advertised group */
#ifndef BC_MAX_MISS
#define BC_MAX_MISS 4
#endif
static int g_bc_miss[3];
static int g_bc_group = 4;
/* A broadcast payload goes STRAIGHT TO DISK. It used to accumulate in
 * this RAM buffer and be written once at EOS, which silently truncated
 * anything larger than the buffer: a 14162-byte file arrived as "8192
 * bytes" with nothing in the summary hinting that 42% was missing.
 * Streaming also means the open (and any failure) is reported when the
 * broadcast STARTS, not minutes later when it ends.
 *
 * The buffer remains for the text/telemetry path, which is small by
 * nature and is printed rather than stored -- it now says so when it
 * fills. */
/* A broadcast is a TRAIN of transmissions with short gaps between them
 * (the sender yields to carrier sense between turns). Those gaps read as
 * idle, so a station holding a pending reply fires into one -- and its
 * own keying makes it deaf just as the next transmission's preamble goes
 * by. Losing a group's preamble costs the WHOLE group with nothing to
 * repeat it: measured, one 0.8 s reply cost exactly 16 frames on a
 * +20 dB channel, which looked like channel errors and was not.
 *
 * So a station holds off while it is hearing a broadcast. The hold is
 * expressed as "the channel is busy" rather than as a transmit veto, so
 * the link layer does not count the resulting reply timeouts as losses
 * (a timeout on a busy channel is deliberately not a loss) and the rate
 * ladder is left alone. It spans longer than one group so that a lost
 * group does not release it mid-broadcast, and EOS clears it at once. */
#define BC_RX_HOLD_S 12.0
static double g_bc_rx_last = -1e9;

/* NOTE: there is deliberately no listener->sender reception report
 * here. It was implemented and REVERTED after measurement.
 *
 * The idea is sound and the gap is real -- a broadcast at rung 8 while
 * the listener decodes it at +7.7 dB wastes 5x the air. But on a simplex
 * channel the listener has to transmit to report, and transmitting is
 * exactly what stops it hearing. Measured against a baseline that
 * delivered 14162/14162 bytes with 0 frames lost:
 *
 *   reports every group  24 reports/10 turns, 32 lost, rung 8->11
 *   one report per turn  15 reports/16 turns, 28 lost, rung 8->7 (down)
 *
 * The second run is the damning one: rate limiting removed the storm and
 * bought nothing -- same turn count, 28 frames lost for good, and the
 * rung moved DOWN, because the listener's own deafness became losses and
 * the losses made the controller conservative.
 *
 * The root cause is not tuning: the listener infers "the sender paused"
 * from quiet on ITS clock, but it decodes BEHIND the sender (lag of
 * seconds; 11.7 s was measured on a 16-block group). Its reply therefore
 * lands inside the next transmission whatever threshold is chosen, and a
 * window wide enough to absorb the lag costs more air than the rung
 * climb saves.
 *
 * Doing this properly means the SENDER signalling an explicit report
 * slot on the wire -- a flag on the last frame of each turn, so the
 * listener answers a marker instead of inferred silence. That is a frame
 * format change across the Python/C/demoapp twins and the golden
 * vectors, not an app-layer heuristic. Until then a broadcast runs at
 * whatever rung the link last established. */

#define BC_RX_PATH "rx_broadcast.bin"
static FILE *g_bc_file;
static long g_bc_written;
static int g_bc_trunc;
static uint8_t g_bc_asm[8192];
static int g_bc_len, g_bc_frames, g_bc_lost, g_bc_last_seq = -1;
static int g_bc_ptype = -1;   /* descriptor from the SYNC frame */
static int g_bc_rx_group = 4; /* group size, read off the wire */
static int16_t g_bc_air[600000];
static int g_bc_pending;   /* samples queued for transmission */
static int g_bc_sent;

/* ---------------- PHY glue ---------------- */

/* Render a frame or burst through the streaming transmitter.
 *
 * The generator produces the waveform on demand from one 128-sample IFFT
 * tile, so nothing here holds a frame: it is what lets the C port drop
 * tx.c's 4.3 MB g_sig entirely (--gc-sections removes it once
 * tx_build_frame/tx_build_burst are unreferenced). Bit-identical to the
 * frame-at-once path, which cport/tests/test_tx.c asserts. */
static int build_streamed(int rung, const uint8_t *blocks, int pkt_n,
                          int n_blocks, int typ, int resync_every, int fec,
                          int16_t *out, int out_cap)
{
    int total = 0, got, pos = 0;
    txs_t *t = txs_open(ladder_mode(rung), blocks, pkt_n, n_blocks, typ,
                        ladder_mod(rung), ladder_spd(rung), resync_every, fec,
                        &total);

    if (!t || total < 0 || total > out_cap)
        return -1;
    while ((got = txs_pull(t, out + pos, out_cap - pos)) > 0)
        pos += got;
    return pos == total ? pos : -1;
}

static int phy_build(void *ctx, const uint8_t *bits, int n, int typ,
                     int rung, int16_t *out, int out_cap)
{
    (void)ctx;
    /* every link frame on the spreading interleaver (header ver 3) */
    return build_streamed(rung, bits, n, 1, typ, 0, TX_FEC_CC2, out,
                          out_cap);
}

static int phy_build_burst(void *ctx, const uint8_t *blocks, int pkt_n,
                           int n_blocks, int typ, int rung, int resync_every,
                           int16_t *out, int out_cap)
{
    (void)ctx;
    return build_streamed(rung, blocks, pkt_n, n_blocks, typ, resync_every,
                          TX_FEC_CC2, out, out_cap);
}

static int phy_receive_unused(void *ctx, const int16_t *s, int n,
                              uint8_t *b, int *bn, double *snr, double *cfo,
                              int *hc, const int64_t *pl, int pn,
                              int64_t *lo, int *ln)
{
    (void)ctx; (void)s; (void)n; (void)b; (void)bn; (void)snr; (void)cfo;
    (void)hc; (void)pl; (void)pn; (void)lo; (void)ln;
    return -1; /* the app decodes via the streaming receiver instead */
}

/* Is this decoded packet part of a streamed burst? Reads the link
 * layer's marker (bit 7 of the burst sub-header's index byte); the PHY
 * itself never looks inside a payload. */
static int frame_is_streamed(const uint8_t *bits, int nbits, int *ack_req)
{
    /* the station's reading: with addressing a source byte precedes the
     * sub-header, and a source id >= 128 at the old offset would look
     * like the marker */
    return station_frame_streamed(&g_st, bits, nbits, ack_req);
}

/* ---------------- helpers ---------------- */

static double now_t(void)
{
    return (double)g_rx_total / FS;
}

static const char *tstamp(void)
{
    static char buf[16];
    time_t t = time(0);
    struct tm tm;
    localtime_r(&t, &tm);
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", tm.tm_hour, tm.tm_min,
             tm.tm_sec);
    return buf;
}

/* printf that files what it prints under a full-screen kind (tui.h: the
 * chat or the events pane, and a colour). In plain mode it IS printf, byte
 * for byte -- scripts parse that output. */
static void tprintf(int kind, const char *fmt, ...)
    __attribute__((format(printf, 2, 3)));
static void tprintf(int kind, const char *fmt, ...)
{
    va_list ap;
    tui_kind(kind);
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    tui_kind(TUI_SYS);
}

static void tui_help(void);   /* the full-screen keys, ahead of `help` */

/* link.c reports -99.0 dB for "no measurement": ctl_filtered_snr returns
 * it once every sample has aged past SNR_MAX_AGE_S (60 s), and
 * peer_report_db sits there until the peer has reported at all.  Printed
 * as a number it reads like a dead link -- an idle board with a healthy
 * peer record showed "SNR -99.0 dB" -- so say what it means instead. */
static const char *snr_str(char *buf, size_t n, double db, const char *none)
{
    if (db <= -90.0)
        snprintf(buf, n, "%s", none);
    else
        snprintf(buf, n, "%+.1f dB", db);
    return buf;
}

/* Die temperature from the board's own sensor, or "n/a": the status
 * frame carries UP_TEMP_NONE when there is no reading, and 0 C is a
 * real temperature that must not stand in for a missing one. */
/* The headline rung: what the next frame would go out at. `last tx` is
 * appended only when it differs -- that gap is the whole point of the
 * field. A station idle overnight showed "rung 12" from a transmission
 * hours earlier and then sent at rung 0; now it reads
 * "rung 0 (last tx 12)". */
static const char *rung_str(char *buf, size_t n, int now, int last)
{
    char nb[16], lb[16];
    if (now < 0) snprintf(nb, sizeof(nb), "none yet");
    else snprintf(nb, sizeof(nb), "%d", now);
    if (last == now || last < 0)
        snprintf(buf, n, "rung %s", nb);
    else {
        snprintf(lb, sizeof(lb), "%d", last);
        snprintf(buf, n, "rung %s (last tx %s)", nb, lb);
    }
    return buf;
}

/* the transmit-rung cap, or "none" when the peer has reported no
 * measurement for it to be computed from */
static const char *cap_str(char *buf, size_t n, int cap)
{
    if (cap < 0)
        snprintf(buf, n, "none");
    else
        snprintf(buf, n, "%d", cap);
    return buf;
}

/* The status frame's channel byte (UP_CHAN_*) as one word, most
 * important first: our own key, a frame being received, a carrier.
 * 0 is a firmware that does not report it -- it was always 0 and read
 * as "idle" for good, which is what this replaced. `tui` adds markup. */
static const char *chan_word(int c, int tui)
{
    if (!(c & UP_CHAN_VALID))
        return tui ? TUI_L "not reported" : "not-reported";
    if (c & UP_CHAN_TX)
        return tui ? TUI_E "TRANSMITTING" : "TRANSMITTING";
    if (c & UP_CHAN_RX)
        return tui ? TUI_W "RECEIVING" : "RECEIVING";
    if (c & UP_CHAN_CARRIER)
        return tui ? TUI_W "BUSY" : "BUSY";
    return tui ? TUI_G "idle" : "idle";
}

static const char *temp_str(char *buf, size_t n, int q8)
{
    if (q8 == UP_TEMP_NONE)
        snprintf(buf, n, "n/a");
    else
        snprintf(buf, n, "%.1f C", q8 / 256.0);
    return buf;
}

/* Same defect one field to the right: link.c stamps "never happened" as
 * -1e9, so a station that has heard nothing reports an age of a billion
 * seconds.  The staleness TESTS already ask whether it ever happened;
 * only the display did the arithmetic anyway. */
static const char *age_str(char *buf, size_t n, double age_s)
{
    if (age_s >= 1e8)
        snprintf(buf, n, "never");
    else
        snprintf(buf, n, "%.0fs", age_s);
    return buf;
}

/* Open the broadcast sink once the descriptor says the payload is
 * opaque. Anything already buffered (frames that arrived before the
 * SYNC) is flushed into it first. */
static void bc_sink_open(void)
{
    if (g_bc_file || g_bc_ptype != BC_PT_OPAQUE)
        return;
    g_bc_file = fopen(BC_RX_PATH, "wb");
    if (!g_bc_file) {
        tprintf(TUI_ERR, "\n%s [%s] broadcast: cannot open %s for writing: %s\n> ",
               tstamp(), g_name, BC_RX_PATH, strerror(errno));
        fflush(stdout);
        return;
    }
    if (g_bc_len > 0) {
        fwrite(g_bc_asm, 1, (size_t)g_bc_len, g_bc_file);
        g_bc_written += g_bc_len;
        g_bc_len = 0;
    }
}

static double g_noise_floor = 1e9; /* min-tracking RMS^2 EWMA */
static double g_busy_since = -1.0; /* protocol time the busy run started */

/* Longer than any single transmission (the longest frame is EXTREME with a
 * 27-byte payload, 38 s), so energy that outlasts it cannot be a frame. */
#define CS_REBASE_S 60.0

static int channel_busy(void)
{
    double p = g_busy_acc / BUSY_WIN;
    double now = now_t();
    int busy;
    /* noise floor: fast to drop, slow to rise -- adapts to whatever the
     * channel's quiet level is (carrier sense must be relative; frames
     * below the noise floor are invisible to energy detection anyway) */
    if (p < g_noise_floor)
        g_noise_floor = p;
    else
        g_noise_floor *= 1.0005;
    if (g_noise_floor < 25.0)
        g_noise_floor = 25.0;
    busy = p > BUSY_RATIO * BUSY_RATIO * g_noise_floor;

    /* A step rise in channel noise (an operator dropping the SNR, a band
     * opening) would otherwise take minutes to track: the floor drops
     * instantly but climbs only 0.05% per block, so carrier sense reads
     * BUSY and the station transmits nothing -- measured at 82 s of dead
     * air after a +20 -> -17 dB step, with no losses counted either
     * (a timeout on a busy channel is deliberately not a loss). No real
     * transmission outlasts one frame, so sustained energy beyond that
     * IS the new floor: re-baseline onto it. */
    if (!busy)
        g_busy_since = -1.0;
    else if (g_busy_since < 0.0)
        g_busy_since = now;
    else if (now - g_busy_since > CS_REBASE_S) {
        g_noise_floor = p;
        g_busy_since = -1.0;
        busy = 0;
    }
    return busy;
}

static void note_busy(const int16_t *s, int n)
{
    int i;
    for (i = 0; i < n; i++) {
        int16_t old = g_busy_ring[g_busy_pos];
        g_busy_acc += (double)s[i] * s[i] - (double)old * old;
        g_busy_ring[g_busy_pos] = s[i];
        g_busy_pos = (g_busy_pos + 1) % BUSY_WIN;
    }
}

static int g_debug; /* diag event printing on/off */

static void diag_print(void *ctx, int ev, int a, int b, int c, int d,
                       double t)
{
    (void)ctx;
    if (!g_debug)
        return;
    tui_kind(TUI_DEBUG);
    printf("%s [%s] dbg t=%.1f %-12s", tstamp(), g_name, t,
           station_diag_name(ev));
    switch (ev) {
    case ST_EV_TX:
        printf(" rung=%d typ=%d flags=%d len=%dB", a, b, c, d);
        break;
    case ST_EV_RX:
        printf(" flags=%d seq=%d ack=%d snr=%.1fdB", a, b, c, d / 10.0);
        break;
    case ST_EV_TIMEOUT:
        printf(" losses=%d rung=%d%s", a, b,
               a >= 4 ? "  << forces rung 0" : (a >= 2 ? "  << rung -2" : ""));
        break;
    case ST_EV_RUNG: {
        link_diag_t ld;
        char pb[32], rb[16], cb[16], fb[16];
        ctl_diag(&g_st.ctl, t, &ld);
        printf(" %s -> %d (losses=%d cap=%s peer_req=%d peer_snr=%s "
               "req_age=%s)",
               a < 0 ? "none" : (snprintf(fb, sizeof(fb), "%d", a), fb),
               b, c,
               cap_str(cb, sizeof(cb), d), ld.peer_req,
               snr_str(pb, sizeof(pb), ld.peer_report_db, "not reported"),
               age_str(rb, sizeof(rb), ld.req_age_s));
        break;
    }
    case ST_EV_BURST_ENGAGE:
        printf(" nfrags=%d frag_size=%dB id=%d", a, b, c);
        break;
    case ST_EV_BURST_FRAG:
        printf(" idx=%d ack_req=%d window_left=%d", a, b, c);
        break;
    case ST_EV_BURST_ACKTX:
        printf(" id=%d bitmap=%dB", a, b);
        break;
    case ST_EV_BURST_ACKRX:
        printf(" acked=%d/%d", a, b);
        break;
    case ST_EV_BURST_DONE:
        printf(" side=%s id=%d", a ? "rx" : "tx", b);
        break;
    default:
        printf(" a=%d b=%d c=%d d=%d", a, b, c, d);
    }
    printf("\n");
    tui_kind(TUI_SYS);
    fflush(stdout);
}

static void show_status(void)
{
    printf("--- %s @ t=%.1f s (audio clock)\n", g_name, now_t());
    {
        char sb[32];
        printf("  channel: %s   last frame: SNR %s, CFO %+.1f Hz\n",
               channel_busy() ? "BUSY" : "idle",
               snr_str(sb, sizeof(sb), g_last_snr, "-- (none decoded yet)"),
               g_last_cfo);
    }
    printf("  carrier sense: rms^2 %.0f, noise floor %.0f (%.1f dB over "
           "floor, busy above %.1f dB)\n",
           g_busy_acc / BUSY_WIN, g_noise_floor,
           10.0 * log10((g_busy_acc / BUSY_WIN) / g_noise_floor + 1e-9),
           20.0 * log10(BUSY_RATIO));
    printf("  tx rung %d (%s %.0f bit/s)   peer requests rung %d\n",
           g_st.stats.last_rung,
           g_st.stats.last_rung >= 0 ? "ladder" : "-",
           g_st.stats.last_rung >= 0 ? ladder_rate(g_st.stats.last_rung) : 0.0,
           g_st.ctl.peer_req);
    printf("  queues: ctl %d, inter %d, bulk %d, pending=%d   "
           "delivered %d msgs\n",
           g_st.qcount[0], g_st.qcount[1], g_st.qcount[2],
           g_st.pending.active, g_st.delivered_n);
    printf("  message store: %d/%d slots live, peak %d, refused %d\n",
           g_st.pool_used, ST_POOL_SLOTS, station_pool_peak(),
           station_pool_refused());
    {
        link_diag_t ld;
        char pb[32], mb[32], rb[16], xb[16], cb[16];
        ctl_diag(&g_st.ctl, now_t(), &ld);
        printf("  link ctl: rung=%d cap=%s peer_req=%d my_req=%d "
               "losses=%d\n"
               "            peer_snr=%s my_snr=%s "
               "req_age=%s rx_age=%s offset=%.1fdB\n",
               ld.rung, cap_str(cb, sizeof(cb), ld.cap), ld.peer_req,
               ld.my_req, ld.losses,
               snr_str(pb, sizeof(pb), ld.peer_report_db, "not reported"),
               snr_str(mb, sizeof(mb), ld.filtered_snr, "none in 60 s"),
               age_str(rb, sizeof(rb), ld.req_age_s),
               age_str(xb, sizeof(xb), ld.rx_age_s), ld.offset_db);
    }
}

static void show_stats(void)
{
    printf("--- %s stats: tx %d, rx %d, retransmissions %d, timeouts %d, "
           "dropped %d, rx events %d (%d decoded)\n",
           g_name, g_st.stats.tx_frames, g_st.stats.rx_frames,
           g_st.stats.retransmissions, g_st.stats.timeouts,
           g_st.stats.dropped, g_rx_events, g_rx_ok);
}

static struct {
    char path[300];
    int next_part, n_parts, total, out_total, zipped;
    int air, part_air;   /* message bytes so far, and part 1's (envelope
                          * included: what the station's progress counts) */
    double t0;           /* when its first byte arrived (the rate) */
    z_stream z;
    FILE *f;
} g_rxfile;

/* feed one part through the inflater, writing whatever comes out.
 * Returns 1 at end of stream, 0 mid-stream, -1 on a corrupt stream. */
static int inflate_part(const uint8_t *in, int n)
{
    unsigned char out[16384];
    int rc = Z_OK;

    g_rxfile.z.next_in = (Bytef *)in;
    g_rxfile.z.avail_in = (uInt)n;
    do {
        size_t got;
        g_rxfile.z.next_out = out;
        g_rxfile.z.avail_out = (uInt)sizeof(out);
        rc = inflate(&g_rxfile.z, Z_NO_FLUSH);
        if (rc != Z_OK && rc != Z_STREAM_END && rc != Z_BUF_ERROR)
            return -1;
        got = sizeof(out) - g_rxfile.z.avail_out;
        if (got && fwrite(out, 1, got, g_rxfile.f) != got)
            return -1;
        g_rxfile.out_total += (int)got;
        if (rc == Z_BUF_ERROR)
            break; /* no progress possible: needs more input */
    } while (g_rxfile.z.avail_out == 0);
    return rc == Z_STREAM_END ? 1 : 0;
}

/* ---- transfer view (both modes) --------------------------------------
 * What the operator sees of a file in flight comes from the station's own
 * DELIVERY report: counters of bulk messages the peer acknowledged WHOLE
 * and of ones given up on (u16, wrapping -- the status frame's bulk_acked
 * / bulk_dropped, station.stats in socket mode), and the progress of the
 * bulk message in flight each way. The queue depth cannot say it: it
 * drops when a message STARTS transmitting, so "all parts handed to the
 * board" was the last word a sender ever got. The console keeps a FIFO of
 * the bulk messages it submitted, tagged with the file part each carries,
 * and retires them in order as the counters move -- the station sends its
 * bulk queue in order, one message at a time. */
static double mono_s(void);

#define XQ_MAX 4096
static struct {
    int fid[XQ_MAX], part[XQ_MAX], len[XQ_MAX];   /* part -1: not a file */
    int head, n;
} g_xq;

static struct {
    int id, active, n_parts, parts_done;
    int abandon;             /* a part was dropped: stop handing the rest */
    long air, air_done, size;
    char name[256];
    double t0;
} g_xtx;

static struct {
    int known;               /* -1 no report yet, 1 reported */
    int valid;               /* counters baselined */
    unsigned acked, dropped;
    int tx_done, tx_len, rx_done, rx_len;
    double rx_t0, rx_tch;    /* inbound: first byte, last change */
} g_xs = { -1, 0, 0, 0, 0, 0, 0, 0, 0.0, 0.0 };

static void xfer_submitted(int part, int len)
{
    int i;
    if (g_xq.n >= XQ_MAX)
        return;              /* untracked: only the view degrades */
    i = (g_xq.head + g_xq.n) % XQ_MAX;
    g_xq.fid[i] = part >= 0 ? g_xtx.id : 0;
    g_xq.part[i] = part;
    g_xq.len[i] = len;
    g_xq.n++;
}

static void xfer_file_start(const char *name, long size, long air,
                            int n_parts)
{
    g_xtx.id++;
    g_xtx.active = 1;
    g_xtx.abandon = 0;
    g_xtx.n_parts = n_parts;
    g_xtx.parts_done = 0;
    g_xtx.air = air;
    g_xtx.air_done = 0;
    g_xtx.size = size;
    snprintf(g_xtx.name, sizeof(g_xtx.name), "%s", name);
    g_xtx.t0 = mono_s();
}

static void fmt_bytes(char *b, size_t n, long v)
{
    if (v < 10000)
        snprintf(b, n, "%ld B", v);
    else
        snprintf(b, n, "%.1f kB", (double)v / 1000.0);
}

static void fmt_dur(char *b, size_t n, double s)
{
    long t = (long)(s + 0.5);
    if (t >= 3600)
        snprintf(b, n, "%ld:%02ld:%02ld", t / 3600, t / 60 % 60, t % 60);
    else
        snprintf(b, n, "%ld:%02ld", t / 60, t % 60);
}

/* "3.2/11.8 kB" or "812/3200 B": one unit, so a status line stays short */
static void fmt_pair(char *b, size_t n, long done, long total, int approx)
{
    if (total < 10000)
        snprintf(b, n, "%ld/%s%ld B", done, approx ? "~" : "", total);
    else
        snprintf(b, n, "%.1f/%s%.1f kB", (double)done / 1000.0,
                 approx ? "~" : "", (double)total / 1000.0);
}

/* The columns a file name gets in the full-screen view. The status
 * panel is rebuilt every tick, so its names follow the screen: a third of
 * its width, 16 to 48. A chat or event line is text once printed and
 * cannot follow a later resize, so its names get a fixed budget. */
#define LINE_NAME_COLS 32
static int name_cols(void)
{
    int w = tui_cols() / 3;
    return w < 16 ? 16 : w > 48 ? 48 : w;
}

/* A long file name, shortened to `max` columns for the full-screen view:
 * its head and its tail -- the extension and a little of the stem before
 * it -- around an ellipsis (U+2026; '~' where the locale cannot draw
 * it). At 24 columns
 * "baofeng_rx_frontend_revision_3_final.kicad_sch" becomes
 * "baofeng_rx" ELLIPSIS "nal.kicad_sch". Cut between UTF-8 characters,
 * counted one column each. A name that fits, and every name in plain
 * mode, comes back as it is: piped output stays byte-identical. `out`
 * needs 4 bytes a column of name_cols(), plus the ellipsis: 200 do. */
static const char *short_name(char *out, size_t n, const char *name,
                              int max)
{
    int start[256], nc = 0, i, avail, ext = -1, tail, head;
    int len = (int)strlen(name);
    const char *ell = MB_CUR_MAX > 1 ? "\xe2\x80\xa6" : "~";
    if (!tui_active())
        return name;
    for (i = 0; i < len && nc < 256; i++)
        if (((unsigned char)name[i] & 0xC0) != 0x80)
            start[nc++] = i;
    if (nc <= max || i < len)
        return name;
    avail = max - 1;
    for (i = nc - 1; i > 0 && nc - i <= 12; i--)
        if (name[start[i]] == '.') {
            ext = i;
            break;
        }
    if (ext > 0 && nc - ext <= avail / 2)
        tail = (nc - ext) + (avail - (nc - ext)) / 4;
    else
        tail = avail / 3;
    head = avail - tail;
    snprintf(out, n, "%.*s%s%s", start[head], name, ell,
             name + start[nc - tail]);
    return out;
}

static void xfer_fail(const char *why)
{
    char d[24], nm[300];
    fmt_dur(d, sizeof(d), mono_s() - g_xtx.t0);
    tprintf(TUI_ERR, "\n%s [%s] file '%s' NOT delivered: %s (%d of %d "
            "part%s acknowledged, %s)\n> ", tstamp(), g_name,
            short_name(nm, sizeof(nm), g_xtx.name, LINE_NAME_COLS),
            why, g_xtx.parts_done, g_xtx.n_parts,
            g_xtx.n_parts == 1 ? "" : "s", d);
    fflush(stdout);
    g_xtx.active = 0;
    g_xtx.abandon = 1;
}

/* the oldest bulk message of ours was acknowledged (ok) or dropped */
static void xfer_retire(int ok)
{
    int i = g_xq.head, fid, part, len;
    double dt;
    char s1[24], s2[24], s3[24], d[24], nm[300];

    if (!g_xq.n)
        return;
    fid = g_xq.fid[i];
    part = g_xq.part[i];
    len = g_xq.len[i];
    g_xq.head = (i + 1) % XQ_MAX;
    g_xq.n--;
    if (part < 0 || fid != g_xtx.id || !g_xtx.active)
        return;
    if (!ok) {
        char why[96];
        snprintf(why, sizeof(why), "part %d/%d was given up on at the "
                 "retransmission limit", part + 1, g_xtx.n_parts);
        xfer_fail(why);
        return;
    }
    g_xtx.parts_done++;
    g_xtx.air_done += len;
    dt = mono_s() - g_xtx.t0;
    fmt_bytes(s1, sizeof(s1), g_xtx.air_done);
    fmt_bytes(s2, sizeof(s2), g_xtx.air);
    tprintf(TUI_EVENT, "\n%s [%s] >> file '%s': part %d/%d delivered (%s "
            "of %s on air, %.0f B/s)\n> ", tstamp(), g_name,
            short_name(nm, sizeof(nm), g_xtx.name, LINE_NAME_COLS),
            part + 1, g_xtx.n_parts, s1, s2,
            dt > 0 ? (double)g_xtx.air_done / dt : 0.0);
    if (g_xtx.parts_done >= g_xtx.n_parts) {
        fmt_bytes(s3, sizeof(s3), g_xtx.size);
        fmt_dur(d, sizeof(d), dt);
        tprintf(TUI_TX, "\n%s [%s] >> file '%s' delivered: %s in %d "
                "part%s, %s on air, %s (%.0f B/s)\n> ", tstamp(), g_name,
                short_name(nm, sizeof(nm), g_xtx.name, LINE_NAME_COLS), s3,
                g_xtx.n_parts,
                g_xtx.n_parts == 1 ? "" : "s", s2, d,
                dt > 0 ? (double)g_xtx.air / dt : 0.0);
        g_xtx.active = 0;
    }
    fflush(stdout);
}

/* one delivery report: from each status frame (USB) or each loop pass
 * over the local station (socket mode) */
static void xfer_report(unsigned acked, unsigned dropped,
                        int txd, int txl, int rxd, int rxl)
{
    unsigned da, dd;
    double now = mono_s();

    g_xs.known = 1;
    if (rxd != g_xs.rx_done) {
        if (g_xs.rx_done == 0 && !g_rxfile.f)
            g_xs.rx_t0 = now;          /* a new inbound transfer */
        g_xs.rx_tch = now;
    }
    g_xs.tx_done = txd;
    g_xs.tx_len = txl;
    g_xs.rx_done = rxd;
    g_xs.rx_len = rxl;
    if (!g_xs.valid) {
        g_xs.valid = 1;
        g_xs.acked = acked;
        g_xs.dropped = dropped;
        return;
    }
    da = (acked - g_xs.acked) & 0xFFFFu;
    dd = (dropped - g_xs.dropped) & 0xFFFFu;
    g_xs.acked = acked;
    g_xs.dropped = dropped;
    if (da >= 0x8000u || dd >= 0x8000u) {
        /* the counters went BACK: the station was re-initialised, and
         * what it held of ours with it */
        g_xq.n = 0;
        if (g_xtx.active)
            xfer_fail("the board's station restarted");
        return;
    }
    /* an ack and a drop cannot both land in one report's interval --
     * either takes a message's air time -- so the order is moot */
    while (da-- > 0)
        xfer_retire(1);
    while (dd-- > 0)
        xfer_retire(0);
}

/* ---- chat delivery marks (full-screen view) --------------------------
 * Every chat message we send shows a mark after its time that moves like
 * a messenger's ticks: queued -> on the air -> delivered / failed (tui.h
 * TUI_MS_*). Same source as the transfer view, one class over: the
 * station's counters of INTERACTIVE messages the peer acknowledged whole
 * and of ones given up on (the status frame's inter_acked /
 * inter_dropped, station.stats in socket mode), retired against a FIFO of
 * what we submitted -- the station sends each class in queue order, one
 * message at a time -- and, before that, its interactive queue depth,
 * which drops when a message STARTS transmitting. Plain mode prints
 * nothing new: scripts parse its output. */
#define MQ_MAX 64            /* the station queues 8 a class; plenty */
#define MQ_SETTLE_S 1.0      /* a status frame can predate our submit */
static struct {
    int id[MQ_MAX], mark[MQ_MAX];   /* tui ids, oldest first */
    double t[MQ_MAX];               /* when each was submitted */
    int head, n;
    int valid;                      /* counters baselined */
    unsigned acked, dropped;
} g_mq;

static void mq_set(int k, int mark)          /* k-th oldest */
{
    int i = (g_mq.head + k) % MQ_MAX;
    if (g_mq.mark[i] != mark) {
        g_mq.mark[i] = mark;
        tui_msg_state(g_mq.id[i], mark);
    }
}

/* a chat message went to the station; id from tui_msg (0: no view) */
static void mq_submitted(int id)
{
    int i;
    if (id <= 0 || g_mq.n >= MQ_MAX)
        return;              /* untracked: its mark just stays put */
    i = (g_mq.head + g_mq.n) % MQ_MAX;
    g_mq.id[i] = id;
    g_mq.mark[i] = TUI_MS_QUEUED;
    g_mq.t[i] = mono_s();
    g_mq.n++;
}

static void mq_retire(int mark)
{
    if (!g_mq.n)
        return;
    mq_set(0, mark);
    g_mq.head = (g_mq.head + 1) % MQ_MAX;
    g_mq.n--;
}

/* the board refused a submit (EVT_LOG "submit refused: ..."). It handles
 * commands in order and answers at once, so it is our newest one. */
static void mq_refused(void)
{
    if (!g_mq.n)
        return;
    mq_set(g_mq.n - 1, TUI_MS_FAILED);
    g_mq.n--;
}

/* one report; `q` = the station's interactive queue depth */
static void mq_report(unsigned acked, unsigned dropped, int q)
{
    int k, left;
    double now = mono_s();
    if (!g_mq.valid) {
        g_mq.valid = 1;
        g_mq.acked = acked;
        g_mq.dropped = dropped;
    } else {
        unsigned da = (acked - g_mq.acked) & 0xFFFFu;
        unsigned dd = (dropped - g_mq.dropped) & 0xFFFFu;
        g_mq.acked = acked;
        g_mq.dropped = dropped;
        if (da >= 0x8000u || dd >= 0x8000u) {
            /* the counters went BACK: the station restarted, and
             * what it held of ours with it */
            while (g_mq.n)
                mq_retire(TUI_MS_FAILED);
            return;
        }
        /* an ack and a drop take a message's air time each, so one
         * report's interval does not hold both: the order is moot */
        while (da-- > 0)
            mq_retire(TUI_MS_DELIVERED);
        while (dd-- > 0)
            mq_retire(TUI_MS_FAILED);
    }
    /* the oldest n - q of ours have left the queue: on the air */
    left = g_mq.n - (q > 0 ? q : 0);
    for (k = 0; k < left; k++) {
        int i = (g_mq.head + k) % MQ_MAX;
        if (g_mq.mark[i] == TUI_MS_QUEUED && now - g_mq.t[i] >= MQ_SETTLE_S)
            mq_set(k, TUI_MS_SENDING);
    }
}

/* station addressing: who sent what is being delivered (0 = none) */
static int g_rx_from;
static void rx_who(char *who, size_t n, int from);
static int decl_ident(int id, char *call, char *qth);
static int addressing_off(void);

static void store_file(const uint8_t *msg, int len, int zipped)
{
    char nm[300];
    const char *name = (const char *)msg + 1 + strlen(FILE_TAG);
    const uint8_t *meta;
    int name_len, data_len, part, n_parts;

    name_len = (int)strnlen(name, (size_t)(len - 1 - (int)strlen(FILE_TAG)));
    meta = (const uint8_t *)name + name_len + 1;
    data_len = len - (int)(meta + 4 - msg);
    if (data_len < 0) {
        tprintf(TUI_ERR, "\n%s [%s] << malformed file envelope\n> ", tstamp(), g_name);
        return;
    }
    part = meta[0] | (meta[1] << 8);
    n_parts = meta[2] | (meta[3] << 8);
    /* basename only -- no path traversal from the peer */
    {
        const char *slash = strrchr(name, '/');
        if (slash)
            name = slash + 1;
    }

    if (part == 0) {
        if (g_rxfile.f)
            fclose(g_rxfile.f);
        snprintf(g_rxfile.path, sizeof(g_rxfile.path), "rx_%s",
                 name[0] ? name : "unnamed");
        g_rxfile.f = fopen(g_rxfile.path, "wb");
        g_rxfile.next_part = 0;
        g_rxfile.n_parts = n_parts;
        g_rxfile.total = 0;
        g_rxfile.out_total = 0;
        g_rxfile.air = 0;
        g_rxfile.part_air = len;
        g_rxfile.t0 = g_xs.rx_t0 > 0 ? g_xs.rx_t0 : mono_s();
        if (g_rxfile.zipped)
            inflateEnd(&g_rxfile.z); /* a dropped transfer left one open */
        g_rxfile.zipped = zipped;
        if (zipped) {
            memset(&g_rxfile.z, 0, sizeof(g_rxfile.z));
            if (inflateInit(&g_rxfile.z) != Z_OK) {
                tprintf(TUI_ERR, "\n%s [%s] << file '%s': inflateInit failed\n> ",
                       tstamp(), g_name,
                       short_name(nm, sizeof(nm), name, LINE_NAME_COLS));
                fclose(g_rxfile.f);
                g_rxfile.f = 0;
                g_rxfile.zipped = 0;
                return;
            }
        }
        if (!g_rxfile.f) {
            tprintf(TUI_ERR, "\n%s [%s] << file '%s': cannot write %s\n> ", tstamp(),
                   g_name, short_name(nm, sizeof(nm), name, LINE_NAME_COLS),
                   g_rxfile.path);
            return;
        }
        if (n_parts > 1) {
            char est[24];
            fmt_bytes(est, sizeof(est), (long)len * n_parts);
            tprintf(TUI_RX, "\n%s [%s] << receiving file '%s': %d parts, "
                    "about %s on air\n> ", tstamp(), g_name, name, n_parts,
                    est);
        }
    }
    if (!g_rxfile.f || part != g_rxfile.next_part
        || n_parts != g_rxfile.n_parts) {
        tprintf(TUI_ERR, "\n%s [%s] << file '%s': part %d/%d out of order, "
               "transfer dropped\n> ", tstamp(), g_name,
               short_name(nm, sizeof(nm), name, LINE_NAME_COLS), part + 1,
               n_parts);
        if (g_rxfile.f) {
            fclose(g_rxfile.f);
            g_rxfile.f = 0;
        }
        return;
    }

    if (g_rxfile.zipped) {
        int rc = inflate_part(meta + 4, data_len);
        if (rc < 0) {
            tprintf(TUI_ERR, "\n%s [%s] << file '%s': corrupt compressed stream, "
                   "transfer dropped\n> ", tstamp(), g_name,
                   short_name(nm, sizeof(nm), name, LINE_NAME_COLS));
            inflateEnd(&g_rxfile.z);
            g_rxfile.zipped = 0;
            fclose(g_rxfile.f);
            g_rxfile.f = 0;
            return;
        }
    } else {
        fwrite(meta + 4, 1, (size_t)data_len, g_rxfile.f);
        g_rxfile.out_total += data_len;
    }
    g_rxfile.total += data_len;
    g_rxfile.air += len;
    g_rxfile.next_part++;
    /* every part, the last included: the "stored" line below is the
     * file's verdict, not a stand-in for its last part */
    tprintf(TUI_EVENT, "\n%s [%s] << file '%s': part %d/%d (%d bytes so far)\n> ",
           tstamp(), g_name,
           short_name(nm, sizeof(nm), name, LINE_NAME_COLS), part + 1,
           n_parts,
           g_rxfile.out_total);
    if (g_rxfile.next_part >= g_rxfile.n_parts) {
        if (g_rxfile.zipped) {
            inflateEnd(&g_rxfile.z);
            g_rxfile.zipped = 0;
        }
        fclose(g_rxfile.f);
        g_rxfile.f = 0;
        if (g_rxfile.total != g_rxfile.out_total)
            tprintf(TUI_RX, "\n%s [%s] << file '%s' (%d bytes, %d parts, %d B on "
                   "air = %.2fx compression) stored as %s\n> ", tstamp(),
                   g_name, short_name(nm, sizeof(nm), name, LINE_NAME_COLS),
                   g_rxfile.out_total, n_parts,
                   g_rxfile.total,
                   (double)g_rxfile.out_total / (double)g_rxfile.total,
                   g_rxfile.path);
        else
            tprintf(TUI_RX, "\n%s [%s] << file '%s' (%d bytes, %d parts) stored as "
                   "%s\n> ", tstamp(), g_name,
                   short_name(nm, sizeof(nm), name, LINE_NAME_COLS),
                   g_rxfile.out_total,
                   n_parts, g_rxfile.path);
        if (g_rx_from)
            tprintf(TUI_RX, "%s [%s]    (from station %d)\n> ", tstamp(), g_name,
                   g_rx_from);
        g_xs.rx_t0 = 0;
    }
}

static void handle_delivered(int before)
{
    int i;
    for (i = before; i < g_st.delivered_n; i++) {
        const uint8_t *m = station_delivered(&g_st, i);
        int len = g_st.delivered_len[i];
        g_rx_from = station_delivered_src(&g_st, i);
        if (len > 1 + (int)strlen(FILE_TAG)
            && FILE_IS_MAGIC(m[0])
            && !memcmp(m + 1, FILE_TAG, strlen(FILE_TAG))) {
            store_file(m, len, FILE_IS_ZIPPED(m[0]));
        } else if (tui_active()) {
            char who[32];
            rx_who(who, sizeof(who), g_rx_from);
            tui_msg(TUI_RXMSG, who, m, len, TUI_MS_NONE);
        } else {
            if (g_rx_from)
                printf("\n%s [%s] << message from %d (%d bytes): ",
                       tstamp(), g_name, g_rx_from, len);
            else
                printf("\n%s [%s] << message (%d bytes): ", tstamp(),
                       g_name, len);
            fwrite(m, 1, (size_t)(len < 120 ? len : 120), stdout);
            printf("\n> ");
        }
        fflush(stdout);
    }
    /* Everything up to delivered_n has now been handled, so release it
     * immediately. Waiting for the log to fill first (which is what this
     * did) held every delivered payload in the message store until the
     * 16th message arrived -- harmless when each entry was its own
     * static array, wasteful now that they share slots. */
    station_delivered_reset(&g_st);
}


/* ---------------- USB modem mode ----------------
 *
 * `ofdm_console --usb [serial]` attaches to a BOARD instead of a
 * virtual channel. The difference is architectural, not cosmetic: a
 * socket device carries 12 kHz audio and this process runs the whole
 * PHY+station stack; a board already runs that stack in firmware and
 * speaks the message-level usb_proto (submit / message / status /
 * diag). So USB mode is a terminal onto a station that lives on the
 * other end of a cable -- the same commands, none of the DSP.
 *
 * What it shares with socket mode byte for byte is the FILE ENVELOPE
 * (magic FILE: name NUL part n_parts data, magic 2 = whole-file
 * DEFLATE), so files cross between any mix of consoles and boards.
 * Two board limits are respected: messages cap at ST_MSG_MAX (256 on
 * the boards, against this app's 4096), and with 12 pool slots a file
 * is PACED against the q_bulk depth the board reports twice a second
 * rather than dumped into the queue. */

/* The board tells us its ST_MSG_MAX in the INFO reply (3328 on the
 * radio firmware). Until that reply arrives the console assumes 256.
 * Once the capability handshake has run, the PEER's limit applies too:
 * a part the receiver cannot hold is refused there, not here. */
#define USB_MSG_CAP 3328         /* buffer size: the largest we handle
                                  * (the radio boards' ST_MSG_MAX; run 3
                                  * of the throughput measurement split
                                  * at 2048 because this cap lagged the
                                  * boards -- the INFO value is only as
                                  * useful as the buffer behind it) */
/* ---------------- callsign beacon: what was heard (both modes) ------ */
#define HEARD_MAX 16
static struct {
    char call[BEACON_CALL_MAX + 1], qth[7];
    double snr_db;
    int rung, count;
    char when[16];
    double t;                        /* mono_s() of the last one */
} g_heard[HEARD_MAX];
static int g_heard_n;

/* ---- where the peer is: Maidenhead locators -> distance, bearing -----
 * The beacon carries the far station's locator; with ours known the
 * console says how far and which way. Ours: socket mode holds it
 * (g_ident), a board reports it only in its config line, so USB mode
 * learns it from that line (a silent query at attach, and every SET). */
static char g_my_call[BEACON_CALL_MAX + 1], g_my_qth[7];

/* The label on our own chat lines: our callsign once one is set -- the
 * peer's lines carry ITS callsign, so "2400: Hi!" beside "RU9AE2: Hi!"
 * named one side by a serial prefix -- else the console's name. Full
 * screen only: piped output keeps g_name, byte for byte. */
static const char *own_label(void)
{
    static char call[BEACON_CALL_MAX + 1];
    char qth[7];
    if (g_my_call[0])
        return g_my_call;            /* a board: learned from its config */
    if (ident_text(&g_ident, call, qth) == 0)
        return call;                 /* socket mode holds its own */
    return g_name;
}

static int loc_upper(int c)
{
    return c >= 'a' && c <= 'z' ? c - 'a' + 'A' : c;
}

/* the centre of a 6-character locator's subsquare; -1 if malformed */
static int loc_ll(const char *l, double *lat, double *lon)
{
    int a, b, c, d, e, f;
    if (strlen(l) < 6)
        return -1;
    a = loc_upper(l[0]) - 'A';
    b = loc_upper(l[1]) - 'A';
    c = l[2] - '0';
    d = l[3] - '0';
    e = loc_upper(l[4]) - 'A';
    f = loc_upper(l[5]) - 'A';
    if (a < 0 || a > 17 || b < 0 || b > 17 || c < 0 || c > 9 || d < 0
        || d > 9 || e < 0 || e > 23 || f < 0 || f > 23)
        return -1;
    *lon = -180.0 + a * 20.0 + c * 2.0 + (e + 0.5) * (2.0 / 24.0);
    *lat = -90.0 + b * 10.0 + d * 1.0 + (f + 0.5) * (1.0 / 24.0);
    return 0;
}

/* great-circle distance (km) and initial bearing (degrees from north) */
static int qth_path(const char *from, const char *to, double *km,
                    double *deg)
{
    const double r = 3.14159265358979323846 / 180.0;
    double la1, lo1, la2, lo2, p1, p2, dl, h;
    if (loc_ll(from, &la1, &lo1) || loc_ll(to, &la2, &lo2))
        return -1;
    p1 = la1 * r;
    p2 = la2 * r;
    dl = (lo2 - lo1) * r;
    h = sin((p2 - p1) / 2) * sin((p2 - p1) / 2)
        + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
    *km = 2.0 * 6371.0 * asin(sqrt(h > 1.0 ? 1.0 : h));
    *deg = atan2(sin(dl) * cos(p2),
                 cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)) / r;
    if (*deg < 0.0)
        *deg += 360.0;
    return 0;
}

static const char *own_qth(void)
{
    static char call[BEACON_CALL_MAX + 1], qth[7];
    if (g_my_qth[0])
        return g_my_qth;                 /* USB: what the board holds */
    if (ident_text(&g_ident, call, qth) == 0)
        return qth;                      /* socket mode: our own */
    return "";
}

/* "312 km, bearing 45 deg" from here to `qth`; "" when either end is
 * unknown. The degree sign only where the locale can print it. */
static void path_str(char *b, size_t n, const char *qth)
{
    double km, deg;
    b[0] = 0;
    if (!own_qth()[0] || qth_path(own_qth(), qth, &km, &deg) != 0)
        return;
    if (km < 0.5)
        snprintf(b, n, "same locator");
    else
        snprintf(b, n, "%.0f km, bearing %.0f%s", km, deg,
                 MB_CUR_MAX > 1 ? "\xc2\xb0" : " deg");
}

/* "4 s", "12 min", "3 h" */
static void ago_str(char *b, size_t n, double s)
{
    if (s < 90.0)
        snprintf(b, n, "%.0f s", s < 0.0 ? 0.0 : s);
    else if (s < 5400.0)
        snprintf(b, n, "%.0f min", s / 60.0);
    else
        snprintf(b, n, "%.0f h", s / 3600.0);
}

static void heard_note(const char *call, const char *qth, double snr_db,
                       int rung)
{
    int i, new_call = 0;
    for (i = 0; i < g_heard_n; i++)
        if (!strcmp(g_heard[i].call, call))
            break;
    if (i == g_heard_n) {
        if (g_heard_n == HEARD_MAX)
            i = HEARD_MAX - 1;           /* full: the newest takes the last */
        else
            g_heard_n++;
        memset(&g_heard[i], 0, sizeof(g_heard[i]));
        snprintf(g_heard[i].call, sizeof(g_heard[i].call), "%s", call);
        new_call = 1;
    }
    snprintf(g_heard[i].qth, sizeof(g_heard[i].qth), "%s", qth);
    snprintf(g_heard[i].when, sizeof(g_heard[i].when), "%s", tstamp());
    g_heard[i].snr_db = snr_db;
    g_heard[i].rung = rung;
    g_heard[i].count++;
    g_heard[i].t = mono_s();
    {
        char path[64];
        path_str(path, sizeof(path), qth);
        tprintf(TUI_RX, "\n%s [%s] << heard %s %s  snr %+.1f dB  rung ", tstamp(), g_name,
               call, qth, snr_db);
        if (rung < 0)
            printf("?");
        else
            printf("%d", rung);
        printf("%s%s%s\n> ", path[0] ? "  (" : "", path, path[0] ? ")" : "");
    }
    /* Measured on the virtual channel: three unaddressed stations, two
     * messages to one of them -- one delivered, the other ACKED AND
     * DROPPED (both senders started on the same sequence number, so it
     * read as a repeat), and each sender delivered the other's message.
     * Nothing on any console said so. Say it when it becomes likely. */
    if (new_call && g_heard_n >= 2 && addressing_off()) {
        int k;
        tprintf(TUI_ERR, "%s [%s] !! %d callsigns heard on this channel (",
                tstamp(), g_name, g_heard_n);
        for (k = 0; k < g_heard_n; k++)
            printf("%s%s", k ? ", " : "", g_heard[k].call);
        printf(") and addressing is off: messages between several stations "
               "can be mixed up or lost without an error. Give every station "
               "an id: config station_id N (--id N on a socket)\n> ");
    }
    fflush(stdout);
}

/* the newest beacon heard, -1 = none */
static int heard_latest(void)
{
    int i, best = -1;
    for (i = 0; i < g_heard_n; i++)
        if (best < 0 || g_heard[i].t > g_heard[best].t)
            best = i;
    return best;
}

/* Who the peer is, for the status pane: the callsign beacon heard last,
 * its locator, distance and bearing. A beacon carries no station id, so
 * with several stations on the channel this is the LATEST callsign, and
 * the line says how many others there are. */
static void peer_ident(char *b, size_t n, int id)
{
    char path[64], ago[24], more[48] = "", call[BEACON_CALL_MAX + 1], qth[7];
    int i = heard_latest();
    if (decl_ident(id, call, qth) == 0) {
        /* the peer's own record named it: no guessing from beacons */
        int k, h = -1;
        for (k = 0; k < g_heard_n; k++)
            if (!strcmp(g_heard[k].call, call))
                h = k;
        path_str(path, sizeof(path), qth);
        if (g_heard_n > (h >= 0 ? 1 : 0))
            snprintf(more, sizeof(more), TUI_W "  +%d other callsign%s "
                     "(heard)", g_heard_n - (h >= 0 ? 1 : 0),
                     g_heard_n - (h >= 0 ? 1 : 0) == 1 ? "" : "s");
        if (h >= 0) {
            ago_str(ago, sizeof(ago), mono_s() - g_heard[h].t);
            snprintf(b, n, TUI_G "%s" TUI_L " " TUI_V "%s" TUI_L "%s%s   "
                     "declared   beacon %s ago at " TUI_V "%+.1f dB%s",
                     call, qth, path[0] ? "  " : "", path, ago,
                     g_heard[h].snr_db, more);
        } else {
            snprintf(b, n, TUI_G "%s" TUI_L " " TUI_V "%s" TUI_L "%s%s   "
                     "declared%s", call, qth, path[0] ? "  " : "", path,
                     more);
        }
        return;
    }
    if (i < 0) {        /* learned only from a beacon heard this session */
        snprintf(b, n, TUI_L "callsign " TUI_W "unknown" TUI_L
                 ": no beacon heard since this console started");
        return;
    }
    path_str(path, sizeof(path), g_heard[i].qth);
    ago_str(ago, sizeof(ago), mono_s() - g_heard[i].t);
    if (g_heard_n > 1)
        snprintf(more, sizeof(more), TUI_W "  +%d other callsign%s (heard)",
                 g_heard_n - 1, g_heard_n == 2 ? "" : "s");
    snprintf(b, n, TUI_G "%s" TUI_L " " TUI_V "%s" TUI_L "%s%s   beacon %s "
             "ago at " TUI_V "%+.1f dB%s", g_heard[i].call, g_heard[i].qth,
             path[0] ? "  " : "", path, ago, g_heard[i].snr_db, more);
}

static void heard_list(void)
{
    int i;
    if (!g_heard_n) {
        printf("heard: no callsign beacon yet\n");
        return;
    }
    printf("heard (%d):\n", g_heard_n);
    for (i = 0; i < g_heard_n; i++) {
        char path[64];
        path_str(path, sizeof(path), g_heard[i].qth);
        printf("  %-10s %s  last %s  snr %+5.1f dB  rung ", g_heard[i].call,
               g_heard[i].qth, g_heard[i].when, g_heard[i].snr_db);
        if (g_heard[i].rung < 0)
            printf("?");
        else
            printf("%d", g_heard[i].rung);
        printf("  x%d%s%s\n", g_heard[i].count, path[0] ? "  " : "", path);
    }
}

/* "CALL QTH" (or "-") -> validated text; 0, or -1 with a message */
static int parse_callsign(char *rest, char call[BEACON_CALL_MAX + 1],
                          char qth[7])
{
    char *c = rest ? strtok(rest, " \t") : 0;
    char *q = c ? strtok(0, " \t") : 0;
    uint8_t b[BEACON_BITS];
    if (c && !strcmp(c, "-") && !q) {
        call[0] = qth[0] = 0;
        return 0;
    }
    if (!c || !q || strtok(0, " \t")
        || beacon_pack(c, q, BEACON_MODE, b) != BEACON_BITS
        || beacon_unpack(b, call, qth, NULL) != 0) {
        printf("callsign <CALL> <QTH>: 1-10 of A-Z 0-9 /, and a 6-character "
               "Maidenhead locator (LO88CA); 'callsign -' clears it\n");
        return -1;
    }
    return 0;
}

static int g_umsg_max = 256;     /* this board's, from INFO */
static int usb_msg_max(void);
#define USB_INFLIGHT 4           /* file parts allowed in q_bulk */

static usbh_t *g_usb;
static up_parser_t g_up;
static up_status_t g_ust;
static int g_ust_valid;

/* ---- who a station says it is: the callsign its capability record
 * declared (station.h CAPS_ID_LEN). A beacon carries no station id; the
 * record does. Socket mode asks this process's station; a board reports
 * the sender's with each message (UP_EVT_MSG_FROM), so USB mode keeps
 * the last one per station id (0 = the unaddressed peer). */
static struct {
    char call[BEACON_CALL_MAX + 1], qth[7];
} g_decl[256];

static int decl_ident(int id, char *call, char *qth)
{
    if (!g_usb)
        return station_peer_ident(&g_st, id, call, qth);
    if (id < 0 || id > 255 || !g_decl[id].call[0])
        return -1;
    memcpy(call, g_decl[id].call, sizeof(g_decl[id].call));
    memcpy(qth, g_decl[id].qth, sizeof(g_decl[id].qth));
    return 0;
}

/* The full-screen chat's name for a received message's sender: the
 * callsign its record declared ("R9FEU #2" addressed); else "#id" when
 * addressing names the station; else the callsign heard on the channel
 * when it is the ONLY one heard since this console started -- with two
 * or more a beacon could name the wrong station -- else "peer". Plain
 * output never uses it: scripts parse "<< message". */
static void rx_who(char *who, size_t n, int from)
{
    char call[BEACON_CALL_MAX + 1], qth[7];
    if (decl_ident(from, call, qth) == 0) {
        if (from)
            snprintf(who, n, "%s #%d", call, from);
        else
            snprintf(who, n, "%s", call);
    } else if (from) {
        snprintf(who, n, "#%d", from);
    } else if (g_heard_n == 1) {
        snprintf(who, n, "%s", g_heard[0].call);
    } else {
        snprintf(who, n, "peer");
    }
}

/* addressing is off on this station (a board: as its last status says) */
static int addressing_off(void)
{
    if (g_usb)
        return g_ust_valid && !g_ust.station_id;
    return !g_st.my_id;
}

/* socket mode: this station declares the console's identity */
static void ident_sync(void)
{
    char call[BEACON_CALL_MAX + 1], qth[7];
    if (ident_text(&g_ident, call, qth) == 0)
        station_set_ident(&g_st, call, qth);
    else
        station_set_ident(&g_st, 0, 0);
}
/* outgoing file, split into ready-made messages */
/* enough for FILE_MAX_SRC at the smallest useful part: ~600 kB static,
 * which a host can afford and a 255-entry table could not deliver */
#define USB_PARTS_MAX 2400
static uint8_t g_uparts[USB_PARTS_MAX][USB_MSG_CAP];
static int g_upart_len[USB_PARTS_MAX];
static int g_upart_n, g_upart_sent;
static char g_upfile[128];
/* usb-mode broadcastfile: the file streams to the BOARD in chunks
 * (bit 7 of the ptype byte = more follows, bit 6 = continuation),
 * paced against the bc_free the status frame reports -- the board's
 * source buffer is 8 kB, not a file. Raw bytes, ptype OPAQUE, exactly
 * the socket-mode broadcastfile convention, so the receiver stores
 * rx_broadcast.bin whichever path carried it. */
#define UBCF_CHUNK 1024
static void usb_send_frame(uint8_t type, const void *payload, int len);
/* No file buffer and no size cap: the pump is already chunked and
 * paced against the board's bc_free, so it reads the file
 * SEQUENTIALLY -- the board never holds more than its 8 kB source
 * anyway, and a huge file is the operator's call (the board's ETA
 * line prices it). */
static FILE *g_ubcf_f;
static long g_ubcf_len, g_ubcf_off;
static int g_ubcf_rung;

static void usb_pump_bcfile(void)
{
    if (!g_ubcf_f)
        return;
    while (g_ust_valid && g_ust.bc_free >= 2 * UBCF_CHUNK) {
        uint8_t body[2 + UBCF_CHUNK];
        long left = g_ubcf_len - g_ubcf_off;
        int n = left > UBCF_CHUNK ? UBCF_CHUNK : (int)left;
        int more = g_ubcf_off + n < g_ubcf_len;
        if (n <= 0 || fread(body + 2, 1, (size_t)n, g_ubcf_f) != (size_t)n) {
            /* short read (file truncated underneath us): end the
             * broadcast cleanly rather than leave the board waiting
             * for chunks forever -- the stream is truncated, and says
             * so */
            tprintf(TUI_ERR, "%s [%s] broadcastfile: read failed at %ld/%ld -- "
                   "broadcast truncated\n", tstamp(), g_name, g_ubcf_off,
                   g_ubcf_len);
            body[0] = (uint8_t)(0x0F | 0x40);
            body[1] = (uint8_t)g_ubcf_rung;
            body[2] = 0;
            usb_send_frame(UP_CMD_BCAST, body, 3);
            fclose(g_ubcf_f);
            g_ubcf_f = 0;
            break;
        }
        body[0] = (uint8_t)(0x0F | (more ? 0x80 : 0)
                            | (g_ubcf_off ? 0x40 : 0));
        body[1] = (uint8_t)g_ubcf_rung;
        usb_send_frame(UP_CMD_BCAST, body, n + 2);
        g_ubcf_off += n;
        g_ust.bc_free = (uint16_t)(g_ust.bc_free - n); /* until the next
                                                        * status frame */
        if (!more) {
            tprintf(TUI_TX, "%s [%s] broadcastfile: all %ld bytes handed to the "
                   "board (no delivery guarantee)\n", tstamp(), g_name,
                   g_ubcf_len);
            fclose(g_ubcf_f);
            g_ubcf_f = 0;
            break;
        }
    }
}

/* usb-mode broadcast reception (chunks stream in as UP_EVT_BCAST) */
static FILE *g_ubc_file;
static long g_ubc_written;
static uint8_t g_ubc_text[4096];
static int g_ubc_len, g_ubc_ptype = -1;

static int usb_msg_max(void)
{
    int m = g_umsg_max;
    if (g_ust_valid && g_ust.peer_state >= 2 && g_ust.peer_msg_max > 0
        && (int)g_ust.peer_msg_max < m)
        m = g_ust.peer_msg_max;
    return m > USB_MSG_CAP ? USB_MSG_CAP : m;
}

static void usb_send_frame(uint8_t type, const void *payload, int len)
{
    uint8_t out[UP_MAX_FRAME];
    int n = up_encode(type, payload, len, out, (int)sizeof(out));
    if (n > 0 && usbh_write(g_usb, out, n) != n)
        tprintf(TUI_ERR, "%s [%s] usb write failed\n", tstamp(), g_name);
}

/* to a named station (SUBMIT_TO) when dst > 0, else the board's peer */
/* the class of the newest submit, for a refusal the board reports back */
static int g_usub_qos = -1;

static void usb_submit_to(int dst, const uint8_t *data, int len, int qos)
{
    static uint8_t body[2 + USB_MSG_CAP];
    g_usub_qos = -1;
    if (len > usb_msg_max()) {
        tprintf(TUI_ERR, "%s [%s] message exceeds the board's %d-byte limit\n",
               tstamp(), g_name, usb_msg_max());
        return;
    }
    if (dst > 0) {
        body[0] = (uint8_t)dst;
        body[1] = (uint8_t)qos;
        memcpy(body + 2, data, (size_t)len);
        usb_send_frame(UP_CMD_SUBMIT_TO, body, len + 2);
        g_usub_qos = qos;
        return;
    }
    body[0] = (uint8_t)qos;
    memcpy(body + 1, data, (size_t)len);
    usb_send_frame(UP_CMD_SUBMIT, body, len + 1);
    g_usub_qos = qos;
}

static void usb_submit(const uint8_t *data, int len, int qos)
{
    usb_submit_to(0, data, len, qos);
}

/* the destination a file in flight was started for: a `to` typed during
 * the transfer must not split one file across two stations */
static int g_upart_dst;
/* the sender of the next UP_EVT_MESSAGE (UP_EVT_MSG_FROM) */
static int g_umsg_from;
static char g_umsg_call[BEACON_CALL_MAX + 1], g_umsg_qth[7];
static int64_t g_ucaps = -1;     /* INFO caps; -1 = not read yet */
/* the attach-time config query whose reply is read, not printed: the
 * board reports its own callsign only in that line (own_qth) */
static int g_cfg_quiet;
/* the peer's frames: when the status frame's rx count last moved */
static uint32_t g_urx_seen;
static double g_urx_t;           /* mono_s(); 0 = none since attach */
static int g_urx_valid;

/* Our own identity, from a board log line: the config reply ("config:
 * ...  callsign X  qth Y ..." or "callsign -") or a SET's confirmation
 * ("callsign X qth Y", "callsign cleared"). Refusals mention the word
 * too and change nothing. */
static void usb_note_identity(const uint8_t *pl, int len)
{
    char t[600], *c, *q;
    int n = len < (int)sizeof(t) - 1 ? len : (int)sizeof(t) - 1;
    memcpy(t, pl, (size_t)n);
    t[n] = 0;
    if (strstr(t, "refused"))
        return;
    if (!strcmp(t, "callsign cleared")) {
        g_my_call[0] = g_my_qth[0] = 0;
        return;
    }
    if (!strncmp(t, "config:", 7)) {
        c = strstr(t, "  callsign ");
        if (!c)
            return;                      /* a firmware without beacons */
        c += 11;
    } else if (!strncmp(t, "callsign ", 9)) {
        c = t + 9;
    } else {
        return;
    }
    if (*c == '-') {
        g_my_call[0] = g_my_qth[0] = 0;
        return;
    }
    q = strstr(c, " qth ");
    if (!q)
        return;
    snprintf(g_my_call, sizeof(g_my_call), "%.*s", (int)strcspn(c, " "),
             c);
    snprintf(g_my_qth, sizeof(g_my_qth), "%.6s", q + 5);
}
static up_info_t g_uinfo;        /* the INFO reply, for the status panel */
static int g_uinfo_valid;

static void usb_pump_file(void)
{
    char nm[300];
    if (!g_upart_n || !g_ust_valid)
        return;
    if (g_xtx.abandon) {         /* a part was dropped: the file is lost */
        g_upart_n = g_upart_sent = 0;
        return;
    }
    while (g_upart_sent < g_upart_n && g_ust.q_bulk < USB_INFLIGHT) {
        usb_submit_to(g_upart_dst, g_uparts[g_upart_sent],
                      g_upart_len[g_upart_sent], QOS_BULK);
        xfer_submitted(g_upart_sent, g_upart_len[g_upart_sent]);
        g_ust.q_bulk++;          /* provisional; the next status corrects */
        g_upart_sent++;
    }
    if (g_upart_sent >= g_upart_n) {
        /* a detail: the delivery report has the last word */
        tprintf(TUI_EVENT, "\n%s [%s] file '%s': all %d part(s) handed to "
                "the board\n> ", tstamp(), g_name,
                short_name(nm, sizeof(nm), g_upfile, LINE_NAME_COLS),
                g_upart_n);
        fflush(stdout);
        g_upart_n = g_upart_sent = 0;
    }
}

static void usb_sendfile(const char *path)
{
    static uint8_t src[FILE_MAX_SRC], zbuf[FILE_MAX_SRC + 4096];
    char nm[300];
    const char *base = strrchr(path, '/');
    const uint8_t *body;
    FILE *f = fopen(path, "rb");
    long fsz;
    uLongf zlen;
    int head, part_data, n_parts, i, magic = FILE_MAGIC_W, body_len;

    base = base ? base + 1 : path;
    if (g_upart_n || g_xtx.active) {
        tprintf(TUI_ERR, "%s [%s] sendfile: '%s' is still in progress (%d of "
                "%d parts delivered)\n", tstamp(), g_name,
                short_name(nm, sizeof(nm), g_xtx.name, LINE_NAME_COLS),
                g_xtx.parts_done, g_xtx.n_parts);
        if (f)
            fclose(f);
        return;
    }
    if (!f) {
        tprintf(TUI_ERR, "%s [%s] sendfile: cannot open %s\n", tstamp(), g_name, path);
        return;
    }
    fseek(f, 0, SEEK_END);
    fsz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsz < 0 || fsz > FILE_MAX_SRC
        || (fsz > 0 && fread(src, 1, (size_t)fsz, f) != (size_t)fsz)) {
        tprintf(TUI_ERR, "%s [%s] sendfile: read failed or over the %d-byte cap\n",
               tstamp(), g_name, FILE_MAX_SRC);
        fclose(f);
        return;
    }
    fclose(f);

    body = src;
    body_len = (int)fsz;
    zlen = compressBound((uLong)fsz);
    if (fsz > 0 && zlen <= sizeof(zbuf)
        && compress2(zbuf, &zlen, src, (uLong)fsz, 9) == Z_OK
        && (long)zlen < fsz) {
        body = zbuf;
        body_len = (int)zlen;
        magic = FILE_MAGIC_WZ;
    }

    head = 1 + (int)strlen(FILE_TAG) + (int)strlen(base) + 1 + 4;
    part_data = usb_msg_max() - head;
    {   /* Align each part to the peer's streamed window: a part IS one
         * station message, the station fragments it at 200 B (top
         * rungs), and one window is answered by ONE acknowledgment. A
         * 2048-byte part at window 8 went out as 8+2+1 fragments =
         * three ack cycles; a window-sized part costs exactly one.
         * (win*200 is window-aligned at the mid rungs too: fragments
         * are 100 B there, so it is two full windows.) */
        int win = (g_ust_valid && g_ust.peer_state >= 2
                   && g_ust.peer_win_max > 0) ? g_ust.peer_win_max : 8;
        int target = win * 200 - head;
        if (target > 0 && part_data > target)
            part_data = target;
    }
    if (part_data <= 0) {
        tprintf(TUI_ERR, "%s [%s] sendfile: name too long for a %d-byte message\n",
               tstamp(), g_name, usb_msg_max());
        return;
    }
    n_parts = body_len <= 0 ? 1 : (body_len + part_data - 1) / part_data;
    if (n_parts > USB_PARTS_MAX) {
        tprintf(TUI_ERR, "%s [%s] sendfile: %d bytes on air needs %d parts, cap is "
               "%d\n", tstamp(), g_name, body_len, n_parts, USB_PARTS_MAX);
        return;
    }
    for (i = 0; i < n_parts; i++) {
        int dlen = body_len - i * part_data;
        uint8_t *env = g_uparts[i];
        if (dlen > part_data)
            dlen = part_data;
        if (dlen < 0)
            dlen = 0;
        env[0] = (uint8_t)magic;
        memcpy(env + 1, FILE_TAG, strlen(FILE_TAG));
        memcpy(env + 1 + strlen(FILE_TAG), base, strlen(base) + 1);
        env[head - 4] = (uint8_t)i;
        env[head - 3] = (uint8_t)(i >> 8);
        env[head - 2] = (uint8_t)n_parts;
        env[head - 1] = (uint8_t)(n_parts >> 8);
        memcpy(env + head, body + (size_t)i * part_data, (size_t)dlen);
        g_upart_len[i] = head + dlen;
    }
    g_upart_n = n_parts;
    /* addressed: pin the destination now (see g_upart_dst) */
    g_upart_dst = g_ust_valid && g_ust.station_id ? g_ust.dst : 0;
    g_upart_sent = 0;
    snprintf(g_upfile, sizeof(g_upfile), "%s", base);
    {
        long air = 0;
        for (i = 0; i < n_parts; i++)
            air += g_upart_len[i];
        xfer_file_start(base, fsz, air, n_parts);
    }
    if (magic == FILE_MAGIC_WZ)
        tprintf(TUI_TX, "%s [%s] queued file '%s' (%ld bytes -> %d on air, %.2fx, "
               "%d part(s), paced against the board's queue)\n", tstamp(),
               g_name, base, fsz, body_len, (double)fsz / (double)body_len,
               n_parts);
    else
        tprintf(TUI_TX, "%s [%s] queued file '%s' (%ld bytes, %d part(s), paced "
               "against the board's queue)\n", tstamp(), g_name, base, fsz,
               n_parts);
    usb_pump_file();
}

static void usb_on_frame(void *ctx, uint8_t type, const uint8_t *pl, int len)
{
    (void)ctx;
    switch (type) {
    case UP_RSP_INFO: {
        up_info_t inf;
        if (up_decode_info(pl, len, &inf) == 0) {
            g_umsg_max = inf.msg_max;
            g_ucaps = (int64_t)inf.caps;
            g_uinfo = inf;
            g_uinfo_valid = 1;
            tprintf(TUI_EVENT, "%s [%s] modem: proto v%d fw %d.%d, %d modes @%u Hz, "
                   "messages up to %d B\n", tstamp(), g_name,
                   inf.proto_ver, inf.fw_ver >> 8, inf.fw_ver & 0xFF,
                   inf.n_modes, inf.sample_rate, g_umsg_max);
        }
        break;
    }
    case UP_EVT_STATUS:
        if (up_decode_status(pl, len, &g_ust) == 0) {
            g_ust_valid = 1;
            if (g_urx_valid && g_ust.rx_frames != g_urx_seen)
                g_urx_t = mono_s();
            g_urx_seen = g_ust.rx_frames;
            g_urx_valid = 1;
            xfer_report(g_ust.bulk_acked, g_ust.bulk_dropped,
                        g_ust.tx_done, g_ust.tx_len, g_ust.rx_done,
                        g_ust.rx_len);
            mq_report(g_ust.inter_acked, g_ust.inter_dropped,
                      g_ust.q_inter);
            usb_pump_file();
            usb_pump_bcfile();
        }
        break;
    case UP_EVT_MSG_FROM:
        /* pushed with every message, immediately before it: the
         * sender's id and declared callsign (blank: none declared) */
        if (len >= UP_MSG_FROM_LEN) {
            int k, e = UP_BEACON_CALL_LEN;
            g_umsg_from = pl[0];
            while (e > 0 && pl[e] == ' ')
                e--;
            for (k = 0; k < e; k++)
                g_umsg_call[k] = (char)pl[1 + k];
            g_umsg_call[e] = 0;
            memcpy(g_umsg_qth, pl + 1 + UP_BEACON_CALL_LEN, 6);
            g_umsg_qth[6] = 0;
        }
        break;
    case UP_EVT_PEERS:
        if (len >= 1) {
            int k, n = pl[0];
            printf("\n%s [%s] peers (%d):\n", tstamp(), g_name, n);
            for (k = 0; k < n && 1 + (k + 1) * UP_PEER_ENTRY_LEN <= len;
                 k++) {
                const uint8_t *e = pl + 1 + k * UP_PEER_ENTRY_LEN;
                int snr = (int16_t)(e[4] | (e[5] << 8));
                int age = e[6] | (e[7] << 8);
                char ab[16];
                if (age == 0xFFFF)
                    snprintf(ab, sizeof(ab), "never");
                else
                    snprintf(ab, sizeof(ab), "%d s ago", age);
                printf("  station %3d%s  heard %-10s SNR %+5.1f dB  "
                       "ask rung %2d, send at %2d  rx %u tx %u%s\n", e[0],
                       (e[1] & 1) ? " *" : "  ", ab, snr / 256.0, e[2],
                       (int8_t)e[3], e[8] | (e[9] << 8),
                       e[10] | (e[11] << 8),
                       (e[1] & 2) ? "  (record held)" : "");
            }
            printf("> ");
            fflush(stdout);
        }
        break;
    case UP_EVT_MESSAGE:
        if (len < 2)
            break;
        g_rx_from = g_umsg_from;
        g_umsg_from = 0;
        /* what the sender's record says now: an identity, or none (a
         * cleared callsign, or a station that never declared one) */
        memcpy(g_decl[g_rx_from].call, g_umsg_call, sizeof(g_umsg_call));
        memcpy(g_decl[g_rx_from].qth, g_umsg_qth, sizeof(g_umsg_qth));
        g_umsg_call[0] = 0;
        /* pl[0] = qos, then the message: classify exactly as the socket
         * path's handle_delivered does, sharing store_file() */
        if (len - 1 > 1 + (int)strlen(FILE_TAG)
            && FILE_IS_MAGIC(pl[1])
            && !memcmp(pl + 2, FILE_TAG, strlen(FILE_TAG))) {
            store_file(pl + 1, len - 1, FILE_IS_ZIPPED(pl[1]));
        } else if (tui_active()) {
            char who[32];
            rx_who(who, sizeof(who), g_rx_from);
            tui_msg(TUI_RXMSG, who, pl + 1, len - 1, TUI_MS_NONE);
        } else {
            if (g_rx_from)
                printf("\n%s [%s] << message from %d (%d bytes): ",
                       tstamp(), g_name, g_rx_from, len - 1);
            else
                printf("\n%s [%s] << message (%d bytes): ", tstamp(),
                       g_name, len - 1);
            fwrite(pl + 1, 1, (size_t)(len - 1 < 120 ? len - 1 : 120),
                   stdout);
            printf("\n> ");
        }
        fflush(stdout);
        break;
    case UP_EVT_LOG:
        usb_note_identity(pl, len);
        if (g_cfg_quiet && len >= 7 && !memcmp(pl, "config:", 7)) {
            g_cfg_quiet = 0;         /* our own query: read, not shown */
            break;
        }
        if (len >= 14 && !memcmp(pl, "submit refused", 14)
            && g_usub_qos == QOS_INTERACTIVE)
            mq_refused();
        tprintf(TUI_EVENT, "\n%s [%s] board: %.*s\n> ", tstamp(), g_name, len, pl);
        fflush(stdout);
        break;
    case UP_EVT_BEACON: {
        up_beacon_evt_t b;
        if (up_decode_beacon_evt(pl, len, &b) == 0)
            heard_note(b.call, b.qth, b.snr_q8 / 256.0,
                       b.rung == 0xFF ? -1 : b.rung);
        break;
    }
    case UP_EVT_BCAST:
        if (len < 1)
            break;
        if (pl[0] & BC_SYNC) {
            /* one start event per STREAM now (the firmware suppresses
             * per-group duplicates), so this is the moment to reset
             * the sink -- a stale open file belongs to a stream that
             * died without its EOS */
            g_ubc_ptype = pl[0] & 0x0F;
            if (g_ubc_file) {
                fclose(g_ubc_file);
                g_ubc_file = 0;
                g_ubc_written = 0;
            }
            g_ubc_len = 0;
            if (g_ubc_ptype == BC_PT_OPAQUE)
                g_ubc_file = fopen(BC_RX_PATH, "wb");
            tprintf(TUI_RX, "\n%s [%s] << broadcast starting (ptype %d%s)\n> ",
                   tstamp(), g_name, g_ubc_ptype,
                   g_ubc_ptype == BC_PT_OPAQUE ? ", storing" : "");
        } else if (pl[0] & BC_EOS) {
            int full = len >= 7;      /* flags frames(2) lost(2) snr(2) */
            int fo = full ? pl[1] | (pl[2] << 8) : 0;
            int lo = full ? pl[3] | (pl[4] << 8) : 0;
            double snr = full
                ? (int16_t)(pl[5] | (pl[6] << 8)) / 256.0 : 0.0;
            tprintf(TUI_RX, "\n%s [%s] << broadcast ended: %d frame(s), %d lost, "
                   "snr %+.1f dB (gaps are NOT repaired)\n", tstamp(),
                   g_name, fo, lo, snr);
            if (g_ubc_file) {
                fclose(g_ubc_file);
                g_ubc_file = 0;
                tprintf(TUI_RX, "    stored %ld bytes as %s\n", g_ubc_written,
                       BC_RX_PATH);
                g_ubc_written = 0;
            } else if (g_ubc_len) {
                tprintf(TUI_RX, "    \"%.*s\"\n", g_ubc_len, g_ubc_text);
                g_ubc_len = 0;
            }
            printf("> ");
        } else if (len > 1) {
            if (g_ubc_file) {
                fwrite(pl + 1, 1, (size_t)(len - 1), g_ubc_file);
                g_ubc_written += len - 1;
            } else {
                int room = (int)sizeof(g_ubc_text) - g_ubc_len;
                int c = len - 1 < room ? len - 1 : room;
                memcpy(g_ubc_text + g_ubc_len, pl + 1, (size_t)c);
                g_ubc_len += c;
            }
        }
        fflush(stdout);
        break;
    case UP_EVT_DIAG:
        if (len >= 21 && g_debug) {
            int32_t a, b, c, d;
            char line[160];
            memcpy(&a, pl + 1, 4); memcpy(&b, pl + 5, 4);
            memcpy(&c, pl + 9, 4); memcpy(&d, pl + 13, 4);
            station_diag_format(pl[0], a, b, c, d, line,
                                (int)sizeof(line));
            tprintf(TUI_DEBUG, "\n%s [%s] . %s\n> ", tstamp(), g_name, line);
            fflush(stdout);
        }
        break;
    default:
        break;
    }
}

static const struct { const char *name; int key; } USB_CFG[] = {
    { "rung_ceiling", 1 }, { "burst_window", 2 }, { "burst_stream", 3 },
    { "freq_trim_mhz", 4 }, { "audio_tap", 5 }, { "anchor", 6 },
    { "diag_stream", 7 }, { "win_max", 8 }, { "net_key", 10 },
    /* channel debug mode: impair our own transmit output */
    { "chan_snr", 12 }, { "chan_fade", 13 }, { "chan_delay", 14 },
    /* PTT on PB14: ms of mid-rail before / after the frame for a radio */
    { "ptt_lead", 15 }, { "ptt_tail", 16 },
    /* receive input: 0 = PA6 (the wire), 1 = PA0 (a radio) */
    { "rx_input", 17 },
    /* radio mic output on PA5: 0 = mic level (default), 1 = line level */
    { "mic_boost", 18 },
    /* radio mic output digital gain, whole dB -40..0 (PA5 only) */
    { "mic_gain", 19 },
    /* an action: one 280-2700 Hz test sweep of N ms (radio firmware) */
    { "chirp", 20 },
    /* sends of an unanswered frame before its message is dropped;
     * 0 = unlimited (station.h ST_MAX_TRIES) */
    { "max_tries", 21 },
    /* the receive gate: start a frame only under a carrier (radio
     * firmware, default 1; 0 = off, for carriers too weak to quiet) */
    { "rx_gate", 22 },
    /* broadcast PTT hold: keep the carrier up between a stream's groups
     * (radio firmware, default 1; 0 = key every group separately) */
    { "bc_hold", 23 },
    /* the test chirp's sweep range, Hz (radio firmware; 280/2700) */
    { "chirp_lo", 24 },
    { "chirp_hi", 25 },
    /* station addressing: this board's id (0 = off, 1..254) and where a
     * plain send goes; `to N` is the short form of `config peer N` */
    { "station_id", 26 },
    { "peer", 27 },
    /* callsign beacon timer: 0 off, 1 while active, 2 every
     * beacon_every s; its default rung (0 = EXTREME, heard by all) */
    { "beacon_auto", 28 },
    { "beacon_every", 29 },
    { "beacon_rung", 30 },
};

/* ---------------- console config file (--config, load) ----------------
 *
 * A board's settings live in its RAM: every reset or power cycle puts
 * it back on the wire input with no PTT lead, and a radio link then
 * fails silently. So a console can apply a FILE of settings at attach
 * (`--config FILE`), re-apply one at the prompt (`load FILE`), or just
 * check one without a board (`--check-config FILE`). The format:
 *
 *     # comment to the end of the line; blank lines are ignored
 *     rx_input 1          # key value -- keys as in the config command
 *     config ptt_lead 400 # a leading "config" is accepted too
 *
 * The keys are USB_CFG's, so the file and the command cannot drift
 * apart. Values are whole integers. A file with ANY error applies
 * NOTHING: a typo must not leave a radio half-configured. `chirp` is
 * refused -- it is an action that keys the radio, not a setting, and a
 * file applied at every attach must never transmit. */
#define CFGF_MAX 64

#define CFGF_CALLSIGN (-1)   /* not a key: "callsign CALL QTH" */

typedef struct {
    int key;
    int32_t val;
    const char *name;
    char call[BEACON_CALL_MAX + 1], qth[7];   /* CFGF_CALLSIGN */
} cfgf_ent_t;

/* Parse `path` into out[] (at most CFGF_MAX). Prints every error as
 * "path:line: ..." and returns the error count; *n_out = entries. */
static int cfgf_load(const char *path, cfgf_ent_t *out, int *n_out)
{
    char line[256];
    int lineno = 0, errs = 0, n = 0;
    FILE *f = fopen(path, "r");

    *n_out = 0;
    if (!f) {
        printf("%s: %s\n", path, strerror(errno));
        return 1;
    }
    while (fgets(line, sizeof(line), f)) {
        char *hash = strchr(line, '#'), *key, *val, *extra, *end;
        long v;
        size_t i;
        int found = -1;

        lineno++;
        if (!strchr(line, '\n') && !feof(f)) {
            int c;
            while ((c = fgetc(f)) != EOF && c != '\n')
                ;                                /* skip the overlong rest */
            printf("%s:%d: line too long\n", path, lineno);
            errs++;
            continue;
        }
        if (hash)
            *hash = 0;
        key = strtok(line, " \t\r\n");
        if (!key)
            continue;                            /* blank or comment */
        if (!strcmp(key, "config"))
            key = strtok(0, " \t\r\n");
        if (key && !strcmp(key, "callsign")) {
            /* the beacon's identity: two words, checked like the
             * command (the board keeps it in RAM only, so a file
             * applied at every attach is where it belongs) */
            char *c = strtok(0, " \t\r\n"), *q = c ? strtok(0, " \t\r\n") : 0;
            uint8_t b[BEACON_BITS];
            if (!c || !q || strtok(0, " \t\r\n")
                || beacon_pack(c, q, BEACON_MODE, b) != BEACON_BITS) {
                printf("%s:%d: expected 'callsign <CALL> <QTH>' (1-10 of "
                       "A-Z 0-9 /, a 6-character locator)\n", path, lineno);
                errs++;
                continue;
            }
            if (n == CFGF_MAX) {
                printf("%s:%d: more than %d settings\n", path, lineno,
                       CFGF_MAX);
                errs++;
                continue;
            }
            out[n].key = CFGF_CALLSIGN;
            out[n].val = 0;
            out[n].name = "callsign";
            beacon_unpack(b, out[n].call, out[n].qth, NULL);
            n++;
            continue;
        }
        val = key ? strtok(0, " \t\r\n") : 0;
        extra = val ? strtok(0, " \t\r\n") : 0;
        if (!key || !val || extra) {
            printf("%s:%d: expected '<key> <value>'\n", path, lineno);
            errs++;
            continue;
        }
        for (i = 0; i < sizeof(USB_CFG) / sizeof(USB_CFG[0]); i++)
            if (!strcmp(key, USB_CFG[i].name)) {
                found = USB_CFG[i].key;
                key = (char *)USB_CFG[i].name;   /* outlives the buffer */
            }
        if (found < 0) {
            printf("%s:%d: unknown key '%s' (keys:", path, lineno, key);
            for (i = 0; i < sizeof(USB_CFG) / sizeof(USB_CFG[0]); i++)
                printf(" %s", USB_CFG[i].name);
            printf(")\n");
            errs++;
            continue;
        }
        if (found == 20) {                       /* UP_CFG_CHIRP */
            printf("%s:%d: 'chirp' is an action (it keys the radio), not "
                   "a setting -- use the config command\n", path, lineno);
            errs++;
            continue;
        }
        errno = 0;
        v = strtol(val, &end, 0);
        if (errno || *end || end == val || v < INT32_MIN || v > INT32_MAX) {
            printf("%s:%d: '%s' is not an integer\n", path, lineno, val);
            errs++;
            continue;
        }
        if (n == CFGF_MAX) {
            printf("%s:%d: more than %d settings\n", path, lineno, CFGF_MAX);
            errs++;
            continue;
        }
        out[n].key = found;
        out[n].val = (int32_t)v;
        out[n].name = key;
        n++;
    }
    fclose(f);
    *n_out = n;
    return errs;
}

/* UP_CMD_BEACON SET: call[10] qth[6], space-padded; "" clears */
static void usb_beacon_set(const char *call, const char *qth)
{
    uint8_t body[UP_BEACON_SET_LEN];
    size_t i, nc = strlen(call), nq = strlen(qth);
    memset(body, ' ', sizeof(body));
    body[0] = UP_BEACON_SET;
    for (i = 0; i < nc && i < UP_BEACON_CALL_LEN; i++)
        body[1 + i] = (uint8_t)call[i];
    for (i = 0; i < nq && i < 6; i++)
        body[1 + UP_BEACON_CALL_LEN + i] = (uint8_t)qth[i];
    usb_send_frame(UP_CMD_BEACON, body, (int)sizeof(body));
}

/* send the parsed settings to the board, then ask it for its config so
 * the console shows what the board actually holds */
static void usb_apply_cfgf(const char *path, const cfgf_ent_t *e, int n)
{
    int i;
    for (i = 0; i < n; i++) {
        uint8_t body[5];
        if (e[i].key == CFGF_CALLSIGN) {
            usb_beacon_set(e[i].call, e[i].qth);
            printf("%s [%s] >> callsign %s %s  (%s)\n", tstamp(), g_name,
                   e[i].call, e[i].qth, path);
            continue;
        }
        body[0] = (uint8_t)e[i].key;
        memcpy(body + 1, &e[i].val, 4);
        usb_send_frame(UP_CMD_CONFIG, body, 5);
        printf("%s [%s] >> config %s = %d  (%s)\n", tstamp(), g_name,
               e[i].name, (int)e[i].val, path);
    }
    usb_send_frame(UP_CMD_CONFIG, 0, 0);
}

/* `load FILE` at the prompt, and the attach-time --config: all or
 * nothing */
static void usb_load_cfgf(const char *path)
{
    static cfgf_ent_t ents[CFGF_MAX];
    int n, errs = cfgf_load(path, ents, &n);
    if (errs) {
        printf("%s: %d error(s) -- nothing applied\n", path, errs);
        return;
    }
    if (n == 0) {
        printf("%s: no settings\n", path);
        return;
    }
    usb_apply_cfgf(path, ents, n);
}

static int usb_command(char *line)
{
    /* rest: everything after the command word -- a message typed in the
     * full-screen input may hold newlines, and "\n" here cut it to its
     * first line */
    char *cmd = strtok(line, " \t\n");
    char *rest = strtok(0, "");
    if (!cmd)
        return 1;
    if (!strcmp(cmd, "quit") || !strcmp(cmd, "exit"))
        return 0;
    if (!strcmp(cmd, "send") && rest) {
        int n = (int)strlen(rest);
        usb_submit((const uint8_t *)rest, n, QOS_INTERACTIVE);
        if (!tui_active())
            printf("%s [%s] >> queued %d bytes (interactive)\n", tstamp(),
                   g_name, n);
        else if (n <= usb_msg_max())    /* else usb_submit said why not */
            mq_submitted(tui_msg(TUI_TXMSG, own_label(), (const uint8_t *)rest,
                                 n, TUI_MS_QUEUED));
    } else if (!strcmp(cmd, "sendfile") && rest) {
        usb_sendfile(rest);
    } else if (!strcmp(cmd, "bulk") && rest) {
        int n = atoi(rest), i;
        static uint8_t pat[USB_MSG_CAP];
        if (n < 1 || n > usb_msg_max()) {
            tprintf(TUI_ERR, "bulk: 1..%d\n", usb_msg_max());
        } else {
            for (i = 0; i < n; i++)
                pat[i] = (uint8_t)i;
            usb_submit(pat, n, QOS_BULK);
            xfer_submitted(-1, n);
            tprintf(TUI_TX, "%s [%s] >> queued %d-byte pattern (bulk)\n", tstamp(),
                   g_name, n);
        }
    } else if (!strcmp(cmd, "bcastfile") && rest) {
        FILE *f;
        long sz;
        int rung = 0xFF;
        if (rest[0] == '-' && rest[1] == 'r' && rest[2] == ' ') {
            char *e;
            long v = strtol(rest + 3, &e, 10);
            if (e != rest + 3 && v >= 0 && v <= 12) {
                rung = (int)v;
                while (*e == ' ')
                    e++;
                rest = e;
            }
        }
        if (g_ubcf_f) {
            tprintf(TUI_ERR, "bcastfile: a broadcast is already streaming to the "
                   "board\n");
        } else if (!(f = fopen(rest, "rb"))) {
            tprintf(TUI_ERR, "bcastfile: cannot open %s\n", rest);
        } else {
            fseek(f, 0, SEEK_END);
            sz = ftell(f);
            fseek(f, 0, SEEK_SET);
            if (sz <= 0) {
                tprintf(TUI_ERR, "bcastfile: %s is empty\n", rest);
                fclose(f);
            } else {
                if (g_ust_valid && g_ust.peer_state >= 2
                    && !(g_ust.peer_caps & 16))
                    printf("note: the known peer did not declare "
                           "broadcast reception -- other listeners may "
                           "still hear it\n");
                g_ubcf_f = f;         /* read sequentially as the board
                                       * drains; no size cap */
                g_ubcf_len = sz;
                g_ubcf_off = 0;
                g_ubcf_rung = rung;
                tprintf(TUI_TX, "%s [%s] broadcasting %s (%ld bytes, raw, no "
                       "delivery guarantee)\n", tstamp(), g_name, rest,
                       sz);
                usb_pump_bcfile();
            }
        }
    } else if (!strcmp(cmd, "bcast") && rest) {
        uint8_t body[2 + 1022];
        int rung = 0xFF, n;
        /* `-r N` pins the rung. Without it the board uses the rung it
         * would send the peer a frame at -- the one rung the peer is
         * certainly listening on -- and says which that was in a log
         * line. A beacon for stations never heard from wants `-r 0`. */
        if (rest[0] == '-' && rest[1] == 'r' && rest[2] == ' ') {
            char *e;
            long v = strtol(rest + 3, &e, 10);
            if (e != rest + 3 && v >= 0 && v <= 12) {
                rung = (int)v;
                while (*e == ' ')
                    e++;
                rest = e;
            }
        }
        n = (int)strlen(rest);
        if (n > 1022) {
            tprintf(TUI_ERR, "bcast: %d bytes exceeds the %d-byte broadcast cap\n",
                   n, 1022);
        } else if (n == 0) {
            tprintf(TUI_ERR, "bcast: nothing to send\n");
        } else {
            body[0] = BC_PT_TELEMETRY;
            body[1] = (uint8_t)rung;
            memcpy(body + 2, rest, (size_t)n);
            usb_send_frame(UP_CMD_BCAST, body, n + 2);
            char rb[24];
            if (rung == 0xFF)
                snprintf(rb, sizeof(rb), "the link's own rung");
            else
                snprintf(rb, sizeof(rb), "rung %d", rung);
            tprintf(TUI_TX, "%s [%s] >> broadcast queued, %d bytes at %s (non-ARQ: "
                   "nothing will be repeated)\n", tstamp(), g_name, n, rb);
        }
    } else if (!strcmp(cmd, "status")) {
        if (!g_ust_valid) {
            printf("no status yet -- the board pushes one every 0.5 s\n");
        } else {
            if (g_ust.station_id) {
                if (g_ust.active)
                    printf("%s [%s] station %d, sending to %d, talking to "
                           "%d\n", tstamp(), g_name, g_ust.station_id,
                           g_ust.dst, g_ust.active);
                else
                    printf("%s [%s] station %d, sending to %d, talking to "
                           "nobody yet\n", tstamp(), g_name,
                           g_ust.station_id, g_ust.dst);
            }
            {
                char sb[32], tb[16], rgb[48];
                printf("%s [%s] %s  SNR %s  die %s  %s%s\n", tstamp(),
                       g_name,
                       rung_str(rgb, sizeof(rgb), g_ust.rung_now,
                                g_ust.rung),
                       snr_str(sb, sizeof(sb), g_ust.snr_q8 / 256.0,
                               "-- (none in 60 s)"),
                       temp_str(tb, sizeof(tb), g_ust.temp_q8),
                       chan_word(g_ust.busy, 0),
                       g_ust.pending ? "  pending-ack" : "");
            }
            printf("  queues: ctl %u  inter %u  bulk %u\n", g_ust.q_ctl,
                   g_ust.q_inter, g_ust.q_bulk);
            if (g_ubcf_f)
                printf("  broadcastfile: %ld of %ld bytes fed to the "
                       "board (board buffer %u B free)\n", g_ubcf_off,
                       g_ubcf_len, g_ust.bc_free);
            if (g_ust.peer_state >= 2) {
                char mr[16];
                if (g_ust.peer_max_rung1)
                    snprintf(mr, sizeof(mr), "%d", g_ust.peer_max_rung1 - 1);
                else
                    snprintf(mr, sizeof(mr), "unspecified");
                printf("  peer: %s%s%s%s%s%smessages up to %u B, window %u, "
                       "rung ceiling %s%s\n",
                       (g_ust.peer_caps & 1) ? "stream " : "",
                       (g_ust.peer_caps & 2) ? "ext " : "",
                       (g_ust.peer_caps & 4) ? "ldpc " : "",
                       (g_ust.peer_caps & 8) ? "burst " : "",
                       (g_ust.peer_caps & 16) ? "bcast " : "",
                       (g_ust.peer_caps & 32) ? "bcstats " : "",
                       g_ust.peer_msg_max, g_ust.peer_win_max, mr,
                       g_ust.peer_state == 3 ? " (handshake complete)"
                                             : " (awaiting our confirmation)");
            }
            if (g_ust.peer_state < 2)
                printf("  peer: %s\n", g_ust.peer_state == 1
                       ? "did not answer the capability probe -- "
                         "defaults until it is asked again"
                       : "capabilities unknown (asked on the first "
                         "bulk transfer)");
        }
    } else if (!strcmp(cmd, "stats")) {
        if (g_ust_valid)
            printf("tx %u  rx %u  timeouts %u  retx %u  dropped %u\n",
                   g_ust.tx_frames, g_ust.rx_frames, g_ust.timeouts,
                   g_ust.retransmissions, g_ust.dropped);
        if (g_upart_n)
            printf("sending '%s': %d/%d parts handed over\n", g_upfile,
                   g_upart_sent, g_upart_n);
        printf("usb resyncs %u (0 on a healthy link)\n", g_up.resyncs);
        printf("usb crc errors %u (0 on a healthy link)\n",
               g_up.crc_errors);
    } else if (!strcmp(cmd, "config")) {
        char *key = rest ? strtok(rest, " \t") : 0;
        char *val = key ? strtok(0, " \t") : 0;
        size_t i;
        int found = -1;
        for (i = 0; key && val
                    && i < sizeof(USB_CFG) / sizeof(USB_CFG[0]); i++)
            if (!strcmp(key, USB_CFG[i].name))
                found = USB_CFG[i].key;
        if (!key) {
            /* no arguments: ask the board -- the settings live there,
             * and a cache here would lie after a reattach */
            usb_send_frame(UP_CMD_CONFIG, 0, 0);
        } else if (found < 0) {
            /* from the table, so a key added there is never missing
             * here (this line stopped at win_max for twelve keys) */
            printf("config keys:");
            for (i = 0; i < sizeof(USB_CFG) / sizeof(USB_CFG[0]); i++)
                printf(" %s", USB_CFG[i].name);
            printf("\n");
        } else {
            uint8_t body[5];
            int32_t v = atoi(val);
            body[0] = (uint8_t)found;
            memcpy(body + 1, &v, 4);
            usb_send_frame(UP_CMD_CONFIG, body, 5);
            printf("%s [%s] >> config %s = %d\n", tstamp(), g_name, key, v);
        }
    } else if (!strcmp(cmd, "debug")) {
        /* `debug [on|off]`. The events come from the BOARD, whose diag
         * stream is off by default (it would drown the command replies
         * otherwise -- see usb_modem.c), so turning prints on without
         * turning the stream on showed nothing and said so in a hint
         * nobody read. One command does both now. */
        uint8_t body[5];
        int32_t v;
        if (rest && !strcmp(rest, "on"))
            g_debug = 1;
        else if (rest && !strcmp(rest, "off"))
            g_debug = 0;
        else
            g_debug = !g_debug;
        v = g_debug;
        body[0] = 7;                            /* UP_CFG_DIAG_STREAM */
        memcpy(body + 1, &v, 4);
        usb_send_frame(UP_CMD_CONFIG, body, 5);
        printf("diag %s: the board's event stream is %s and prints are %s\n",
               g_debug ? "ON" : "OFF", g_debug ? "on" : "off",
               g_debug ? "on" : "off");
    } else if (!strcmp(cmd, "load") && rest) {
        usb_load_cfgf(rest);
    } else if (!strcmp(cmd, "to") && rest) {
        /* station addressing: the destination of send/bulk/sendfile */
        int id = atoi(rest);
        uint8_t p[5];
        p[0] = 27;                       /* UP_CFG_PEER */
        p[1] = (uint8_t)id; p[2] = p[3] = p[4] = 0;
        usb_send_frame(UP_CMD_CONFIG, p, 5);
        printf("%s [%s] sending to station %d\n", tstamp(), g_name, id);
    } else if (!strcmp(cmd, "peers")) {
        usb_send_frame(UP_CMD_PEERS, 0, 0);
    } else if ((!strcmp(cmd, "callsign") || !strcmp(cmd, "beacon"))
               && g_ucaps >= 0 && !(g_ucaps & UP_CAP_BEACON)) {
        printf("this firmware has no callsign beacon\n");
    } else if (!strcmp(cmd, "callsign")) {
        char call[BEACON_CALL_MAX + 1], qth[7];
        if (!rest)
            usb_send_frame(UP_CMD_CONFIG, 0, 0);   /* the query shows it */
        else if (parse_callsign(rest, call, qth) == 0)
            usb_beacon_set(call, qth);
    } else if (!strcmp(cmd, "beacon")) {
        /* `beacon [-r N]`: one now; without -r the board's beacon_rung */
        uint8_t body[2] = { UP_BEACON_SEND, 0xFF };
        int ok = 1;
        if (rest && rest[0] == '-' && rest[1] == 'r') {
            char *e;
            long v = strtol(rest + 2, &e, 10);
            ok = e != rest + 2 && v >= 0 && v <= 12;
            body[1] = (uint8_t)v;
        }
        if (ok)
            usb_send_frame(UP_CMD_BEACON, body, 2);
        else
            printf("beacon [-r <rung 0..12>]\n");
    } else if (!strcmp(cmd, "heard")) {
        heard_list();
    } else if (!strcmp(cmd, "help")) {
        tui_help();
        printf("  send <text> | sendfile <path> | bulk <n> | "
               "bcast [-r <rung>] <text> | bcastfile [-r <rung>] "
               "<path>\n  status | stats | "
               "config [<key> <val>] | load <config file> | "
               "debug [on|off] | quit\n"
               "  addressing: config station_id <1..254> | to <id> | "
               "peers\n"
               "  callsign beacon: callsign <CALL> <QTH> | beacon [-r "
               "<rung>] | heard | config beacon_auto 0|1|2, beacon_every "
               "<s>, beacon_rung <r>\n");
    } else {
        tprintf(TUI_ERR, "unknown command '%s' -- try help\n", cmd);
    }
    return 1;
}

/* Ctrl-C in USB mode is a NORMAL exit: the loop sees the flag, says
 * goodbye to the board and closes the handle, instead of the process
 * dying with the board none the wiser until its ping timeout. */
static volatile sig_atomic_t g_sigint;
static void on_sigint(int sig) { (void)sig; g_sigint = 1; }

/* The board keeps a "host attached" indication alive on our pings and
 * would otherwise drop it only HOST_ALIVE_MS after the last one.
 * Sending the goodbye costs nothing when the board is gone (the write
 * just fails), so every exit path but the read failure sends it. */
static void usb_goodbye(void)
{
    if (!g_usb)
        return;
    usb_send_frame(UP_CMD_DISCONNECT, 0, 0);
    usbh_close(g_usb);
    g_usb = 0;
}

static const char *g_cfg_path;   /* --config: applied at attach */

/* ---------------- full-screen mode (tui.h) ---------------- */

static int g_plain;              /* --plain: never take over the terminal */
static const char *g_log_path;   /* --log FILE: full-screen transcript */

static const char *const USB_CMDS[] = {
    "send", "sendfile", "bulk", "bcast", "bcastfile", "status", "stats",
    "config", "load", "debug", "to", "peers", "callsign", "beacon", "heard",
    "help", "quit", 0 };
static const char *const SOCK_CMDS[] = {
    "send", "sendfile", "bulk", "broadcast", "broadcastfile", "stream",
    "window", "tries", "compress", "tune", "callsign", "beacon",
    "beacon_auto", "beacon_every", "beacon_rung", "heard", "to", "peers",
    "debug", "status", "stats", "help", "quit", 0 };

/* Full-screen only on a terminal, both ways: scripts pipe the console and
 * parse its plain output. */
static int want_tui(void)
{
    const char *term = getenv("TERM");
    return !g_plain && isatty(0) && isatty(1) && term && strcmp(term, "dumb");
}

/* What the user typed, as a command: "/cmd ..." is one, anything else is
 * a chat message ("send <text>"). 0 = nothing to do. */
static int tui_to_command(const char *in, char *out, size_t cap)
{
    if (in[0] == '/')
        snprintf(out, cap, "%s", in + 1);
    else if (in[0])
        snprintf(out, cap, "send %s", in);
    else
        return 0;
    return 1;
}

static void tui_help(void)
{
    if (!tui_active())
        return;
    printf("  full-screen console: type a message and press Enter to send "
           "it; commands start\n"
           "  with '/' (/status, /sendfile <path>, /quit).\n"
           "  keys: Ctrl-J, Alt-Enter, or \\ then Enter: a new line in the "
           "message\n"
           "        Up/Down  between lines, then history (only lines "
           "starting with what is typed)\n"
           "        a long paste shows as [Pasted text #1 +N lines], is "
           "sent whole, and Backspace\n"
           "        removes it; the rule above the input counts a "
           "message's bytes against the limit\n"
           "        Tab      completes a /command\n"
           "        PgUp/PgDn scroll the chat; Home/End on an empty line: "
           "top/bottom\n"
           "        F2 or Ctrl-T  events pane: small, large, hidden\n"
           "        Ctrl-C   clears the line; on an empty line it quits "
           "(so does Ctrl-D)\n"
           "  the commands (with a '/' in front):\n");
}

/* the status panel: every 250 ms, built by the mode's own function */
static void status_usb(void);
static void status_socket(void);

static double mono_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void tui_status_tick(int usb)
{
    static double last;
    double now;
    if (!tui_active())
        return;
    now = mono_s();
    if (now - last < 0.25)
        return;
    last = now;
    if (usb)
        status_usb();
    else
        status_socket();
}

/* The status panel's progress bars follow the screen: a fifth of its
 * width, 10 to 40 cells (the line wraps between fields when it is
 * narrow). */
static int bar_cells(void)
{
    int w = tui_cols() / 5;
    return w < 10 ? 10 : w > 40 ? 40 : w;
}

/* A progress bar w cells wide, in eighths, with status markup. Block
 * characters where the locale can draw them (the full-screen console set
 * LC_CTYPE), '#' and '-' where it cannot. */
static void progress_bar(char *b, size_t n, double f, int w)
{
    static const char *const part[8] = {
        "", "\xe2\x96\x8f", "\xe2\x96\x8e", "\xe2\x96\x8d",
        "\xe2\x96\x8c", "\xe2\x96\x8b", "\xe2\x96\x8a", "\xe2\x96\x89"
    };
    int utf = MB_CUR_MAX > 1, cells, i, dim = 0;
    size_t o;

    if (f < 0.0)
        f = 0.0;
    if (f > 1.0)
        f = 1.0;
    cells = (int)(f * w * 8 + 0.5);
    o = (size_t)snprintf(b, n, TUI_C);
    for (i = 0; i < w && o < n; i++) {
        int c = cells - 8 * i;
        const char *g;
        if (c >= 8) {
            g = utf ? "\xe2\x96\x88" : "#";
        } else if (c > 0) {
            g = utf ? part[c] : (c >= 4 ? "#" : "-");
        } else {
            if (!dim) {
                o += (size_t)snprintf(b + o, n - o, TUI_L);
                dim = 1;
            }
            g = utf ? "\xe2\x96\x91" : "-";
        }
        if (o < n)
            o += (size_t)snprintf(b + o, n - o, "%s", g);
        if (c > 0 && c < 8 && utf && !dim && o < n) {
            /* a partial cell leaves the rest of it as background */
            o += (size_t)snprintf(b + o, n - o, TUI_L);
            dim = 1;
        }
    }
}

/* the file being SENT (both modes): 0 when there is none */
static int xfer_send_line(char *b, size_t n)
{
    char bar[256], s1[48], s3[24], tail[96] = "", nm[300];
    long shown;
    double dt, rate, f;
    int i, ours = -1;

    if (!g_xtx.active)
        return 0;
    shown = g_xtx.air_done;
    for (i = 0; i < g_xq.n; i++) {
        int k = (g_xq.head + i) % XQ_MAX;
        if (g_xq.part[k] >= 0 && g_xq.fid[k] == g_xtx.id) {
            ours = i;
            break;
        }
    }
    /* the part in flight counts once the peer acknowledges its bytes */
    if (ours == 0 && g_xs.tx_len == g_xq.len[g_xq.head])
        shown += g_xs.tx_done;
    dt = mono_s() - g_xtx.t0;
    rate = dt >= 1.0 ? (double)shown / dt : 0.0;
    f = g_xtx.air > 0 ? (double)shown / (double)g_xtx.air : 0.0;
    progress_bar(bar, sizeof(bar), f, bar_cells());
    fmt_pair(s1, sizeof(s1), shown, g_xtx.air, 0);
    if (ours > 0) {
        snprintf(tail, sizeof(tail), TUI_W "  behind %d other bulk "
                 "message%s", ours, ours == 1 ? "" : "s");
    } else if (rate > 0.5 && shown < g_xtx.air) {
        fmt_dur(s3, sizeof(s3), (double)(g_xtx.air - shown) / rate);
        snprintf(tail, sizeof(tail), TUI_L "  " TUI_V "%s" TUI_L " left",
                 s3);
    }
    snprintf(b, n, TUI_L "send    " TUI_C "%s" TUI_L "  part " TUI_V
             "%d/%d" TUI_L "  %s " TUI_V "%.0f%%" TUI_L "  %s  "
             TUI_V "%.0f B/s%s",
             short_name(nm, sizeof(nm), g_xtx.name, name_cols()),
             g_xtx.parts_done < g_xtx.n_parts ? g_xtx.parts_done + 1
                                              : g_xtx.n_parts,
             g_xtx.n_parts, bar, 100.0 * f, s1, rate, tail);
    return 1;
}

/* the file -- or a bulk message not yet known to be one -- being
 * RECEIVED (both modes): 0 when there is none */
static int xfer_recv_line(char *b, size_t n)
{
    char bar[256], s1[48], tail[64] = "", nm[300];
    double now = mono_s(), f, rate;
    int rd = g_xs.known == 1 ? g_xs.rx_done : 0;
    int rl = g_xs.known == 1 ? g_xs.rx_len : 0;
    long got, est;

    if (g_xs.known == 1 && rd > 0 && now - g_xs.rx_tch > 120.0)
        snprintf(tail, sizeof(tail), TUI_W "  nothing for %.0f s",
                 now - g_xs.rx_tch);
    if (g_rxfile.f) {        /* a file: its first part is in */
        got = g_rxfile.air + rd;
        est = g_rxfile.air + (rl > 0 ? rl : g_rxfile.part_air)
              + (long)(g_rxfile.n_parts - g_rxfile.next_part - 1)
                * g_rxfile.part_air;
        if (est < got)
            est = got;
        f = est > 0 ? (double)got / (double)est : 0.0;
        rate = now - g_rxfile.t0 >= 1.0 ? (double)got / (now - g_rxfile.t0)
                                        : 0.0;
        progress_bar(bar, sizeof(bar), f, bar_cells());
        fmt_pair(s1, sizeof(s1), got, est, 1);
        snprintf(b, n, TUI_L "receive " TUI_G "%s" TUI_L "  part " TUI_V
                 "%d/%d" TUI_L "  %s " TUI_V "%.0f%%" TUI_L "  %s  "
                 TUI_V "%.0f B/s%s",
                 short_name(nm, sizeof(nm), g_rxfile.path + 3, name_cols()),
                 g_rxfile.next_part + 1 <= g_rxfile.n_parts
                     ? g_rxfile.next_part + 1 : g_rxfile.n_parts,
                 g_rxfile.n_parts, bar, 100.0 * f, s1, rate, tail);
        return 1;
    }
    if (rd <= 0 || now - g_xs.rx_tch > 600.0)
        return 0;            /* idle, or a partial its sender abandoned */
    rate = now - g_xs.rx_t0 >= 1.0 ? (double)rd / (now - g_xs.rx_t0) : 0.0;
    if (rl > 0) {
        fmt_pair(s1, sizeof(s1), rd, rl, 0);
        progress_bar(bar, sizeof(bar), (double)rd / rl, bar_cells());
        snprintf(b, n, TUI_L "receive " TUI_G "a bulk message" TUI_L "  %s "
                 TUI_V "%.0f%%" TUI_L "  %s  " TUI_V "%.0f B/s%s",
                 bar, 100.0 * rd / rl, s1, rate, tail);
    } else {
        fmt_bytes(s1, sizeof(s1), rd);
        snprintf(b, n, TUI_L "receive " TUI_G "a bulk message" TUI_L "  "
                 TUI_V "%s" TUI_L " so far (stop-and-wait: no length)  "
                 TUI_V "%.0f B/s%s", s1, rate, tail);
    }
    return 1;
}

/* The peer's station id (addressing): the default destination, and the
 * station actually being talked to when that differs. "unaddressed"
 * when addressing is off -- then no id goes on the air at all. */
static void peer_station(char *b, size_t n, int me, int dst, int active)
{
    if (!me)
        snprintf(b, n, TUI_L "unaddressed");
    else if (!dst && !active)
        snprintf(b, n, TUI_L "station " TUI_W "none set" TUI_L
                 " (to <id>)");
    else if (active && dst && active != dst)
        snprintf(b, n, TUI_L "station " TUI_V "#%d" TUI_L " (talking to "
                 TUI_V "#%d" TUI_L " now)", dst, active);
    else
        snprintf(b, n, TUI_L "station " TUI_V "#%d", active ? active : dst);
}

/* this station's identity for the first status line: "" or text */
static void own_ident(char *b, size_t n, int id)
{
    char call[BEACON_CALL_MAX + 1], qth[7], st[24] = "";
    const char *c = g_my_call, *q = g_my_qth;
    if (!g_my_call[0] && ident_text(&g_ident, call, qth) == 0) {
        c = call;                        /* socket mode */
        q = qth;
    }
    if (id)
        snprintf(st, sizeof(st), TUI_L "   station " TUI_V "#%d", id);
    if (c[0])
        snprintf(b, n, TUI_L "   callsign " TUI_V "%s %s%s", c, q, st);
    else         /* a board forgets it at every reset: say how to set it */
        snprintf(b, n, TUI_L "   callsign " TUI_W "not set" TUI_L
                 " (/callsign CALL QTH)%s", st);
}

static void status_usb(void)
{
    static char b[10][800];
    const char *lines[10];
    char t1[48], t2[32], t3[16], me[96];
    int n = 0, i;

    own_ident(me, sizeof(me), g_ust_valid ? g_ust.station_id : 0);
    if (g_uinfo_valid)
        snprintf(b[n], sizeof(b[n]), TUI_L "board   " TUI_V "%s%s" TUI_L
                 "   firmware " TUI_V "%d.%d" TUI_L
                 "  protocol v%d   messages up to " TUI_V "%d B" TUI_L
                 "   debug %s%s", g_name, me,
                 g_uinfo.fw_ver >> 8, g_uinfo.fw_ver & 0xFF,
                 g_uinfo.proto_ver, g_umsg_max,
                 g_debug ? TUI_W : TUI_V, g_debug ? "on" : "off");
    else
        snprintf(b[n], sizeof(b[n]), TUI_L "board   " TUI_V "%s" TUI_L
                 "  serial %s   waiting for INFO", g_name,
                 usbh_serial(g_usb));
    n++;
    if (!g_ust_valid) {
        snprintf(b[n++], sizeof(b[0]), TUI_W "waiting for the board's "
                 "first status frame (one every 0.5 s)");
    } else {
        snprintf(b[n++], sizeof(b[0]), TUI_L "link    " TUI_V "%s" TUI_L
                 "   SNR " TUI_V "%s" TUI_L "   channel %s%s" TUI_L
                 "   die " TUI_V "%s",
                 rung_str(t1, sizeof(t1), g_ust.rung_now, g_ust.rung),
                 snr_str(t2, sizeof(t2), g_ust.snr_q8 / 256.0, "--"),
                 chan_word(g_ust.busy, 1),
                 g_ust.pending ? TUI_W "   awaiting ack" : "",
                 temp_str(t3, sizeof(t3), g_ust.temp_q8));
        {
            char who[200], id[96], heard[48], caps[300];
            peer_ident(who, sizeof(who), !g_ust.station_id ? 0
                       : g_ust.active ? g_ust.active : g_ust.dst);
            peer_station(id, sizeof(id), g_ust.station_id, g_ust.dst,
                         g_ust.active);
            if (g_urx_t > 0.0) {
                ago_str(t3, sizeof(t3), mono_s() - g_urx_t);
                snprintf(heard, sizeof(heard), TUI_L "   last frame "
                         TUI_V "%s" TUI_L " ago", t3);
            } else {
                snprintf(heard, sizeof(heard), TUI_L "   no frame yet");
            }
            snprintf(b[n++], sizeof(b[0]), TUI_L "peer    %s   %s%s", who,
                     id, heard);
            if (g_ust.peer_state >= 2) {
                char mr[16];
                if (g_ust.peer_max_rung1)
                    snprintf(mr, sizeof(mr), "%d", g_ust.peer_max_rung1 - 1);
                else
                    snprintf(mr, sizeof(mr), "-");
                snprintf(caps, sizeof(caps), TUI_V "%s%s%s%s%s%s" TUI_L
                         " messages " TUI_V "%u B" TUI_L "  window "
                         TUI_V "%u" TUI_L "  ceiling " TUI_V "%s" TUI_L
                         "%s",
                         (g_ust.peer_caps & 1) ? "stream " : "",
                         (g_ust.peer_caps & 2) ? "ext " : "",
                         (g_ust.peer_caps & 4) ? "ldpc " : "",
                         (g_ust.peer_caps & 8) ? "burst " : "",
                         (g_ust.peer_caps & 16) ? "bcast " : "",
                         (g_ust.peer_caps & 32) ? "bcstats " : "",
                         g_ust.peer_msg_max, g_ust.peer_win_max, mr,
                         g_ust.peer_state == 3 ? "  (handshake complete)"
                                               : "  (awaiting our reply)");
            } else {
                snprintf(caps, sizeof(caps), TUI_L "%s",
                         g_ust.peer_state == 1
                         ? "did not answer the capability probe: defaults"
                         : "capabilities unknown until the first bulk "
                           "transfer");
            }
            snprintf(b[n++], sizeof(b[0]), TUI_L "caps    %s", caps);
        }
        snprintf(b[n++], sizeof(b[0]), TUI_L "queues  ctl " TUI_V "%u"
                 TUI_L "  inter " TUI_V "%u" TUI_L "  bulk " TUI_V "%u",
                 g_ust.q_ctl, g_ust.q_inter, g_ust.q_bulk);
        i = (int)strlen(b[n - 1]);
        if (g_ubcf_f && i < (int)sizeof(b[0]))
            snprintf(b[n - 1] + i, sizeof(b[0]) - (size_t)i,
                     TUI_L "   broadcast " TUI_C "%ld/%ld B", g_ubcf_off,
                     g_ubcf_len);
        snprintf(b[n++], sizeof(b[0]), TUI_L "frames  tx " TUI_V "%u" TUI_L
                 "  rx " TUI_V "%u" TUI_L "  timeouts %s%u" TUI_L
                 "  retransmissions %s%u" TUI_L "  dropped %s%u" TUI_L
                 "   usb resyncs %u  crc errors %s%u" TUI_L
                 "   callsigns heard %d",
                 g_ust.tx_frames, g_ust.rx_frames,
                 g_ust.timeouts ? TUI_W : TUI_V, g_ust.timeouts,
                 g_ust.retransmissions ? TUI_W : TUI_V,
                 g_ust.retransmissions, g_ust.dropped ? TUI_E : TUI_V,
                 g_ust.dropped, g_up.resyncs,
                 g_up.crc_errors ? TUI_E : TUI_V, g_up.crc_errors,
                 g_heard_n);
        n += xfer_send_line(b[n], sizeof(b[0]));
        n += xfer_recv_line(b[n], sizeof(b[0]));
    }
    for (i = 0; i < n; i++)
        lines[i] = b[i];
    tui_status(lines, n);
}

static int usb_console(const char *serial)
{
    uint8_t buf[512];
    char inbuf[512];
    int inlen = 0;
    struct sigaction sa;

    g_usb = usbh_open(serial);
    if (!g_usb)
        return 1;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_sigint;          /* no SA_RESTART: read() returns */
    sigaction(SIGINT, &sa, 0);
    sigaction(SIGTERM, &sa, 0);
    up_parser_init(&g_up);
    if (want_tui()) {
        char where[96];
        snprintf(where, sizeof(where), "board %s", usbh_serial(g_usb));
        tui_init(g_name, where, g_log_path, USB_CMDS);
    }
    if (usbh_stale(g_usb))
        printf("[%s] drained %d stale bytes from a previous session\n",
               g_name, usbh_stale(g_usb));
    printf("[%s] attached to board %s -- the station runs ON the board; "
           "this is a terminal onto it. 'help' for commands.\n", g_name,
           usbh_serial(g_usb));
    usb_send_frame(UP_CMD_INFO, 0, 0);
    g_cfg_quiet = 1;                 /* our callsign, for distances */
    usb_send_frame(UP_CMD_CONFIG, 0, 0);
    if (g_cfg_path)
        usb_load_cfgf(g_cfg_path);   /* checked in main: it applies */
    if (tui_active())
        printf("type a message and press Enter to send it; commands start "
               "with '/' (/help)\n");
    printf("> ");
    fflush(stdout);

    time_t last_ping = 0;
    for (;;) {
        fd_set rf;
        struct timeval tv = { 0, 0 };
        time_t now = time(0);
        int n;
        if (g_sigint) {
            printf("\n[%s] interrupted -- detaching\n", g_name);
            usb_goodbye();
            return 0;
        }
        /* one ping a second keeps the board's "host attached" state
         * (and its LED) alive: closing this program does not unmount
         * the device, so the board would otherwise never notice */
        if (now != last_ping) {
            uint32_t tok = (uint32_t)now;
            usb_send_frame(UP_CMD_PING, &tok, 4);
            last_ping = now;
        }
        n = usbh_read(g_usb, buf, (int)sizeof(buf), 50);
        if (n < 0) {
            tprintf(TUI_ERR, "\n[%s] usb read failed -- board unplugged?\n", g_name);
            usbh_close(g_usb);       /* no goodbye: nobody to say it to */
            g_usb = 0;
            return 0;
        }
        if (n > 0)
            up_parser_push(&g_up, buf, n, usb_on_frame, 0);

        if (tui_active()) {
            static char in[TUI_INPUT_MAX + 1], cmd[TUI_INPUT_MAX + 8];
            tui_status_tick(1);
            tui_input_limit(usb_msg_max());
            tui_poll();
            while (tui_line(in, (int)sizeof(in)))
                if (tui_to_command(in, cmd, sizeof(cmd))
                    && !usb_command(cmd)) {
                    usb_goodbye();
                    return 0;
                }
            continue;
        }
        FD_ZERO(&rf);
        FD_SET(0, &rf);
        if (select(1, &rf, 0, 0, &tv) > 0) {
            ssize_t got = read(0, inbuf + inlen,
                               sizeof(inbuf) - (size_t)inlen - 1);
            char *nl;
            if (got <= 0) {
                if (got < 0 && errno == EINTR)
                    continue;       /* the flag is checked at the top */
                break;              /* EOF on stdin: a normal exit */
            }
            inlen += (int)got;
            inbuf[inlen] = 0;
            while ((nl = strchr(inbuf, '\n')) != 0) {
                *nl = 0;
                if (!usb_command(inbuf)) {
                    usb_goodbye();
                    return 0;
                }
                printf("> ");
                fflush(stdout);
                memmove(inbuf, nl + 1, strlen(nl + 1) + 1);
                inlen = (int)strlen(inbuf);
            }
        }
    }
    usb_goodbye();
    return 0;
}

/* Queue a broadcast: one preamble+header per group of BC frames, framing
 * as ofdm_phy/broadcast.py (SYNC|EOS|seq, then this frame's length). */
/* The grouping is the point: everything under "delivered" is tracked by
 * the ARQ layer and retransmitted until acknowledged, while broadcast
 * repeats nothing at all. `stream` is easy to misread as the second kind
 * -- it is not, it only changes how a burst is framed on air -- so it
 * sits with the tuning knobs, not with the transfer commands. */
static void show_help(void)
{
    printf(
"\n  transfers -- DELIVERED (tracked, retransmitted until acknowledged)\n"
"    send <text>        interactive message, jumps ahead of bulk traffic\n"
"    sendfile <path>    file transfer over burst ARQ (deflated first)\n"
"    bulk <n>           queue an n-byte test pattern\n"
"\n  transfers -- NOT DELIVERED (non-ARQ: nothing is ever repeated)\n"
"    broadcast <text>       speech/telemetry style; the receiver reports\n"
"                           what it heard and losses stay lost\n"
"    broadcastfile <path>   the same, file-sourced and binary-safe; the\n"
"                           receiver stores it as rx_broadcast.bin.\n"
"                           A broadcast cannot negotiate its rate, so if\n"
"                           the link is still at the bootstrap rung the\n"
"                           payload is HELD and the station probes the\n"
"                           peer until the ladder can carry it.\n"
"\n  tuning\n"
"    stream on|off      put a whole burst window behind ONE preamble\n"
"                       instead of one per fragment (default on). This\n"
"                       does NOT affect delivery -- every fragment is\n"
"                       still acknowledged and retransmitted; it only\n"
"                       changes framing, and falls back automatically if\n"
"                       the peer cannot follow a stream.\n"
"    window <n>         fragments per acknowledgment (ceiling; the\n"
"                       station picks below it from what lands)\n"
"    tries <n>          sends of an unanswered frame before its message\n"
"                       is dropped (default 8; 0 = retry forever)\n"
"    compress on|off    deflate files before transmitting (default on)\n"
"    tune <hz>          manual LO trim, through the trim budget\n"
"\n  identification -- the callsign beacon (the article's Beacon packet)\n"
"    callsign <CALL> <QTH>   set it (6-character locator); '-' clears\n"
"    beacon [-r <rung>]      key one now (default rung 0, EXTREME)\n"
"    beacon_auto 0|1|2       off / while active / every beacon_every s\n"
"    beacon_every <s>        the interval (default 600, at least 60)\n"
"    beacon_rung <r>         the default rung\n"
"    heard                   the callsigns heard so far\n"
"\n  diagnostics\n"
"    debug on|off       live event stream: every TX/RX, timeout, rung\n"
"                       change with the inputs that caused it, and burst\n"
"                       state transitions\n"
"    status             rung, SNR, CFO, queues, carrier sense, controller\n"
"    stats              frame counters\n"
"    help | quit\n\n");
}

/* ---- broadcast transmit ----
 *
 * A broadcast is not one keying. A payload of any size is cut into
 * successive transmissions, each a whole number of groups that fits the
 * air buffer, with the sequence number running CONTINUOUSLY across them
 * so the receiver's loss counting still works and only the final frame
 * carries EOS. Truncating instead (the first version did) silently
 * dropped 46978 of 47001 bytes and then reported success.
 */
#define BC_MAX_TX_SAMPLES 360000   /* 30 s: one polite turn on the channel */
/* Frames behind one preamble in a broadcast.
 *
 * A 400-byte broadcast once arrived as "5 frames, 12 lost" at 16 and
 * complete at 4, which looked like a group-size limit. It was not: the
 * DSP is innocent at every group size. Capturing the audio the live
 * receiver actually saw and replaying it offline showed two unrelated
 * application bugs, both now fixed --
 *   1. g_bc_left was armed from g_bc_rx_group BEFORE the SYNC descriptor
 *      that sets it was parsed, so the first group of a broadcast walked
 *      the PREVIOUS stream's block count (4), and 4 + 1 re-acquired
 *      frame is exactly the "5 frames" that was reported;
 *   2. EOS did not stop the walk, so the short FINAL group -- whose
 *      descriptor can only advertise the nominal size -- was chased to
 *      the full 16, giving 15 phantom CRC failures.
 * For the record, what was ruled out by measurement: the C transmitter
 * is bit-identical to the Python twin at 16 blocks; the C streaming
 * receiver decodes a 16-block burst 16/16 offline; the shared sample
 * ring never overran (124478 of 147456); and a per-block LLR-temperature
 * refit is worth nothing even with oracle knowledge of the answer
 * (experiments/burst_alpha_ab.py).
 *
 * 8 is the ceiling BC_MAX_GROUP imposes (bc_receive holds a whole group
 * in a static buffer), and the compile-time assertion below keeps the
 * two from drifting apart. It is not a performance ceiling: 16 was
 * measured to deliver a 14162-byte file complete once the two bugs
 * above were fixed.
 *
 * The trade-off the size sets is a non-ARQ one. A larger group amortises
 * the preamble over more frames, but nothing is retransmitted, so a
 * missed acquisition costs the whole group rather than one frame --
 * bigger groups are cheaper per frame and more expensive per failure. */
#ifndef BC_GROUP_CAP
#define BC_GROUP_CAP 8
#endif
/* The group size travels on the wire (log2 in the SYNC descriptor), so a
 * receiver using bc_receive() must be able to hold a whole group -- that
 * walker rejects group > BC_MAX_GROUP outright. Fail the build rather
 * than emit broadcasts the C receive API cannot accept. */
typedef char bc_group_cap_fits[(BC_GROUP_CAP <= BC_MAX_GROUP
                                && BC_GROUP_CAP >= 1) ? 1 : -1];

static uint8_t g_bc_src[65536];
static int g_bc_src_len, g_bc_src_off, g_bc_seq, g_bc_rung, g_bc_ptype_tx;
/* A broadcast cannot negotiate: it carries no acknowledgment, so the
 * rung is whatever the link last established, and at the bootstrap rung
 * that is EXTREME -- tens of seconds per frame. Rather than telling the
 * operator to go and make the link by hand, hold the payload and drive
 * the ladder here: a control-class message is exactly the "say something
 * back to me" probe the rate controller needs, so no new message type is
 * required. */
static int g_bc_waiting;          /* payload held until the link is up */
static double g_bc_deadline, g_bc_next_probe;
#define BC_LINK_TIMEOUT_S 180.0
#define BC_PROBE_EVERY_S 25.0

/* Bytes a single transmission can carry at this rung -- used to tell the
 * operator up front what will happen, instead of discovering it after a
 * 42-second transmission of 23 bytes. */
static int bc_bytes_per_tx(int rung, int group)
{
    int pkt_bits = 36 + 8 * 26;
    int one = tx_burst_len(ladder_mode(rung), pkt_bits, ladder_mod(rung),
                           ladder_spd(rung), group, BURST_STREAM_RESYNC);
    int per_group = group * (26 - 2) - 1;   /* SYNC frame spends one more */
    int groups;
    if (one <= 0)
        return 0;
    groups = BC_MAX_TX_SAMPLES / one;
    return groups > 0 ? groups * per_group : 0;
}

/* Build the next transmission into g_bc_air. Returns samples, or 0 when
 * the payload is exhausted. */
static int bc_build_next(void)
{
    static uint8_t blocks[8 * 2600], packed[8 * 2600];
    uint8_t payload[26];
    int cap0 = 26 - 3, cap = 26 - 2;

    g_bc_pending = 0;
    while (g_bc_src_off < g_bc_src_len) {
        int nf = 0, pkt_n = 0, first = 1, n, i;
        while (nf < g_bc_group && g_bc_src_off < g_bc_src_len) {
            int take = first ? cap0 : cap;
            int flags = first ? 0x80 : 0;
            if (take > g_bc_src_len - g_bc_src_off)
                take = g_bc_src_len - g_bc_src_off;
            if (g_bc_src_off + take >= g_bc_src_len)
                flags |= 0x40;               /* EOS: the very last frame */
            memset(payload, 0, sizeof(payload));
            payload[0] = (uint8_t)(flags | (g_bc_seq & 0x3F));
            payload[1] = (uint8_t)take;
            if (first) {
                /* log2(group) << 4 | payload type -- the receiver cannot
                 * guess the group size, and guessing wrong costs it every
                 * frame after the first of each group */
                int gc = 0, g = g_bc_group;
                while (g > 1) { g >>= 1; gc++; }
                payload[2] = (uint8_t)((gc << 4) | (g_bc_ptype_tx & 0x0F));
            }
            memcpy(payload + (first ? 3 : 2), g_bc_src + g_bc_src_off,
                   (size_t)take);
            pkt_n = data_encode(0, payload, 26, blocks + (size_t)nf * 2600);
            g_bc_src_off += take;
            g_bc_seq++;
            nf++;
            first = 0;
        }
        for (i = 0; i < nf; i++)
            memcpy(packed + (size_t)i * pkt_n, blocks + (size_t)i * 2600,
                   (size_t)pkt_n);
        n = build_streamed(g_bc_rung, packed, pkt_n, nf, PKT_TYP_BCAST,
                           BURST_STREAM_RESYNC, TX_FEC_CC2,
                           g_bc_air + g_bc_pending,
                           (int)(sizeof(g_bc_air) / sizeof(g_bc_air[0]))
                               - g_bc_pending);
        if (n <= 0) {
            tprintf(TUI_ERR, "%s [%s] broadcast: PHY refused a group at rung %d\n",
                   tstamp(), g_name, g_bc_rung);
            g_bc_src_off = g_bc_src_len;
            break;
        }
        g_bc_pending += n;
        if (g_bc_pending + n > BC_MAX_TX_SAMPLES)
            break;                            /* this turn is full */
    }
    return g_bc_pending;
}

/* Begin transmitting a held payload at the rung the link now has.
 * Returns 0 if the rung still will not carry it. */
static int bc_start(int rung)
{
    int per_tx, n_tx;

    g_bc_group = BC_GROUP_CAP;
    while (g_bc_group > 1
           && tx_burst_len(ladder_mode(rung), 36 + 8 * 26, ladder_mod(rung),
                           ladder_spd(rung), g_bc_group,
                           BURST_STREAM_RESYNC) > BC_MAX_TX_SAMPLES)
        g_bc_group /= 2;
    per_tx = bc_bytes_per_tx(rung, g_bc_group);
    if (per_tx <= 0)
        return 0;

    g_bc_src_off = 0;
    g_bc_seq = 0;
    g_bc_rung = rung;
    g_bc_pending = g_bc_sent = 0;
    g_bc_waiting = 0;
    n_tx = (g_bc_src_len + per_tx - 1) / per_tx;
    tprintf(TUI_TX, "\n%s [%s] broadcast starting: %d bytes at rung %d, %d frame(s) "
           "per group, ~%d transmission(s), ~%.0f s of air in total "
           "(non-ARQ, nothing will be repeated)\n> ", tstamp(), g_name,
           g_bc_src_len, rung, g_bc_group, n_tx,
           (double)n_tx * BC_MAX_TX_SAMPLES / FS);
    fflush(stdout);
    return 1;
}

/* Called from the main loop while a payload is held: probe the peer with
 * control-class traffic until the rate ladder is high enough to carry
 * the broadcast, then start it. */
static void bc_poll_link(double now)
{
    static const uint8_t probe[] = "LINK";
    int rung = g_st.stats.last_rung;

    if (!g_bc_waiting)
        return;
    if (rung >= BURST_MIN_RUNG && bc_start(rung))
        return;
    if (now > g_bc_deadline) {
        tprintf(TUI_ERR, "\n%s [%s] broadcast: gave up after %.0f s -- the link is "
               "still at rung %d, which cannot carry a broadcast\n> ",
               tstamp(), g_name, BC_LINK_TIMEOUT_S, rung);
        fflush(stdout);
        g_bc_waiting = 0;
        g_bc_src_len = 0;
        return;
    }
    if (now >= g_bc_next_probe) {
        g_bc_next_probe = now + BC_PROBE_EVERY_S;
        /* control class: highest priority, and a frame the peer answers,
         * which is what moves the ladder */
        if (station_submit(&g_st, probe, (int)sizeof(probe) - 1,
                           QOS_CONTROL) == 0) {
            tprintf(TUI_EVENT, "\n%s [%s] broadcast: link at rung %d, probing to bring "
                   "it up...\n> ", tstamp(), g_name, rung);
            fflush(stdout);
        }
    }
}

static void cmd_broadcast_bytes(const uint8_t *data, int len, int rung,
                                int ptype)
{
    if (len <= 0)
        return;
    if (len > (int)sizeof(g_bc_src)) {
        tprintf(TUI_ERR, "%s [%s] broadcast: %d bytes exceeds the %zu-byte cap\n",
               tstamp(), g_name, len, sizeof(g_bc_src));
        return;
    }
    memcpy(g_bc_src, data, (size_t)len);
    g_bc_src_len = len;
    g_bc_ptype_tx = ptype;
    g_bc_src_off = g_bc_seq = 0;
    g_bc_pending = g_bc_sent = 0;

    if (rung >= BURST_MIN_RUNG && bc_start(rung))
        return;
    /* Hold it and bring the link up ourselves rather than handing the
     * operator a chore. */
    g_bc_waiting = 1;
    g_bc_deadline = now_t() + BC_LINK_TIMEOUT_S;
    g_bc_next_probe = 0.0;
    tprintf(TUI_TX, "%s [%s] broadcast held: %d bytes waiting for the link (rung %d "
           "cannot carry it); probing the peer, giving up after %.0f s\n",
           tstamp(), g_name, len, rung, BC_LINK_TIMEOUT_S);
}

static void cmd_broadcast(const char *text, int rung)
{
    cmd_broadcast_bytes((const uint8_t *)text, (int)strlen(text), rung,
                        BC_PT_TELEMETRY);
}

/* Broadcast a file: same non-ARQ path, binary-safe. Nothing here is
 * acknowledged or repeated, so what the receiver misses is gone -- it
 * is the right carrier for telemetry or coded speech, and the wrong one
 * for anything that has to arrive intact. Use sendfile for that. */
static void cmd_broadcastfile(const char *path, int rung)
{
    static uint8_t buf[65536];
    FILE *f = fopen(path, "rb");
    long sz;
    size_t got;

    if (!f) {
        tprintf(TUI_ERR, "%s [%s] broadcastfile: cannot open %s\n", tstamp(), g_name,
               path);
        return;
    }
    fseek(f, 0, SEEK_END);
    sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0 || sz > (long)sizeof(buf)) {
        tprintf(TUI_ERR, "%s [%s] broadcastfile: %s is %ld bytes, cap is %zu\n",
               tstamp(), g_name, path, sz, sizeof(buf));
        fclose(f);
        return;
    }
    got = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    if (got != (size_t)sz) {
        tprintf(TUI_ERR, "%s [%s] broadcastfile: read error\n", tstamp(), g_name);
        return;
    }
    tprintf(TUI_TX, "%s [%s] broadcasting %s (%ld bytes, no delivery guarantee)\n",
           tstamp(), g_name, path, sz);
    cmd_broadcast_bytes(buf, (int)sz, rung, BC_PT_OPAQUE);
}

static int g_compress = 1; /* deflate files before transmitting */

static void cmd_sendfile(const char *path)
{
    const int dst = g_st.default_dst;   /* fixed for the whole file */
    char nm[300];
    static uint8_t env[ST_MSG_MAX];
    static uint8_t src[FILE_MAX_SRC], zbuf[FILE_MAX_SRC];
    const uint8_t *body;
    const char *base = strrchr(path, '/');
    FILE *f = fopen(path, "rb");
    long fsz;
    uLongf zlen = 0;
    int head, n_parts, p, q_free, magic = FILE_MAGIC_W, body_len;

    base = base ? base + 1 : path;
    if (g_xtx.active) {
        tprintf(TUI_ERR, "%s [%s] sendfile: '%s' is still in progress (%d of "
                "%d parts delivered)\n", tstamp(), g_name,
                short_name(nm, sizeof(nm), g_xtx.name, LINE_NAME_COLS),
                g_xtx.parts_done, g_xtx.n_parts);
        if (f)
            fclose(f);
        return;
    }
    if (!f) {
        tprintf(TUI_ERR, "%s [%s] sendfile: cannot open %s\n", tstamp(), g_name, path);
        return;
    }
    fseek(f, 0, SEEK_END);
    fsz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsz < 0 || fsz > FILE_MAX_SRC) {
        tprintf(TUI_ERR, "%s [%s] sendfile: %s is %ld bytes, cap is %d\n", tstamp(),
               g_name, path, fsz, FILE_MAX_SRC);
        fclose(f);
        return;
    }
    if (fsz > 0 && fread(src, 1, (size_t)fsz, f) != (size_t)fsz) {
        tprintf(TUI_ERR, "%s [%s] sendfile: read error\n", tstamp(), g_name);
        fclose(f);
        return;
    }
    fclose(f);

    /* compress the whole file once; keep it only if it actually shrank
     * (already-compressed payloads inflate slightly under deflate) */
    body = src;
    body_len = (int)fsz;
    if (g_compress && fsz > 0) {
        zlen = compressBound((uLong)fsz);
        if (zlen <= sizeof(zbuf)
            && compress2(zbuf, &zlen, src, (uLong)fsz, 9) == Z_OK
            && (long)zlen < fsz) {
            body = zbuf;
            body_len = (int)zlen;
            magic = FILE_MAGIC_WZ;
        }
    }

    head = 1 + (int)strlen(FILE_TAG) + (int)strlen(base) + 1 + 4;
    n_parts = body_len <= 0 ? 1
                            : (body_len + FILE_PART_DATA - 1) / FILE_PART_DATA;
    /* Negotiate before committing. ctl_tx_rung() decays the rung by one
     * step per STALE_S of peer silence, so a transfer started after a
     * quiet spell opens at a rung the link has not actually been tested
     * at -- measured, a 37.0 s frame at rung 4 where the very next
     * exchange settled at rung 12 and 5.1 s. One control frame costs
     * under a second and is answered, which is what moves the ladder, so
     * probe first and let the bulk queue behind it. */
    {
        /* peer_req_time starts at the -1e9 sentinel, so "never heard from"
         * must be TESTED for, not subtracted from -- doing the arithmetic
         * anyway printed "peer last reported 1000000058 s ago". Same rule
         * the link layer already follows for last_rx_seq. */
        int never = g_st.ctl.peer_req_time < -1e8;
        double age = never ? 0.0 : now_t() - g_st.ctl.peer_req_time;

        if (never || age > BULK_PROBE_STALE_S) {
            static const uint8_t probe[] = "LINK";
            if (station_submit(&g_st, probe, (int)sizeof(probe) - 1,
                               QOS_CONTROL) == 0) {
                if (never)
                    printf("%s [%s] sendfile: peer has not reported yet"
                           " -- probing before committing the transfer\n",
                           tstamp(), g_name);
                else
                    printf("%s [%s] sendfile: peer last reported %.0f s"
                           " ago -- probing before committing the"
                           " transfer\n", tstamp(), g_name, age);
                fflush(stdout);
            }
        }
    }

    q_free = ST_MAX_MSGS - g_st.qcount[QOS_BULK];
    /* the message store is a capacity too: check it here so a file is
     * refused whole rather than half submitted (see ST_POOL_SLOTS) */
    if (station_pool_free(&g_st) < q_free)
        q_free = station_pool_free(&g_st);
    if (n_parts > 65535 || n_parts > q_free) {
        tprintf(TUI_ERR, "%s [%s] sendfile: %s is %ld bytes (%d on air) = %d parts, "
               "but only %d queue slots free (max %d bytes now)\n", tstamp(),
               g_name, path, fsz, body_len, n_parts, q_free,
               q_free * FILE_PART_DATA);
        return;
    }

    if (g_st.my_id && !dst) {
        tprintf(TUI_ERR, "%s [%s] sendfile: no destination -- 'to N' first\n",
               tstamp(), g_name);
        return;
    }
    env[0] = (uint8_t)magic;
    memcpy(env + 1, FILE_TAG, strlen(FILE_TAG));
    memcpy(env + 1 + strlen(FILE_TAG), base, strlen(base) + 1);
    xfer_file_start(base, fsz, (long)n_parts * head + body_len, n_parts);
    for (p = 0; p < n_parts; p++) {
        int dlen = body_len - p * FILE_PART_DATA;
        if (dlen > FILE_PART_DATA)
            dlen = FILE_PART_DATA;
        if (dlen < 0)
            dlen = 0;
        env[head - 4] = (uint8_t)p;
        env[head - 3] = (uint8_t)(p >> 8);
        env[head - 2] = (uint8_t)n_parts;
        env[head - 1] = (uint8_t)(n_parts >> 8);
        memcpy(env + head, body + (size_t)p * FILE_PART_DATA, (size_t)dlen);
        /* every part to the destination the file started with */
        if (station_submit_to(&g_st, dst, env, head + dlen, QOS_BULK)
            != 0) {
            tprintf(TUI_ERR, "%s [%s] sendfile: queue full at part %d\n", tstamp(),
                   g_name, p + 1);
            g_xtx.active = 0;    /* the parts already queued go unwatched */
            return;
        }
        xfer_submitted(p, head + dlen);
    }
    if (magic == FILE_MAGIC_WZ)
        tprintf(TUI_TX, "%s [%s] queued file '%s' (%ld bytes -> %d on air, %.2fx, "
               "%d part%s, burst-ARQ bulk)\n", tstamp(), g_name, base, fsz,
               body_len, (double)fsz / (double)body_len, n_parts,
               n_parts == 1 ? "" : "s");
    else
        tprintf(TUI_TX, "%s [%s] queued file '%s' (%ld bytes, %d part%s, burst-ARQ "
               "bulk)\n", tstamp(), g_name, base, fsz, n_parts,
               n_parts == 1 ? "" : "s");
}

/* oscillator fine-tune actuator: the virtual channel has no trimmable
 * LO, so this stub only reports what real hardware (VCTCXO DAC, CAT
 * clarifier) would be asked to do */
/* socket mode's delivery report: the local station, read directly */
static void xfer_poll_local(void)
{
    int td, tl, rd, rl;
    station_tx_progress(&g_st, &td, &tl);
    station_rx_progress(&g_st, &rd, &rl);
    xfer_report((unsigned)g_st.stats.msgs_acked[QOS_BULK] & 0xFFFFu,
                (unsigned)g_st.stats.msgs_dropped[QOS_BULK] & 0xFFFFu,
                td, tl, rd, rl);
    mq_report((unsigned)g_st.stats.msgs_acked[QOS_INTERACTIVE] & 0xFFFFu,
              (unsigned)g_st.stats.msgs_dropped[QOS_INTERACTIVE] & 0xFFFFu,
              g_st.qcount[QOS_INTERACTIVE]);
}

static void lo_trim(void *ctx, double hz)
{
    (void)ctx;
    tprintf(TUI_EVENT, "%s [%s] LO trim %+.1f Hz (accumulated %+.1f Hz)\n", tstamp(),
           g_name, hz, station_freq_trim_total(&g_st) + hz);
}

/* station addressing in local mode: --id N (0 = off) */
static int g_local_id;

static void handle_command(char *line)
{
    if (!strncmp(line, "to ", 3)) {
        int id = atoi(line + 3);
        if (!g_st.my_id)
            printf("%s [%s] addressing is off -- start with --id N\n",
                   tstamp(), g_name);
        else if (station_set_dst(&g_st, id) != 0)
            printf("%s [%s] to: 1..254\n", tstamp(), g_name);
        else
            printf("%s [%s] sending to station %d\n", tstamp(), g_name,
                   id);
    } else if (!strcmp(line, "peers")) {
        int k, id;
        printf("%s [%s] station %d, sending to %d, talking to %d\n",
               tstamp(), g_name, g_st.my_id, g_st.default_dst,
               g_st.peer_id);
        for (k = 0; (id = station_peer_at(&g_st, k)) != 0; k++) {
            st_link_t l;
            if (!station_peer_link(&g_st, id, &l))
                continue;
            printf("  station %3d%s  heard %s  SNR %+5.1f dB  send at %2d"
                   "  rx %d tx %d\n", id, id == g_st.peer_id ? " *" : "  ",
                   l.heard_t < 0 ? "never" : "yes", l.last_snr,
                   station_peer_tx_rung(&g_st, id, now_t()), l.n_rx, l.n_tx);
        }
    } else if (!strncmp(line, "send ", 5)) {
        const char *msg = line + 5;
        if ((int)strlen(msg) > ST_MSG_MAX)
            tprintf(TUI_ERR, "%s [%s] message is %d bytes; one holds %d\n",
                    tstamp(), g_name, (int)strlen(msg), ST_MSG_MAX);
        else if (station_submit(&g_st, (const uint8_t *)msg,
                                (int)strlen(msg), QOS_INTERACTIVE) != 0)
            tprintf(TUI_ERR, "%s [%s] queue full\n", tstamp(), g_name);
        else if (tui_active())
            mq_submitted(tui_msg(TUI_TXMSG, own_label(), (const uint8_t *)msg,
                                 (int)strlen(msg), TUI_MS_QUEUED));
        else
            printf("%s [%s] queued %zu bytes (interactive)\n", tstamp(),
                   g_name, strlen(msg));
    } else if (!strncmp(line, "sendfile ", 9)) {
        cmd_sendfile(line + 9);
    } else if (!strncmp(line, "bulk ", 5)) {
        int n = atoi(line + 5), i;
        uint8_t buf[ST_MSG_MAX];
        if (n < 1 || n > ST_MSG_MAX) {
            tprintf(TUI_ERR, "[%s] bulk size 1..%d\n", g_name, ST_MSG_MAX);
            return;
        }
        for (i = 0; i < n; i++)
            buf[i] = (uint8_t)(i * 13 + 7);
        if (station_submit(&g_st, buf, n, QOS_BULK) == 0) {
            xfer_submitted(-1, n);
            tprintf(TUI_TX, "[%s] queued %d-byte test pattern (bulk)\n", g_name, n);
        }
    } else if (!strcmp(line, "debug on")) {
        g_debug = 1;
        printf("%s [%s] diagnostic event stream ON\n", tstamp(), g_name);
    } else if (!strcmp(line, "debug off")) {
        g_debug = 0;
        printf("%s [%s] diagnostic event stream OFF\n", tstamp(), g_name);
    } else if (!strncmp(line, "tries ", 6)) {
        int n = atoi(line + 6);
        g_st.max_tries = n < 0 ? 0 : n > 100 ? 100 : n;
        if (g_st.max_tries)
            printf("%s [%s] retransmission limit = %d send%s per frame\n",
                   tstamp(), g_name, g_st.max_tries,
                   g_st.max_tries == 1 ? "" : "s");
        else
            printf("%s [%s] retransmission limit OFF (retry forever)\n",
                   tstamp(), g_name);
    } else if (!strncmp(line, "window ", 7)) {
        int w = atoi(line + 7);
        if (w < 0)
            w = 0;
        if (w > BURST_STREAM_MAX)
            w = BURST_STREAM_MAX;
        g_st.burst_window = w;
        printf("%s [%s] burst window = %d fragment%s per acknowledgment "
               "(stream cap %d)\n", tstamp(), g_name, w,
               w == 1 ? "" : "s", BURST_STREAM_MAX);
    } else if (!strncmp(line, "broadcastfile ", 14)) {
        cmd_broadcastfile(line + 14, g_st.stats.last_rung >= 0
                                         ? g_st.stats.last_rung : 7);
    } else if (!strncmp(line, "broadcast ", 10)) {
        cmd_broadcast(line + 10, g_st.stats.last_rung >= 0
                                     ? g_st.stats.last_rung : 7);
    } else if (!strcmp(line, "compress on")
               || !strcmp(line, "compress off")) {
        g_compress = line[9] == 'o' && line[10] == 'n';
        printf("%s [%s] file compression %s\n", tstamp(), g_name,
               g_compress ? "ON (deflate)" : "OFF");
    } else if (!strcmp(line, "stream on") || !strcmp(line, "stream off")) {
        g_st.burst_stream = line[7] == 'o' && line[8] == 'n';
        printf("%s [%s] streamed burst windows %s\n", tstamp(), g_name,
               g_st.burst_stream ? "ON" : "OFF (one preamble per fragment)");
    } else if (!strncmp(line, "tune ", 5)) {
        double d = station_freq_trim(&g_st, atof(line + 5));
        printf("%s [%s] manual LO trim: applied %+.1f Hz, total %+.1f Hz\n",
               tstamp(), g_name, d, station_freq_trim_total(&g_st));
    } else if (!strcmp(line, "callsign") || !strncmp(line, "callsign ", 9)) {
        char call[BEACON_CALL_MAX + 1], qth[7];
        if (!line[8]) {
            if (ident_text(&g_ident, call, qth) == 0)
                printf("%s [%s] callsign %s qth %s, beacon_auto %d every "
                       "%u s, rung %d\n", tstamp(), g_name, call, qth,
                       g_ident.auto_mode, (unsigned)g_ident.every_s,
                       g_ident.rung);
            else
                printf("%s [%s] no callsign set\n", tstamp(), g_name);
        } else if (parse_callsign(line + 9, call, qth) == 0) {
            if (!call[0]) {
                ident_clear(&g_ident);
                printf("%s [%s] callsign cleared\n", tstamp(), g_name);
            } else {
                ident_set(&g_ident, call, qth);
                printf("%s [%s] callsign %s qth %s\n", tstamp(), g_name,
                       call, qth);
            }
            ident_sync();       /* declared in the capability record */
        }
    } else if (!strcmp(line, "beacon") || !strncmp(line, "beacon -r", 9)) {
        int r = line[6] ? atoi(line + 9) : g_ident.rung;
        if (!g_ident.set)
            printf("%s [%s] beacon: no callsign set (callsign CALL QTH)\n",
                   tstamp(), g_name);
        else if (r < 0 || r > ladder_n() - 1)
            printf("beacon [-r <rung 0..%d>]\n", ladder_n() - 1);
        else {
            g_ident_req = r;
            printf("%s [%s] callsign beacon queued at rung %d\n", tstamp(),
                   g_name, r);
        }
    } else if (!strncmp(line, "beacon_auto ", 12)) {
        printf("%s [%s] beacon_auto %d\n", tstamp(), g_name,
               ident_set_auto(&g_ident, atoi(line + 12)));
    } else if (!strncmp(line, "beacon_every ", 13)) {
        printf("%s [%s] beacon_every %d s\n", tstamp(), g_name,
               ident_set_every(&g_ident, atoi(line + 13)));
    } else if (!strncmp(line, "beacon_rung ", 12)) {
        printf("%s [%s] beacon_rung %d\n", tstamp(), g_name,
               ident_set_rung(&g_ident, atoi(line + 12), ladder_n()));
    } else if (!strcmp(line, "heard")) {
        heard_list();
    } else if (!strcmp(line, "status")) {
        show_status();
    } else if (!strcmp(line, "stats")) {
        show_stats();
    } else if (!strcmp(line, "quit") || !strcmp(line, "exit")) {
        exit(0);
    } else if (!strcmp(line, "help") || !strcmp(line, "?")) {
        tui_help();
        show_help();
    } else if (line[0]) {
        tprintf(TUI_ERR, "%s [%s] unknown command '%s' -- type 'help'\n", tstamp(),
               g_name, line);
    }
}

static void status_socket(void)
{
    static char b[10][800];
    const char *lines[10];
    char t1[32], t2[32], t3[32], t4[16], t5[16], rf[300], me[96];
    link_diag_t ld;
    double t = now_t(), p = g_busy_acc / BUSY_WIN;
    int n = 0, i, busy = p > BUSY_RATIO * BUSY_RATIO * g_noise_floor;
    /* (channel_busy() itself is not called here: its floor tracking
     * counts calls, and a display must not move it) */

    ctl_diag(&g_st.ctl, t, &ld);
    own_ident(me, sizeof(me), g_st.my_id);
    snprintf(b[n++], sizeof(b[0]), TUI_L "station " TUI_V "%s%s" TUI_L
             "   audio clock " TUI_V "%.1f s" TUI_L "%s" TUI_L
             "   debug %s%s", g_name, me, t,
             g_st.my_id ? "" : "   addressing off",
             g_debug ? TUI_W : TUI_V, g_debug ? "on" : "off");
    if (g_txing)
        snprintf(t1, sizeof(t1), TUI_E "TRANSMITTING" TUI_L " %.1f s left",
                 g_tx_end_t - t);
    else
        snprintf(t1, sizeof(t1), "%s", busy ? TUI_W "BUSY" : TUI_G "idle");
    snprintf(b[n++], sizeof(b[0]), TUI_L "channel %s" TUI_L "   level "
             TUI_V "%+.1f dB" TUI_L " over the floor (busy above %.1f dB)"
             "   last frame SNR " TUI_V "%s" TUI_L "  CFO " TUI_V
             "%+.1f Hz", t1, 10.0 * log10(p / g_noise_floor + 1e-9),
             20.0 * log10(BUSY_RATIO),
             snr_str(t2, sizeof(t2), g_last_snr, "--"), g_last_cfo);
    snprintf(b[n++], sizeof(b[0]), TUI_L "link    rung " TUI_V "%s" TUI_L
             "%s  peer asks " TUI_V "%d" TUI_L "  we ask " TUI_V "%d"
             TUI_L "  cap " TUI_V "%s" TUI_L "  losses %s%d" TUI_L
             "  SNR peer " TUI_V "%s" TUI_L " ours " TUI_V "%s" TUI_L
             "  heard %s%s",
             ld.rung < 0 ? "none yet"
                         : (snprintf(t4, sizeof(t4), "%d", ld.rung), t4),
             ld.rung < 0 ? ""
                         : (snprintf(t5, sizeof(t5), " (%.0f bit/s)",
                                     ladder_rate(ld.rung)), t5),
             ld.peer_req, ld.my_req, cap_str(t3, sizeof(t3), ld.cap),
             ld.losses ? TUI_W : TUI_V, ld.losses,
             snr_str(t1, sizeof(t1), ld.peer_report_db, "--"),
             snr_str(t2, sizeof(t2), ld.filtered_snr, "--"),
             age_str(rf, sizeof(rf), ld.rx_age_s),
             ld.rx_age_s >= 1e8 ? "" : " ago");
    {
        char who[200], id[96];
        peer_ident(who, sizeof(who), !g_st.my_id ? 0
                   : g_st.peer_id ? g_st.peer_id : g_st.default_dst);
        peer_station(id, sizeof(id), g_st.my_id, g_st.default_dst,
                     g_st.peer_id);
        snprintf(b[n++], sizeof(b[0]), TUI_L "peer    %s   %s", who, id);
    }
    snprintf(b[n++], sizeof(b[0]), TUI_L "queues  ctl " TUI_V "%d" TUI_L
             "  inter " TUI_V "%d" TUI_L "  bulk " TUI_V "%d" TUI_L "%s"
             "   delivered " TUI_V "%d" TUI_L "   store " TUI_V "%d/%d",
             g_st.qcount[0], g_st.qcount[1], g_st.qcount[2],
             g_st.pending.active ? TUI_W "   awaiting ack" : "",
             g_st.delivered_n, g_st.pool_used, ST_POOL_SLOTS);
    snprintf(b[n++], sizeof(b[0]), TUI_L "frames  tx " TUI_V "%d" TUI_L
             "  rx " TUI_V "%d" TUI_L "  timeouts %s%d" TUI_L
             "  retransmissions %s%d" TUI_L "  dropped %s%d" TUI_L
             "   decoded " TUI_V "%d" TUI_L " of %d receiver events",
             g_st.stats.tx_frames, g_st.stats.rx_frames,
             g_st.stats.timeouts ? TUI_W : TUI_V, g_st.stats.timeouts,
             g_st.stats.retransmissions ? TUI_W : TUI_V,
             g_st.stats.retransmissions,
             g_st.stats.dropped ? TUI_E : TUI_V, g_st.stats.dropped,
             g_rx_ok, g_rx_events);
    i = snprintf(b[n], sizeof(b[0]), TUI_L "transit");
    if (g_bc_waiting)
        i += snprintf(b[n] + i, sizeof(b[0]) - (size_t)i, TUI_W
                      "   broadcast held" TUI_L " for the link (%d B)",
                      g_bc_src_len);
    else if (g_bc_src_off < g_bc_src_len)
        i += snprintf(b[n] + i, sizeof(b[0]) - (size_t)i, TUI_L
                      "   broadcasting " TUI_C "%d/%d B" TUI_L " at rung %d",
                      g_bc_src_off, g_bc_src_len, g_bc_rung);
    if (g_bc_frames && i < (int)sizeof(b[0]))
        i += snprintf(b[n] + i, sizeof(b[0]) - (size_t)i, TUI_L
                      "   broadcast in " TUI_G "%d frames" TUI_L ", %d lost",
                      g_bc_frames, g_bc_lost);
    if (!strcmp(b[n], TUI_L "transit")) {
        if (!g_xtx.active && !g_rxfile.f)
            snprintf(b[n], sizeof(b[0]), TUI_L "transit nothing in flight");
        else
            n--;             /* the transfer lines say it */
    }
    n++;
    n += xfer_send_line(b[n], sizeof(b[0]));
    n += xfer_recv_line(b[n], sizeof(b[0]));
    for (i = 0; i < n; i++)
        lines[i] = b[i];
    tui_status(lines, n);
}

/* ---------------- main loop ---------------- */

int main(int argc, char **argv)
{
    struct sockaddr_un sa;
    /* receive_burst stays NULL: this app decodes with the streaming
     * receiver, which continues a burst through rxs_continue_burst()
     * rather than re-running a whole recording */
    station_phy_t phy = { 0, phy_build, phy_receive_unused,
                          phy_build_burst, 0 };
    int16_t chunk[4096];

    {   /* --plain and --log FILE, anywhere on the line */
        int i;
        for (i = 1; i < argc; i++) {
            int take = 0;
            if (!strcmp(argv[i], "--plain")) {
                g_plain = 1;
                take = 1;
            } else if (!strcmp(argv[i], "--log") && i + 1 < argc) {
                g_log_path = argv[i + 1];
                take = 2;
            }
            if (take) {
                memmove(argv + i, argv + i + take,
                        (size_t)(argc - i - take + 1) * sizeof(*argv));
                argc -= take;
                i--;
            }
        }
    }
    {   /* --config FILE / --check-config FILE, anywhere on the line */
        int i, check = 0;
        for (i = 1; i < argc; i++) {
            if (strcmp(argv[i], "--config") && strcmp(argv[i], "--check-config"))
                continue;
            if (i + 1 >= argc) {
                fprintf(stderr, "%s needs a file\n", argv[i]);
                return 2;
            }
            check = !strcmp(argv[i], "--check-config");
            g_cfg_path = argv[i + 1];
            memmove(argv + i, argv + i + 2,
                    (size_t)(argc - i - 1) * sizeof(*argv)); /* keeps NULL */
            argc -= 2;
            i--;
        }
        if (g_cfg_path) {
            static cfgf_ent_t ents[CFGF_MAX];
            int n, errs = cfgf_load(g_cfg_path, ents, &n);
            if (errs) {
                printf("%s: %d error(s) -- not attaching\n", g_cfg_path,
                       errs);
                return 2;
            }
            if (check) {
                for (i = 0; i < n; i++)
                    if (ents[i].key == CFGF_CALLSIGN)
                        printf("callsign %s %s\n", ents[i].call,
                               ents[i].qth);
                    else
                        printf("config %s %d\n", ents[i].name,
                               (int)ents[i].val);
                printf("%s: %d setting(s), ok\n", g_cfg_path, n);
                return 0;
            }
            if (argc < 2 || strcmp(argv[1], "--usb")) {
                fprintf(stderr, "--config applies to --usb mode (the "
                                "settings live on the board)\n");
                return 2;
            }
        }
    }
    if (argc < 2) {
        fprintf(stderr,
                "usage: %s <device.sock> [name] [--id N] [--callsign CALL QTH]\n"
                "          [--beacon-auto 0|1|2] [--beacon-every S]\n"
                "                                   virtual channel mode; --id turns"
                " on addressing\n"
                "       %s --usb [serial] [name] [--config FILE]\n"
                "                                   USB modem mode; FILE is applied"
                " at attach\n"
                "       %s --check-config FILE      check a config file, no board\n"
                "       %s --list                   enumerate USB modems\n"
                "  on a terminal the console is full-screen (status, events,"
                " chat);\n"
                "  --plain keeps the line console, --log FILE keeps a full"
                " transcript\n",
                argv[0], argv[0], argv[0], argv[0]);
        return 1;
    }
    if (!strcmp(argv[1], "--list"))
        return usbh_list() > 0 ? 0 : 1;
    if (!strcmp(argv[1], "--usb")) {
        const char *serial = 0;
        int ai = 2;
        /* a 24-hex-char token is a serial; anything else is the name */
        if (argc > ai && strlen(argv[ai]) == 24
            && strspn(argv[ai], "0123456789abcdefABCDEF") == 24)
            serial = argv[ai++];
        if (argc > ai)
            g_name = argv[ai];
        else if (serial)
            /* FIRST 4 of the serial, not the last: the UID's tail is
             * the wafer/lot ID, identical for chips from one wafer --
             * both stand boards end in ...3436 and printed the same
             * name. The head is the die coordinate, which differs. */
            g_name = strndup(serial, 4);
        return usb_console(serial);
    }
    ident_init(&g_ident);
    {   /* --id N (station addressing), anywhere after the socket; the
         * callsign beacon's --callsign CALL QTH, --beacon-auto N and
         * --beacon-every S likewise */
        int i;
        for (i = 2; i < argc; i++) {
            int take = 0;
            if (!strcmp(argv[i], "--id") && i + 1 < argc) {
                g_local_id = atoi(argv[i + 1]);
                take = 2;
            } else if (!strcmp(argv[i], "--callsign") && i + 2 < argc) {
                if (ident_set(&g_ident, argv[i + 1], argv[i + 2]) != 0) {
                    fprintf(stderr, "--callsign CALL QTH: 1-10 of A-Z 0-9 "
                                    "/, a 6-character locator\n");
                    return 2;
                }
                take = 3;
            } else if (!strcmp(argv[i], "--beacon-auto") && i + 1 < argc) {
                ident_set_auto(&g_ident, atoi(argv[i + 1]));
                take = 2;
            } else if (!strcmp(argv[i], "--beacon-every") && i + 1 < argc) {
                ident_set_every(&g_ident, atoi(argv[i + 1]));
                take = 2;
            }
            if (take) {
                memmove(argv + i, argv + i + take,
                        (size_t)(argc - i - take + 1) * sizeof(*argv));
                argc -= take;
                i--;
            }
        }
    }
    if (argc >= 3)
        g_name = argv[2];

    g_fd = socket(AF_UNIX, SOCK_STREAM, 0);
    memset(&sa, 0, sizeof(sa));
    sa.sun_family = AF_UNIX;
    strncpy(sa.sun_path, argv[1], sizeof(sa.sun_path) - 1);
    if (connect(g_fd, (struct sockaddr *)&sa, sizeof(sa)) != 0) {
        fprintf(stderr, "connect %s: %s\n", argv[1], strerror(errno));
        return 1;
    }

    station_init(&g_st, &phy, (uint64_t)getpid());
    /* the ceiling is what the buffers allow; the station picks the
     * actual window from what the channel delivers (ST_EV_BURST_WIN) */
    g_st.burst_window = BURST_STREAM_MAX;
    g_st.burst_stream = 1; /* ...sent behind one preamble when possible */
    /* AFC endpoint: the s1-device station anchors (frequency
     * reference), the other side trims */
    station_set_freq_trim(&g_st, lo_trim, 0, 150.0,
                          strstr(argv[1], "s1") != 0);
    station_set_diag(&g_st, diag_print, 0); /* prints only with g_debug */
    if (g_local_id && station_set_id(&g_st, g_local_id) != 0) {
        fprintf(stderr, "--id: 1..254\n");
        return 2;
    }
    ident_sync();               /* --callsign: declared in the record */
    /* modes are self-labeling by ZC preamble root: one streaming receiver
     * per mode, all fed the same audio -- only the sender's mode locks */
    g_rxs[0] = rxs_open(MODE_NORMAL, 0);
    g_rxs[1] = rxs_open(MODE_ROBUST, 0);
    g_rxs[2] = rxs_open(MODE_EXTREME, 0);
    /* rxs_open refuses a mode whose tone window does not fit the summary
     * slice sized for it -- a build-configuration error, not a runtime
     * condition, but rxs_push would dereference the NULL. */
    if (!g_rxs[0] || !g_rxs[1] || !g_rxs[2]) {
        fprintf(stderr, "[%s] rxs_open failed: summary slice too small "
                        "for a mode's tone window\n", g_name);
        return 1;
    }
    if (want_tui()) {
        char where[300];
        snprintf(where, sizeof(where), "socket %s", argv[1]);
        tui_init(g_name, where, g_log_path, SOCK_CMDS);
    }
    if (tui_active())
        printf("[%s] connected to %s -- protocol bootstraps at EXTREME\n"
               "type a message and press Enter to send it; commands start "
               "with '/' (/help)\n", g_name, argv[1]);
    else
        printf("[%s] connected to %s -- protocol bootstraps at EXTREME; "
               "type 'send <text>'\n> ", g_name, argv[1]);
    fflush(stdout);

    for (;;) {
        fd_set rf;
        struct timeval tv = { 0, 20000 };
        FD_ZERO(&rf);
        FD_SET(g_fd, &rf);
        FD_SET(0, &rf);
        if (select(g_fd + 1, &rf, 0, 0, &tv) < 0) {
            if (errno == EINTR)
                continue;   /* a signal: the full-screen resize handler */
            break;
        }

        if (FD_ISSET(g_fd, &rf)) {
            ssize_t got = read(g_fd, chunk, sizeof(chunk));
            int n;
            if (got <= 0) {
                fprintf(stderr, "[%s] device closed\n", g_name);
                break;
            }
            n = (int)(got / 2);
            g_rx_total += n;
#ifdef RXS_TRACE
            {   /* capture exactly what the live receiver saw, so the same
                 * audio can be replayed through the offline decoder */
                static FILE *cap;
                if (!cap) cap = fopen("rx_raw.bin", "wb");
                if (cap) { fwrite(chunk, 2, (size_t)n, cap); fflush(cap); }
            }
#endif
            note_busy(chunk, n);
            {
                int m;
                for (m = 0; m < 3; m++) {
                    rxs_event_t ev;
                    if (!rxs_push(g_rxs[m], chunk, n, &ev)) {
                        continue;
                    }
                    g_rx_events++;
                    if (ev.type == 1 && ev.hdr.typ == PKT_TYP_BEACON) {
                        /* a callsign beacon: public, no link-control
                         * word -- printed, never handed to the station
                         * or read for a burst marker */
                        char call[BEACON_CALL_MAX + 1], qth[7];
                        if (beacon_unpack(ev.bits, call, qth, NULL) == 0)
                            heard_note(call, qth, ev.snr_db,
                                       ladder_rung_of(m, ev.hdr.mod,
                                                      ev.hdr.spd));
                        continue;
                    }
                    /* A streamed burst: keep taking blocks from the
                     * deterministic offsets instead of hunting for the
                     * next preamble.
                     *
                     * Knowing where to STOP is the whole game. While the
                     * receiver is stepping through blocks it is not
                     * running the preamble detector, so chasing blocks
                     * that were never sent makes it deaf to the peer's
                     * next transmission for one block-time each. The
                     * transmitter marks the last block of a burst with
                     * the ack request, so that is the stop signal; the
                     * FIRST block carries it too (for peers that cannot
                     * stream at all), hence the "not the first" test. A
                     * consecutive-failure bound catches the case where
                     * the last block itself did not decode. */
                    {
                        int ackreq = 0, streamed;
                        streamed = ev.type == 1
                                   && frame_is_streamed(ev.bits,
                                                        ev.pkt_bits_n,
                                                        &ackreq);
                        if (streamed && g_burst_left[m] == 0) {
                            g_burst_left[m] = BURST_STREAM_MAX - 1;
                            g_burst_miss[m] = 0;
                        } else if (streamed) {
                            g_burst_miss[m] = 0;
                            if (ackreq)
                                g_burst_left[m] = 0; /* burst complete */
                            else
                                g_burst_left[m]--;
                        } else if (g_burst_left[m] > 0) {
                            /* a block we could not decode: keep going so
                             * one bad block does not cost the tail, but
                             * not forever */
                            if (++g_burst_miss[m] >= 2)
                                g_burst_left[m] = 0;
                            else
                                g_burst_left[m]--;
                        }
                        if (g_burst_left[m] > 0
                            && !rxs_continue_burst(g_rxs[m],
                                                   BURST_STREAM_RESYNC))
                            g_burst_left[m] = 0;
                    }
                    if (g_debug && ev.type != 1) {
                        static const char *why[] = {
                            "?", "header CRC", "bad ver", "data CRC" };
                        tprintf(TUI_DEBUG, "%s [%s] dbg t=%.1f %-12s mode=%d (%s)\n",
                               tstamp(), g_name, now_t(), "RX_FAIL", m,
                               why[ev.type >= -3 && ev.type < 0
                                   ? -ev.type : 0]);
                        fflush(stdout);
                    }
                    if (ev.type == -3 && ev.hdr.typ == PKT_TYP_BCAST
                        && g_bc_left[m] > 0) {
                        /* A block that failed CRC must NOT end the group.
                         * The offsets are deterministic, so step over it
                         * and keep going -- otherwise one bad block costs
                         * every frame behind it, which is how a 17-frame
                         * broadcast arrived as 5. */
                        g_bc_left[m]--;
                        g_bc_lost++;
                        g_bc_rx_last = now_t();
                        /* The EOS marker rides in a frame, so a lost EOS
                         * leaves nothing to stop on. Bound the chase the
                         * same way the ARQ burst path does. */
                        if (++g_bc_miss[m] >= BC_MAX_MISS)
                            g_bc_left[m] = 0;
                        if (g_bc_left[m] > 0
                            && !rxs_continue_burst(g_rxs[m],
                                                   BURST_STREAM_RESYNC))
                            g_bc_left[m] = 0;
                    } else if (ev.type == 1 && ev.hdr.typ == PKT_TYP_BCAST) {
                        /* Broadcast: Data-shaped but NOT station traffic --
                         * its reserved field is not a link-control word, so
                         * it must never reach the ARQ reassembler. */
                        const uint8_t *b = ev.bits;
                        int plen = (ev.pkt_bits_n - 36) / 8, j, v;
                        int flags = 0, seq = 0, dlen = 0, head = 2;
                        for (j = 0, v = 0; j < 8; j++)
                            v = (v << 1) | (b[20 + j] & 1);
                        flags = v & ~0x3F;
                        seq = v & 0x3F;
                        for (j = 0, v = 0; j < 8; j++)
                            v = (v << 1) | (b[28 + j] & 1);
                        dlen = v;
                        if (flags & 0x80) {
                            /* descriptor: log2(group) << 4 | ptype.
                             * Parse it BEFORE arming g_bc_left: the group
                             * size is a property of THIS stream, so arming
                             * from the previous stream's value makes the
                             * first group of every broadcast walk the
                             * wrong number of blocks -- and the first
                             * group is the only one a listener that just
                             * tuned in actually gets. */
                            int t = 0, q;
                            head = 3;
                            for (q = 0; q < 8; q++)
                                t = (t << 1) | (b[20 + 16 + q] & 1);
                            g_bc_ptype = t & 0x0F;
                            g_bc_rx_group = 1 << (t >> 4);
                            if (g_bc_rx_group < 1
                                || g_bc_rx_group > BURST_STREAM_MAX)
                                g_bc_rx_group = 4;
                            g_bc_left[m] = g_bc_rx_group - 1;
                        } else if (g_bc_left[m] > 0) {
                            g_bc_left[m]--;
                        }
                        if (g_bc_last_seq >= 0) {
                            int gap = (seq - g_bc_last_seq - 1) & 0x3F;
                            if (gap > 0 && gap < 32)
                                g_bc_lost += gap;
                        }
                        g_bc_last_seq = seq;
                        g_bc_frames++;
                        g_bc_rx_last = now_t();
                        if (dlen > plen - head)
                            dlen = plen - head;
                        {
                            uint8_t tmp[256];
                            int nb = 0;
                            for (j = 0; j < dlen
                                 && nb < (int)sizeof(tmp); j++) {
                                int bb, val = 0;
                                for (bb = 0; bb < 8; bb++)
                                    val = (val << 1)
                                          | (b[20 + 8 * (head + j) + bb] & 1);
                                tmp[nb++] = (uint8_t)val;
                            }
                            bc_sink_open();
                            if (g_bc_file) {
                                fwrite(tmp, 1, (size_t)nb, g_bc_file);
                                g_bc_written += nb;
                            } else {
                                int room = (int)sizeof(g_bc_asm) - g_bc_len;
                                int c = nb < room ? nb : room;
                                memcpy(g_bc_asm + g_bc_len, tmp, (size_t)c);
                                g_bc_len += c;
                                if (c < nb)
                                    g_bc_trunc = 1;
                            }
                        }
                        g_bc_miss[m] = 0;
                        if (flags & 0x40)
                            /* EOS: the stream ends HERE, whatever the
                             * group descriptor promised. The final group
                             * of a broadcast is usually SHORT, but the
                             * descriptor can only advertise the nominal
                             * size (it carries log2(group)), so without
                             * this the receiver walks blocks that were
                             * never transmitted: measured 15 phantom CRC
                             * failures on a 1-frame final group, each
                             * costing a block-time of deafness. */
                            g_bc_left[m] = 0;
                        if (g_bc_left[m] > 0
                            && !rxs_continue_burst(g_rxs[m],
                                                   BURST_STREAM_RESYNC))
                            g_bc_left[m] = 0;
                        if (flags & 0x40) {
                            long total = g_bc_written + g_bc_len;
                            tprintf(TUI_RX, "\n%s [%s] << broadcast: %ld bytes, "
                                   "%d frames, %d lost, snr %+.1f dB\n",
                                   tstamp(), g_name, total, g_bc_frames,
                                   g_bc_lost, ev.snr_db);
                            if (g_bc_file) {
                                /* binary: printing it would be nonsense,
                                 * and it may well have holes in it --
                                 * nothing was retransmitted */
                                fclose(g_bc_file);
                                g_bc_file = NULL;
                                tprintf(TUI_RX, "    stored %ld bytes as %s"
                                       " (%d of the frames sent arrived;"
                                       " gaps are NOT repaired)\n> ",
                                       g_bc_written, BC_RX_PATH,
                                       g_bc_frames);
                            } else if (g_bc_ptype == BC_PT_OPAQUE) {
                                tprintf(TUI_ERR, "    NOT stored: %s could not be"
                                       " opened (see the error above)\n> ",
                                       BC_RX_PATH);
                            } else {
                                tprintf(TUI_RX, "    \"%.*s\"%s\n> ", g_bc_len,
                                       g_bc_asm,
                                       g_bc_trunc ? "  [truncated: text"
                                                    " buffer full]" : "");
                            }
                            fflush(stdout);
                            g_bc_len = g_bc_frames = g_bc_lost = 0;
                            g_bc_written = 0;
                            g_bc_trunc = 0;
                            g_bc_last_seq = -1;
                            g_bc_ptype = -1;
                            g_bc_rx_last = -1e9;
                        }
                    } else if (ev.type == 1) {
                        int before = g_st.delivered_n;
                        g_rx_ok++;
                        g_last_snr = ev.snr_db;
                        g_last_cfo = (double)ev.cfo_word * FS / 4294967296.0;
                        station_on_decoded(&g_st, ev.bits, ev.pkt_bits_n,
                                           ev.snr_db, g_last_cfo, 0,
                                           now_t());
                        handle_delivered(before);
                    }
                }
            }
            if (g_txing && now_t() >= g_tx_end_t) {
                if (!g_tx_is_id) {
                    station_on_tx_end(&g_st, g_tx_end_t);
                    ident_note_tx(&g_ident, g_tx_end_t);
                }
                g_txing = 0;
                g_tx_is_id = 0;
            }
            if (!g_txing) {
                int busy = channel_busy();
                static int prev_busy = -1;
                if (g_debug && busy != prev_busy) {
                    tprintf(TUI_DEBUG, "%s [%s] dbg t=%.1f %-12s rms^2=%.3g "
                           "floor=%.3g\n", tstamp(), g_name, now_t(),
                           busy ? "CS_BUSY" : "CS_IDLE",
                           g_busy_acc / BUSY_WIN, g_noise_floor);
                    fflush(stdout);
                    prev_busy = busy;
                }
                int nf = 0;
                if (now_t() - g_bc_rx_last < BC_RX_HOLD_S)
                    busy = 1;   /* hearing someone else's broadcast */
                bc_poll_link(now_t());
                if (!busy && (g_ident_req >= 0
                              || ident_due(&g_ident, now_t()))
                    && !station_owes_or_awaits(&g_st)) {
                    /* the callsign beacon: channel idle AND the link
                     * between turns (no reply owed or awaited) --
                     * usb_radio_main.c explains the rule */
                    uint8_t bb[BEACON_BITS];
                    int r = g_ident_req >= 0 ? g_ident_req : g_ident.rung;
                    g_ident_req = -1;
                    if (ident_bits(&g_ident, bb) == BEACON_BITS)
                        nf = build_streamed(r, bb, BEACON_BITS, 1,
                                            PKT_TYP_BEACON, 0, TX_FEC_CC, /* article */
                                            g_frame, 600000);
                    if (nf > 0) {
                        g_tx_is_id = 1;
                        ident_note_id(&g_ident, now_t());
                        tprintf(TUI_EVENT, "%s [%s] >> callsign beacon at rung %d "
                               "(%.1f s air time)\n> ", tstamp(), g_name, r,
                               (double)nf / FS);
                        fflush(stdout);
                    } else {
                        nf = 0;
                    }
                }
                if (nf == 0 && !g_bc_waiting && g_bc_src_off < g_bc_src_len
                    && !busy && !g_txing) {
                    /* Successive turns: build the next transmission only
                     * when the channel is free, so a long payload yields
                     * to carrier sense between turns instead of hogging
                     * the frequency in one enormous keying. */
                    nf = bc_build_next();
                    if (nf > 0) {
                        memcpy(g_frame, g_bc_air,
                               (size_t)nf * sizeof(int16_t));
                        g_bc_pending = 0;
                        g_bc_sent = 1;
                        tprintf(TUI_EVENT, "%s [%s] >> broadcast %d/%d bytes, %.1f s "
                               "air\n> ", tstamp(), g_name, g_bc_src_off,
                               g_bc_src_len, (double)nf / FS);
                        fflush(stdout);
                    }
                }
                if (nf == 0)
                    nf = station_poll_tx(&g_st, now_t(), busy,
                                         g_frame, 600000);
                if (nf > 0) {
                    ssize_t off = 0;
                    const char *p = (const char *)g_frame;
                    while (off < (ssize_t)(nf * 2)) {
                        ssize_t w = write(g_fd, p + off,
                                          (size_t)(nf * 2 - off));
                        if (w <= 0)
                            break;
                        off += w;
                    }
                    g_txing = 1;
                    g_tx_end_t = now_t() + (double)nf / FS;
                    if (!g_tx_is_id) {
                        tprintf(TUI_EVENT, "%s [%s] >> frame at rung %d (%.1f s air "
                               "time)\n> ", tstamp(), g_name,
                               g_st.stats.last_rung, (double)nf / FS);
                        fflush(stdout);
                    }
                }
            }
        }

        xfer_poll_local();
        if (tui_active()) {
            static char in[TUI_INPUT_MAX + 1], cmd[TUI_INPUT_MAX + 8];
            tui_status_tick(0);
            tui_input_limit(ST_MSG_MAX);
            tui_poll();
            while (tui_line(in, (int)sizeof(in)))
                if (tui_to_command(in, cmd, sizeof(cmd)))
                    handle_command(cmd);
        } else if (FD_ISSET(0, &rf)) {
            /* raw read + our own line splitting: fgets() would pull the
             * whole readable block into stdio's buffer and hand back only
             * the first line, and select() cannot see what is already
             * buffered in user space -- so any command typed (or piped)
             * behind another one sat unprocessed until the *next* input
             * arrived. */
            static char inbuf[1024];
            static size_t inlen;
            ssize_t got = read(0, inbuf + inlen, sizeof(inbuf) - inlen - 1);
            char *nl;
            if (got <= 0)
                break;
            inlen += (size_t)got;
            inbuf[inlen] = 0;
            while ((nl = memchr(inbuf, '\n', inlen)) != 0) {
                size_t used = (size_t)(nl - inbuf) + 1;
                *nl = 0;
                handle_command(inbuf);
                printf("> ");
                fflush(stdout);
                memmove(inbuf, inbuf + used, inlen - used);
                inlen -= used;
            }
            if (inlen >= sizeof(inbuf) - 1)
                inlen = 0;              /* overlong line: drop it */
        }
    }
    return 0;
}
