#include <string.h>

#include "usb_modem.h"
#include "packets.h"
#include "ptt.h"

/* Staging ring. The host may be slow or absent; the modem must not
 * block on it and must not corrupt the queue when it fills. A dropped
 * frame is counted rather than half-written -- a partial frame would
 * desynchronise the stream, which costs far more than the frame. */
static int txq_push(usb_modem_t *m, const uint8_t *f, int n)
{
    int i;
    if (n <= 0 || n > UM_TXQ - m->txq_len) {
        m->dropped++;
        return 0;
    }
    for (i = 0; i < n; i++)
        m->txq[(m->txq_head + m->txq_len + i) % UM_TXQ] = f[i];
    m->txq_len += n;
    return n;
}

static void emit(usb_modem_t *m, uint8_t type, const void *p, int len)
{
    /* holds the config query's worst case (512, see there): at 256 the
     * longest line was silently truncated by the clamp below */
    uint8_t f[UP_FRAME_LEN(512)];
    int n;
    if (len > 512)
        len = 512;
    n = up_encode(type, p, len, f, (int)sizeof(f));
    if (n > 0)
        txq_push(m, f, n);
}

/* stdio-free string assembly for the config dump (see the query) */
static char *um_str(char *q, const char *z)
{
    while (*z)
        *q++ = *z++;
    return q;
}

static char *um_num(char *q, int v)
{
    char t[12];
    int n = 0;
    if (v < 0) {
        *q++ = '-';
        v = -v;
    }
    do {
        t[n++] = (char)('0' + v % 10);
        v /= 10;
    } while (v);
    while (n-- > 0)
        *q++ = t[n];
    return q;
}

static int32_t get_i32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8)
                     | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

static void on_frame(void *ctx, uint8_t type, const uint8_t *p, int len)
{
    usb_modem_t *m = (usb_modem_t *)ctx;
    uint8_t buf[UP_FRAME_LEN(32)];
    int n;

    m->host_cmds++;

    switch (type) {
    case UP_CMD_INFO:
        n = up_encode_info(&m->info, buf, (int)sizeof(buf));
        if (n > 0)
            txq_push(m, buf, n);
        break;

    case UP_CMD_PING:
        if (len >= 4)
            emit(m, UP_RSP_PONG, p, 4);
        break;

    case UP_CMD_DISCONNECT:
        /* counted as a command above (it IS host traffic), and then
         * overrides it: the firmware checks disconnects after commands */
        m->host_disconnects++;
        break;

    case UP_CMD_SUBMIT:
        /* payload: qos, then the message. A refusal is reported rather
         * than silently dropped -- the host queues on our behalf and has
         * to know when to stop. */
        if (len >= 2) {
            int qos = p[0];
            if (qos < 0 || qos > 2)
                qos = 2;
            if (m->st->my_id && !m->st->default_dst)
                emit(m, UP_EVT_LOG, "submit refused: addressing is on and "
                     "no destination is set (config peer N)", 75);
            else if (station_submit(m->st, p + 1, len - 1, qos) != 0)
                emit(m, UP_EVT_LOG, "submit refused: queue or store full",
                     36);
        }
        break;

    case UP_CMD_SUBMIT_TO:
        /* dst, qos, then the message */
        if (len >= 3) {
            int qos = p[1];
            if (qos < 0 || qos > 2)
                qos = 2;
            if (!m->st->my_id)
                emit(m, UP_EVT_LOG, "submit refused: addressing is off "
                     "(config station_id N)", 56);
            else if (station_submit_to(m->st, p[0], p + 2, len - 2, qos)
                     != 0)
                emit(m, UP_EVT_LOG, "submit refused: bad destination, "
                     "queue or store full", 52);
        }
        break;

    case UP_CMD_PEERS:
        {   /* the peer table, one fixed-size entry each */
            uint8_t e[1 + UP_PEERS_MAX * UP_PEER_ENTRY_LEN];
            int k, cnt = 0, id;
            for (k = 0; k < UP_PEERS_MAX
                        && (id = station_peer_at(m->st, k)) != 0; k++) {
                st_link_t l;
                uint8_t *q = e + 1 + cnt * UP_PEER_ENTRY_LEN;
                int age = 0xFFFF, snr;
                if (!station_peer_link(m->st, id, &l))
                    continue;
                if (l.heard_t >= 0.0) {
                    double a = m->now - l.heard_t;
                    age = a < 0.0 ? 0 : a > 65534.0 ? 65534 : (int)a;
                }
                snr = (int)(l.last_snr * 256.0);
                if (snr > 32767) snr = 32767;
                if (snr < -32768) snr = -32768;
                q[0] = (uint8_t)id;
                q[1] = (uint8_t)((id == m->st->peer_id ? 1 : 0)
                                 | (l.peer.valid ? 2 : 0));
                q[2] = (uint8_t)l.ctl.my_req;
                q[3] = (uint8_t)(int8_t)station_peer_tx_rung(m->st, id,
                                                             m->now);
                q[4] = (uint8_t)(snr & 0xFF);
                q[5] = (uint8_t)((snr >> 8) & 0xFF);
                q[6] = (uint8_t)(age & 0xFF);
                q[7] = (uint8_t)(age >> 8);
                q[8] = (uint8_t)(l.n_rx & 0xFF);
                q[9] = (uint8_t)((l.n_rx >> 8) & 0xFF);
                q[10] = (uint8_t)(l.n_tx & 0xFF);
                q[11] = (uint8_t)((l.n_tx >> 8) & 0xFF);
                cnt++;
            }
            e[0] = (uint8_t)cnt;
            emit(m, UP_EVT_PEERS, e, 1 + cnt * UP_PEER_ENTRY_LEN);
        }
        break;

    case UP_CMD_CONFIG:
        if (len == 0) {
            /* An empty CONFIG is a QUERY: the settings live on the
             * board, so only the board can answer `config` with no
             * arguments. One human-readable line over the log event --
             * every console already prints those. Assembled by hand:
             * this image carries no stdio, and snprintf here dragged
             * newlib's syscall stubs behind it (the link broke on
             * _isatty; station_diag_format's snprintf never linked
             * because only consoles call it). */
            /* sized by the WORST case, not the typical one: 223 bytes of
             * labels + 18 ints of up to 11 chars ("-2147483648") = 421,
             * plus the callsign beacon's 60 bytes of labels, 16 of
             * identity and three clamped ints (1 + 5 + 2) = 505.
             * (379 before station_id/peer.)
             * It was 224 against a 245-byte worst case before the PTT
             * fields -- unreachable only because nobody had yet set
             * burst_window (unclamped) to an 11-char value. Add a field,
             * grow this AND emit()'s frame buffer. */
            char msg[512], *q = msg;
            char call[BEACON_CALL_MAX + 1], qth[7];
            q = um_str(q, "config: rung_ceiling ");
            q = um_num(q, m->st->my_max_rung);
            q = um_str(q, "  win_max ");
            q = um_num(q, m->st->my_win_max);
            q = um_str(q, "  burst_window ");
            q = um_num(q, m->st->burst_window);
            q = um_str(q, "  burst_stream ");
            q = um_num(q, m->st->burst_stream);
            q = um_str(q, "  anchor ");
            q = um_num(q, m->st->afc_anchor);
            q = um_str(q, "  diag_stream ");
            q = um_num(q, m->diag_on);
            q = um_str(q, "  freq_trim_hz ");
            q = um_num(q, (int)station_freq_trim_total(m->st));
            q = um_str(q, "  max_tries ");
            q = um_num(q, m->st->max_tries);
            q = um_str(q, "  station_id ");
            q = um_num(q, m->st->my_id);
            q = um_str(q, "  peer ");
            q = um_num(q, m->st->default_dst);
            if (ident_text(&m->ident, call, qth) == 0) {
                q = um_str(q, "  callsign ");
                q = um_str(q, call);
                q = um_str(q, "  qth ");
                q = um_str(q, qth);
            } else {
                q = um_str(q, "  callsign -");
            }
            q = um_str(q, "  beacon_auto ");
            q = um_num(q, m->ident.auto_mode);
            q = um_str(q, "  beacon_every ");
            q = um_num(q, (int)m->ident.every_s);
            q = um_str(q, "  beacon_rung ");
            q = um_num(q, m->ident.rung);
            if (m->chan) {
                q = um_str(q, "  chan_snr ");
                q = um_num(q, m->chan->snr_db);
                q = um_str(q, "  chan_fade ");
                q = um_num(q, m->chan->fade_chz);
                q = um_str(q, "  chan_delay ");
                q = um_num(q, m->chan->delay_100us);
            }
            if (m->ptt) {
                q = um_str(q, "  ptt_lead ");
                q = um_num(q, ptt_lead_ms(m->ptt));
                q = um_str(q, "  ptt_tail ");
                q = um_num(q, ptt_tail_ms(m->ptt));
            }
            if (m->rx_input) {
                q = um_str(q, "  rx_input ");
                q = um_num(q, *m->rx_input);
            }
            if (m->mic_boost) {
                q = um_str(q, "  mic_boost ");
                q = um_num(q, *m->mic_boost);
            }
            if (m->mic_gain) {
                q = um_str(q, "  mic_gain ");
                q = um_num(q, *m->mic_gain);
            }
            if (m->rx_gate) {
                q = um_str(q, "  rx_gate ");
                q = um_num(q, *m->rx_gate);
            }
            if (m->bc_hold) {
                q = um_str(q, "  bc_hold ");
                q = um_num(q, *m->bc_hold);
            }
            if (m->chirp_lo && m->chirp_hi) {
                q = um_str(q, "  chirp_lo ");
                q = um_num(q, *m->chirp_lo);
                q = um_str(q, "  chirp_hi ");
                q = um_num(q, *m->chirp_hi);
            }
            emit(m, UP_EVT_LOG, msg, (int)(q - msg));
        } else if (len >= 5) {
            int32_t v = get_i32(p + 1);
            switch (p[0]) {
            case UP_CFG_RUNG_CEILING:
                /* documented since the first protocol rev, implemented
                 * now: the fastest rung we transmit at or ask for */
                if (v < 0) v = 0;
                if (v > ladder_n() - 1) v = ladder_n() - 1;
                m->st->my_max_rung = (int)v;
                if (m->st->peer.valid)
                    m->st->caps_reply_due = 1;  /* push the new record */
                break;
            case UP_CFG_WIN_MAX:
                if (v < 1) v = 1;
                if (v > BURST_STREAM_MAX) v = BURST_STREAM_MAX;
                m->st->my_win_max = (int)v;
                if (m->st->peer.valid)
                    m->st->caps_reply_due = 1;
                break;
            case UP_CFG_BURST_WINDOW: m->st->burst_window = (int)v; break;
            case UP_CFG_BURST_STREAM: m->st->burst_stream = v ? 1 : 0; break;
            case UP_CFG_FREQ_TRIM_MHZ:
                station_freq_trim(m->st, (double)v / 1000.0);
                break;
            case UP_CFG_ANCHOR: m->st->afc_anchor = v ? 1 : 0; break;
            case UP_CFG_DIAG_STREAM: m->diag_on = v ? 1 : 0; break;
            case UP_CFG_CODECS: m->st->my_codecs = (int)(v & 0xFF); break;
            case UP_CFG_NET_KEY: packets_set_net_key((uint8_t)(v & 0xFF)); break;
            case UP_CFG_CHAN_SNR:
                if (m->chan) chanimp_set_snr(m->chan, (int)v);
                break;
            case UP_CFG_CHAN_FADE:
                if (m->chan) chanimp_set_fade(m->chan, (int)v);
                break;
            case UP_CFG_CHAN_DELAY:
                if (m->chan) chanimp_set_delay(m->chan, (int)v);
                break;
            case UP_CFG_PTT_LEAD:
                if (m->ptt) ptt_config(m->ptt, (int)v, ptt_tail_ms(m->ptt));
                break;
            case UP_CFG_PTT_TAIL:
                if (m->ptt) ptt_config(m->ptt, ptt_lead_ms(m->ptt), (int)v);
                break;
            case UP_CFG_RX_INPUT:
                if (m->rx_input) *m->rx_input = v ? 1 : 0;
                break;
            case UP_CFG_MIC_BOOST:
                if (m->mic_boost) *m->mic_boost = v ? 1 : 0;
                break;
            case UP_CFG_MIC_GAIN:
                if (m->mic_gain)
                    *m->mic_gain = v > 0 ? 0 : v < -40 ? -40 : (int)v;
                break;
            case UP_CFG_MAX_TRIES:
                /* 0 = unlimited; the clamp only keeps a typo from
                 * meaning "forever" in all but name */
                m->st->max_tries = v < 0 ? 0 : v > 100 ? 100 : (int)v;
                break;
            case UP_CFG_CHIRP:
                if (m->chirp_req)
                    *m->chirp_req = v <= 0 ? 0 : v > 30000 ? 30000 : (int)v;
                break;
            case UP_CFG_AUDIO_TAP:
                if (m->audio_tap)
                    *m->audio_tap = v <= 0 ? 0 : v > 48 ? 48 : (int)v;
                break;
            case UP_CFG_RX_GATE:
                if (m->rx_gate) *m->rx_gate = v ? 1 : 0;
                break;
            case UP_CFG_BC_HOLD:
                if (m->bc_hold) *m->bc_hold = v ? 1 : 0;
                break;
            case UP_CFG_CHIRP_LO:
                if (m->chirp_lo)
                    *m->chirp_lo = v < 50 ? 50 : v > 5800 ? 5800 : (int)v;
                break;
            case UP_CFG_CHIRP_HI:
                if (m->chirp_hi)
                    *m->chirp_hi = v < 50 ? 50 : v > 5800 ? 5800 : (int)v;
                break;
            case UP_CFG_STATION_ID:
                if (station_set_id(m->st, (int)v) != 0)
                    emit(m, UP_EVT_LOG, "station_id: 0 (off) or 1..254",
                         30);
                break;
            case UP_CFG_PEER:
                if (station_set_dst(m->st, (int)v) != 0)
                    emit(m, UP_EVT_LOG, "peer: 0 (none) or 1..254", 24);
                break;
            case UP_CFG_BEACON_AUTO:
                ident_set_auto(&m->ident, (int)v);
                break;
            case UP_CFG_BEACON_EVERY:
                ident_set_every(&m->ident, (int)v);
                break;
            case UP_CFG_BEACON_RUNG:
                ident_set_rung(&m->ident, (int)v, ladder_n());
                break;
            default: break;
            }
        }
        break;

    case UP_CMD_BCAST:
        if (len >= 2 && m->bcast_cb)
            m->bcast_cb(m->bcast_ctx, p[0], p[1], p + 2, len - 2);
        break;

    case UP_CMD_BEACON:
        if (len >= UP_BEACON_SET_LEN && p[0] == UP_BEACON_SET) {
            char call[UP_BEACON_CALL_LEN + 1], qth[7];
            int i, blank = 1;
            for (i = 0; i < UP_BEACON_CALL_LEN; i++) {
                call[i] = (char)p[1 + i];
                blank &= call[i] == ' ' || call[i] == 0;
            }
            call[UP_BEACON_CALL_LEN] = 0;
            for (i = 0; i < 6; i++)
                qth[i] = (char)p[1 + UP_BEACON_CALL_LEN + i];
            qth[6] = 0;
            if (blank) {
                ident_clear(&m->ident);
                station_set_ident(m->st, 0, 0);
                emit(m, UP_EVT_LOG, "callsign cleared", 16);
            } else if (ident_set(&m->ident, call, qth) != 0) {
                emit(m, UP_EVT_LOG, "callsign refused: a callsign is 1-10 "
                     "of A-Z 0-9 /, the locator 6 characters like LO88CA",
                     87);
            } else {
                char line[40], *q = line;
                ident_text(&m->ident, call, qth);
                /* declared in the capability record as well: a beacon
                 * names no station, the record does */
                station_set_ident(m->st, call, qth);
                q = um_str(q, "callsign ");
                q = um_str(q, call);
                q = um_str(q, " qth ");
                q = um_str(q, qth);
                emit(m, UP_EVT_LOG, line, (int)(q - line));
            }
        } else if (len >= 2 && p[0] == UP_BEACON_SEND) {
            if (!m->ident.set)
                emit(m, UP_EVT_LOG, "beacon refused: no callsign set "
                     "(callsign CALL QTH)", 51);
            else if (!m->beacon_cb)
                emit(m, UP_EVT_LOG, "beacon refused: this device has no "
                     "transmitter", 46);
            else
                m->beacon_cb(m->beacon_ctx, p[1]);
        }
        break;

    case UP_CMD_RESET:
        /* Re-init the station but keep the link identity: the host's
         * handle stays valid, which is the difference between a modem
         * reset and a USB re-enumeration. */
        m->delivered_seen = 0;
        station_delivered_reset(m->st);
        break;

    default:
        break;
    }
}

void usb_modem_init(usb_modem_t *m, station_t *st, const uint8_t uid[12],
                    uint16_t fw_ver, uint32_t caps)
{
    memset(m, 0, sizeof(*m));
    /* NOT zero: zero is a perfectly plausible 0.0 C, and a build with
     * no sensor (the emulator, any host build) must say "no reading"
     * rather than report a cold board. */
    m->temp_q8 = UP_TEMP_NONE;
    ident_init(&m->ident);
    m->st = st;
    up_parser_init(&m->parser);
    /* = bInterfaceProtocol (usb_desc.h), as usb-protocol.md requires:
     * 2 since frames carry a CRC */
    m->info.proto_ver = UP_PROTO_VER;
    m->info.n_modes = 3;
    m->info.fw_ver = fw_ver;
    if (uid)
        memcpy(m->info.uid, uid, 12);
    m->info.caps = caps;
    m->info.sample_rate = 12000;
    m->info.msg_max = ST_MSG_MAX;
    /* what the station declares to its PEER over the air: the link
     * layer's own abilities plus broadcast if this build has it */
    st->fw_ver = fw_ver;
    if (caps & UP_CAP_BCAST)
        st->my_caps |= CAP_BCAST | CAP_BC_STATS;
}

void usb_modem_beacon_heard(usb_modem_t *m, int rung, int snr_q8, int mode,
                            const char *call, const char *qth)
{
    up_beacon_evt_t e;
    uint8_t f[UP_FRAME_LEN(UP_BEACON_EVT_LEN)];
    int i, n;
    e.rung = rung;
    e.snr_q8 = snr_q8;
    e.mode = mode;
    for (i = 0; i < UP_BEACON_CALL_LEN && call[i]; i++)
        e.call[i] = call[i];
    e.call[i] = 0;
    for (i = 0; i < 6 && qth[i]; i++)
        e.qth[i] = qth[i];
    e.qth[i] = 0;
    n = up_encode_beacon_evt(&e, f, (int)sizeof(f));
    if (n > 0)
        txq_push(m, f, n);
}

void usb_modem_rx(usb_modem_t *m, const uint8_t *data, int n)
{
    up_parser_push(&m->parser, data, n, on_frame, m);
}

void usb_modem_tick(usb_modem_t *m, double now, int status)
{
    m->now = now;

    /* deliver anything the station completed since last time */
    while (m->delivered_seen < m->st->delivered_n) {
        const uint8_t *msg = station_delivered(m->st, m->delivered_seen);
        int len = m->st->delivered_len[m->delivered_seen];
        int src = station_delivered_src(m->st, m->delivered_seen);
        m->delivered_seen++;
        if (msg && len > 0 && len <= ST_MSG_MAX) {
            /* static: a 2 kB message twice over is not for the stack */
            static uint8_t body[1 + ST_MSG_MAX];
            static uint8_t out[UP_FRAME_LEN(1 + ST_MSG_MAX)];
            uint8_t from[UP_FRAME_LEN(UP_MSG_FROM_LEN)];
            uint8_t fp[UP_MSG_FROM_LEN];
            char call[BEACON_CALL_MAX + 1], qth[7];
            int n, nf, i;
            body[0] = 2;                    /* qos: bulk */
            memcpy(body + 1, msg, (size_t)len);
            n = up_encode(UP_EVT_MESSAGE, body, len + 1, out,
                          (int)sizeof(out));
            /* the sender, immediately before its message: id, and the
             * callsign its record declared (blank = none declared) */
            memset(fp, ' ', sizeof(fp));
            fp[0] = (uint8_t)src;
            if (station_peer_ident(m->st, src, call, qth) == 0) {
                for (i = 0; i < UP_BEACON_CALL_LEN && call[i]; i++)
                    fp[1 + i] = (uint8_t)call[i];
                memcpy(fp + 1 + UP_BEACON_CALL_LEN, qth, 6);
            }
            nf = up_encode(UP_EVT_MSG_FROM, fp, UP_MSG_FROM_LEN, from,
                           (int)sizeof(from));
            /* both or neither: a source event without its message would
             * be attributed to the next one */
            if (n > 0 && nf > 0 && n + nf <= UM_TXQ - m->txq_len) {
                txq_push(m, from, nf);
                txq_push(m, out, n);
            } else if (n > 0) {
                m->dropped++;
            }
        }
    }
    /* the log is drained once its contents are on the wire; leaving it
     * to fill would stall delivery at ST_DELIVERED_MAX */
    if (m->delivered_seen > 0 && m->delivered_seen >= m->st->delivered_n) {
        station_delivered_reset(m->st);
        m->delivered_seen = 0;
    }

    if (status) {
        up_status_t s;
        uint8_t out[UP_FRAME_LEN(UP_STATUS_LEN)];
        int n;
        memset(&s, 0, sizeof(s));
        s.rung = m->st->stats.last_rung;
        s.snr_q8 = (int32_t)(ctl_filtered_snr(&m->st->ctl, now)
                             * 256.0);
        s.tx_frames = (uint32_t)m->st->stats.tx_frames;
        s.rx_frames = (uint32_t)m->st->stats.rx_frames;
        s.timeouts = (uint32_t)m->st->stats.timeouts;
        s.retransmissions = (uint32_t)m->st->stats.retransmissions;
        s.q_ctl = (uint16_t)m->st->qcount[0];
        s.q_inter = (uint16_t)m->st->qcount[1];
        s.q_bulk = (uint16_t)m->st->qcount[2];
        s.pending = (uint8_t)(m->st->pending.active ? 1 : 0);
        s.peer_state = (uint8_t)(m->st->peer.valid
                                     ? (m->st->caps_confirmed ? 3 : 2)
                                     : (m->st->peer.unanswered ? 1 : 0));
        s.peer_caps = (uint8_t)m->st->peer.flags;
        s.peer_msg_max = (uint16_t)m->st->peer.msg_max;
        s.peer_win_max = (uint8_t)m->st->peer.win_max;
        s.peer_max_rung1 = (uint8_t)(m->st->peer.valid
                                     && m->st->peer.max_rung >= 0
                                         ? m->st->peer.max_rung + 1 : 0);
        s.bc_free = m->bcast_free;
        s.busy = m->chan_state;
        s.temp_q8 = m->temp_q8;
        s.rung_now = (int8_t)station_tx_rung(m->st, now);
        s.peer_codecs = (uint8_t)(m->st->peer.valid ? m->st->peer.codecs : 0);
        s.dropped = (uint16_t)(m->st->stats.dropped > 0xFFFF
                                   ? 0xFFFF : m->st->stats.dropped);
        s.station_id = (uint8_t)m->st->my_id;
        s.dst = (uint8_t)m->st->default_dst;
        s.active = (uint8_t)m->st->peer_id;
        {
            int d, l;
            s.bulk_acked = (uint16_t)m->st->stats.msgs_acked[QOS_BULK];
            s.bulk_dropped = (uint16_t)m->st->stats.msgs_dropped[QOS_BULK];
            s.ctl_acked = (uint16_t)m->st->stats.msgs_acked[QOS_CONTROL];
            s.ctl_dropped =
                (uint16_t)m->st->stats.msgs_dropped[QOS_CONTROL];
            s.inter_acked =
                (uint16_t)m->st->stats.msgs_acked[QOS_INTERACTIVE];
            s.inter_dropped =
                (uint16_t)m->st->stats.msgs_dropped[QOS_INTERACTIVE];
            station_tx_progress(m->st, &d, &l);
            s.tx_done = (uint16_t)d;
            s.tx_len = (uint16_t)l;
            station_rx_progress(m->st, &d, &l);
            s.rx_done = (uint16_t)d;
            s.rx_len = (uint16_t)l;
        }
        if (m->st->my_id && m->st->default_dst
            && m->st->default_dst != m->st->peer_id) {
            /* the peer_* fields describe the default destination -- the
             * record file splitting sizes against -- not whichever
             * station the link happens to be talking to */
            st_link_t l;
            memset(&l, 0, sizeof(l));
            station_peer_link(m->st, m->st->default_dst, &l);
            s.peer_state = (uint8_t)(l.peer.valid
                                         ? (l.caps_confirmed ? 3 : 2)
                                         : (l.peer.unanswered ? 1 : 0));
            s.peer_caps = (uint8_t)l.peer.flags;
            s.peer_msg_max = (uint16_t)l.peer.msg_max;
            s.peer_win_max = (uint8_t)l.peer.win_max;
            s.peer_max_rung1 = (uint8_t)(l.peer.valid && l.peer.max_rung >= 0
                                             ? l.peer.max_rung + 1 : 0);
            s.peer_codecs = (uint8_t)(l.peer.valid ? l.peer.codecs : 0);
            s.rung_now = (int8_t)station_peer_tx_rung(m->st,
                                                      m->st->default_dst,
                                                      now);
        }
        n = up_encode_status(&s, out, (int)sizeof(out));
        if (n > 0)
            txq_push(m, out, n);
    }
}

int usb_modem_poll(usb_modem_t *m, uint8_t *out, int cap)
{
    int n = m->txq_len < cap ? m->txq_len : cap;
    int i;
    for (i = 0; i < n; i++)
        out[i] = m->txq[(m->txq_head + i) % UM_TXQ];
    m->txq_head = (m->txq_head + n) % UM_TXQ;
    m->txq_len -= n;
    return n;
}

/* Firmware-level events the station knows nothing about -- a received
 * broadcast, for one -- reach the host through the same staging ring
 * as everything else. */
void usb_modem_emit(usb_modem_t *m, uint8_t type, const void *payload,
                    int len)
{
    emit(m, type, payload, len);
}

/* The diagnostic stream is OFF until the host asks for it, and even then
 * it yields to everything else.
 *
 * A station with no radio attached times out continuously, and each
 * event was a frame. With nothing draining them they filled the 512-byte
 * endpoint buffer within milliseconds and it never recovered: the device
 * sent exactly 549 bytes and then went silent, while its loop counter
 * kept climbing and every register read healthy. Command RESPONSES were
 * stuck behind a debug firehose.
 *
 * So: opt-in, and dropped rather than queued once the staging ring is
 * half full, because a lost diagnostic costs nothing and a lost reply
 * costs the session. */
void usb_modem_diag(void *ctx, int ev, int a, int b, int c, int d,
                    double t)
{
    usb_modem_t *m = (usb_modem_t *)ctx;
    uint8_t out[UP_FRAME_LEN(21)];
    int n;

    /* a dropped message is the host's business whether or not it asked
     * for the diagnostic stream: it is the only word it will ever get
     * that the message did not arrive */
    if (ev == ST_EV_GIVEUP) {
        char msg[112], *q = msg;
        q = um_str(q, "message dropped: ");
        q = um_num(q, b);
        q = um_str(q, b == 1 ? " byte " : " bytes ");
        q = um_str(q, a == QOS_CONTROL ? "control"
                      : a == QOS_INTERACTIVE ? "interactive" : "bulk");
        q = um_str(q, ", ");
        q = um_num(q, d);
        q = um_str(q, " acknowledged, no answer after ");
        q = um_num(q, c);
        q = um_str(q, c == 1 ? " try" : " tries");
        emit(m, UP_EVT_LOG, msg, (int)(q - msg));
    }
    if (!m->diag_on || m->txq_len > UM_TXQ / 2) {
        m->diag_suppressed++;
        return;
    }
    n = up_encode_diag(ev, a, b, c, d, (uint32_t)(t * 1000.0),
                       out, (int)sizeof(out));
    if (n > 0)
        txq_push(m, out, n);
}
