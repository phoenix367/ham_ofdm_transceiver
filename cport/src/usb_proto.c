/* Host link protocol codec -- see usb_proto.h.
 *
 * Deliberately free of any USB, station or platform dependency: it is
 * bytes in, frames out. That is what lets the host driver, the device
 * firmware and the test suite all share one implementation, and what
 * lets the whole protocol be tested without a USB bus in the room. */

#include <string.h>

#include "usb_proto.h"

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
           | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Bitwise, no table: the radio image has well under a kilobyte of its
 * first flash sector left, and the rate (a few kB/s, ~25 kB/s with the
 * audio tap on) costs a 480 MHz M7 well under 1 %. */
uint16_t up_crc16(const uint8_t *p, int n, uint16_t crc)
{
    int i, b;
    for (i = 0; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)p[i] << 8);
        for (b = 0; b < 8; b++) {
            if (crc & 0x8000u)
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else
                crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

int up_encode(uint8_t type, const void *payload, int len,
              uint8_t *out, int out_cap)
{
    if (len < 0 || len > UP_MAX_PAYLOAD)
        return -1;
    if (out_cap < UP_FRAME_LEN(len))
        return -1;
    out[0] = UP_SYNC0;
    out[1] = UP_SYNC1;
    out[2] = type;
    put_u16(out + 3, (uint16_t)len);
    if (len)
        memcpy(out + UP_HDR_LEN, payload, (size_t)len);
    /* over type, len and payload: the sync bytes are constant */
    put_u16(out + UP_HDR_LEN + len,
            up_crc16(out + 2, UP_HDR_LEN - 2 + len, 0xFFFFu));
    return UP_FRAME_LEN(len);
}

int up_encode_info(const up_info_t *info, uint8_t *out, int out_cap)
{
    uint8_t p[26];
    p[0] = info->proto_ver;
    p[1] = info->n_modes;
    put_u16(p + 2, info->fw_ver);
    memcpy(p + 4, info->uid, 12);
    put_u32(p + 16, info->caps);
    put_u32(p + 20, info->sample_rate);
    put_u16(p + 24, info->msg_max);
    return up_encode(UP_RSP_INFO, p, 26, out, out_cap);
}

int up_encode_status(const up_status_t *st, uint8_t *out, int out_cap)
{
    uint8_t p[30];
    put_u32(p + 0, (uint32_t)st->rung);
    put_u32(p + 4, (uint32_t)st->snr_q8);
    put_u32(p + 8, st->tx_frames);
    put_u32(p + 12, st->rx_frames);
    put_u32(p + 16, st->timeouts);
    put_u32(p + 20, st->retransmissions);
    put_u16(p + 24, st->q_ctl);
    put_u16(p + 26, st->q_inter);
    put_u16(p + 28, st->q_bulk);
    /* busy/pending ride in the two spare bits of nothing -- append */
    {
        uint8_t q[UP_STATUS_LEN];
        memcpy(q, p, 30);
        q[30] = st->busy;
        q[31] = st->pending;
        q[32] = st->peer_state;
        q[33] = st->peer_caps;
        put_u16(q + 34, st->peer_msg_max);
        q[36] = st->peer_win_max;
        q[37] = st->peer_max_rung1;
        put_u16(q + 38, st->bc_free);
        put_u16(q + 40, (uint16_t)st->temp_q8);
        q[42] = (uint8_t)st->rung_now;
        q[43] = st->peer_codecs;
        put_u16(q + 44, st->dropped);
        q[46] = st->station_id;
        q[47] = st->dst;
        q[48] = st->active;
        put_u16(q + 49, st->bulk_acked);
        put_u16(q + 51, st->bulk_dropped);
        put_u16(q + 53, st->tx_done);
        put_u16(q + 55, st->tx_len);
        put_u16(q + 57, st->rx_done);
        put_u16(q + 59, st->rx_len);
        put_u16(q + 61, st->ctl_acked);
        put_u16(q + 63, st->ctl_dropped);
        put_u16(q + 65, st->inter_acked);
        put_u16(q + 67, st->inter_dropped);
        return up_encode(UP_EVT_STATUS, q, UP_STATUS_LEN, out, out_cap);
    }
}

int up_encode_diag(int ev, int a, int b, int c, int d, uint32_t t_ms,
                   uint8_t *out, int out_cap)
{
    uint8_t p[21];
    p[0] = (uint8_t)ev;
    put_u32(p + 1, (uint32_t)a);
    put_u32(p + 5, (uint32_t)b);
    put_u32(p + 9, (uint32_t)c);
    put_u32(p + 13, (uint32_t)d);
    put_u32(p + 17, t_ms);
    return up_encode(UP_EVT_DIAG, p, 21, out, out_cap);
}

static void put_text(uint8_t *p, const char *z, int n)
{
    int i = 0;
    while (i < n && z[i]) {
        p[i] = (uint8_t)z[i];
        i++;
    }
    for (; i < n; i++)
        p[i] = ' ';
}

static void get_text(const uint8_t *p, int n, char *z)
{
    int b = 0, e = n, i;
    while (b < e && p[b] == ' ')
        b++;
    while (e > b && (p[e - 1] == ' ' || p[e - 1] == 0))
        e--;
    for (i = 0; i < e - b; i++) {
        uint8_t c = p[b + i];
        z[i] = (char)(c >= 0x20 && c < 0x7F ? c : '?');
    }
    z[e - b] = 0;
}

int up_encode_beacon_evt(const up_beacon_evt_t *e, uint8_t *out,
                         int out_cap)
{
    uint8_t p[UP_BEACON_EVT_LEN];
    p[0] = (uint8_t)e->rung;
    put_u16(p + 1, (uint16_t)(int16_t)e->snr_q8);
    p[3] = (uint8_t)e->mode;
    put_text(p + 4, e->call, UP_BEACON_CALL_LEN);
    put_text(p + 4 + UP_BEACON_CALL_LEN, e->qth, 6);
    return up_encode(UP_EVT_BEACON, p, UP_BEACON_EVT_LEN, out, out_cap);
}

int up_decode_beacon_evt(const uint8_t *payload, int len,
                         up_beacon_evt_t *out)
{
    if (len < UP_BEACON_EVT_LEN)
        return -1;
    out->rung = payload[0];
    out->snr_q8 = (int16_t)get_u16(payload + 1);
    out->mode = payload[3];
    get_text(payload + 4, UP_BEACON_CALL_LEN, out->call);
    get_text(payload + 4 + UP_BEACON_CALL_LEN, 6, out->qth);
    return 0;
}

void up_parser_init(up_parser_t *p)
{
    memset(p, 0, sizeof(*p));
    p->framing = UP_FRAMING_V2;
}

/* Drop one byte from the front and re-examine. Only reached when the
 * sync bytes do not match, which on a healthy USB link never happens --
 * `resyncs` is therefore a fault counter, not a routine statistic. */
static void slip(up_parser_t *p)
{
    if (p->have > 1)
        memmove(p->buf, p->buf + 1, (size_t)(p->have - 1));
    if (p->have > 0)
        p->have--;
    p->resyncs++;
    p->want = 0;
}

int up_parser_push(up_parser_t *p, const uint8_t *data, int n,
                   void (*cb)(void *ctx, uint8_t type,
                              const uint8_t *payload, int len),
                   void *ctx)
{
    int delivered = 0, i = 0;

    while (i < n) {
        /* fill */
        int room = (int)sizeof(p->buf) - p->have;
        int take = n - i < room ? n - i : room;
        if (take <= 0)
            return delivered;   /* cannot happen: a frame always drains */
        memcpy(p->buf + p->have, data + i, (size_t)take);
        p->have += take;
        i += take;

        /* drain every whole frame currently buffered */
        for (;;) {
            if (p->have >= 1 && p->buf[0] != UP_SYNC0) {
                slip(p);
                continue;
            }
            if (p->have >= 2 && p->buf[1] != UP_SYNC1) {
                slip(p);
                continue;
            }
            if (p->have < UP_HDR_LEN)
                break;                      /* header incomplete */
            if (!p->want) {
                int len = get_u16(p->buf + 3);
                if (len > UP_MAX_PAYLOAD) {  /* not a real header */
                    slip(p);
                    continue;
                }
                p->want = UP_HDR_LEN + len
                          + (p->framing == UP_FRAMING_V1 ? 0 : UP_CRC_LEN);
            }
            if (p->have < p->want)
                break;                      /* payload incomplete */
            if (p->framing != UP_FRAMING_V1) {
                /* A bad CRC is a corrupted frame or a false header (the
                 * sync pair inside some payload): drop ONE byte and hunt
                 * on, so a real frame inside the span is still found */
                int n = p->want - UP_CRC_LEN;
                if (up_crc16(p->buf + 2, n - 2, 0xFFFFu)
                    != get_u16(p->buf + n)) {
                    p->crc_errors++;
                    slip(p);
                    continue;
                }
            }
            if (cb)
                cb(ctx, p->buf[2], p->buf + UP_HDR_LEN,
                   p->want - UP_HDR_LEN
                   - (p->framing == UP_FRAMING_V1 ? 0 : UP_CRC_LEN));
            delivered++;
            if (p->have > p->want)
                memmove(p->buf, p->buf + p->want,
                        (size_t)(p->have - p->want));
            p->have -= p->want;
            p->want = 0;
        }
    }
    return delivered;
}

int up_decode_info(const uint8_t *payload, int len, up_info_t *out)
{
    if (len < 24)
        return -1;
    out->proto_ver = payload[0];
    out->n_modes = payload[1];
    out->fw_ver = get_u16(payload + 2);
    memcpy(out->uid, payload + 4, 12);
    out->caps = get_u32(payload + 16);
    out->sample_rate = get_u32(payload + 20);
    out->msg_max = len >= 26 ? get_u16(payload + 24) : 0;
    return 0;
}

int up_decode_status(const uint8_t *payload, int len, up_status_t *out)
{
    if (len < 32)
        return -1;
    out->rung = (int32_t)get_u32(payload + 0);
    out->snr_q8 = (int32_t)get_u32(payload + 4);
    out->tx_frames = get_u32(payload + 8);
    out->rx_frames = get_u32(payload + 12);
    out->timeouts = get_u32(payload + 16);
    out->retransmissions = get_u32(payload + 20);
    out->q_ctl = get_u16(payload + 24);
    out->q_inter = get_u16(payload + 26);
    out->q_bulk = get_u16(payload + 28);
    out->busy = payload[30];
    out->pending = payload[31];
    if (len >= 40) {
        out->peer_state = payload[32];
        out->peer_caps = payload[33];
        out->peer_msg_max = get_u16(payload + 34);
        out->peer_win_max = payload[36];
        out->peer_max_rung1 = payload[37];
        out->bc_free = get_u16(payload + 38);
        out->temp_q8 = len >= 42 ? (int16_t)get_u16(payload + 40)
                                 : UP_TEMP_NONE;
        out->rung_now = len >= 43 ? (int8_t)payload[42] : UP_RUNG_ABSENT;
        out->peer_codecs = len >= 44 ? payload[43] : 0;
        out->dropped = len >= 46 ? get_u16(payload + 44) : 0;
        out->station_id = len >= 49 ? payload[46] : 0;
        out->dst = len >= 49 ? payload[47] : 0;
        out->active = len >= 49 ? payload[48] : 0;
    } else {
        out->peer_state = out->peer_caps = out->peer_win_max = 0;
        out->peer_msg_max = 0;
        out->peer_max_rung1 = 0;
        out->bc_free = 0;
        out->temp_q8 = UP_TEMP_NONE;
        out->rung_now = UP_RUNG_ABSENT;
        out->peer_codecs = 0;
        out->dropped = 0;
        out->station_id = out->dst = out->active = 0;
    }
    /* bulk delivery: all six or none */
    out->xfer = len >= 61;
    out->bulk_acked = out->xfer ? get_u16(payload + 49) : 0;
    out->bulk_dropped = out->xfer ? get_u16(payload + 51) : 0;
    out->tx_done = out->xfer ? get_u16(payload + 53) : 0;
    out->tx_len = out->xfer ? get_u16(payload + 55) : 0;
    out->rx_done = out->xfer ? get_u16(payload + 57) : 0;
    out->rx_len = out->xfer ? get_u16(payload + 59) : 0;
    /* control / interactive delivery: all four or none */
    out->msgs = len >= 69;
    out->ctl_acked = out->msgs ? get_u16(payload + 61) : 0;
    out->ctl_dropped = out->msgs ? get_u16(payload + 63) : 0;
    out->inter_acked = out->msgs ? get_u16(payload + 65) : 0;
    out->inter_dropped = out->msgs ? get_u16(payload + 67) : 0;
    return 0;
}
