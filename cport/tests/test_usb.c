/* Host link protocol: framing, round trips, and the ways a byte stream
 * can go wrong. No USB bus involved -- the codec is deliberately free of
 * one, which is what makes this testable at all. */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "../src/usb_proto.h"

static int g_pass, g_fail;

static void check(const char *name, int ok)
{
    printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (ok) g_pass++; else g_fail++;
}

/* --- collector for parsed frames ------------------------------------ */
#define MAXF 64
static struct { uint8_t type; int len; uint8_t data[UP_MAX_PAYLOAD]; } g_f[MAXF];
static int g_n;

static void sink(void *ctx, uint8_t type, const uint8_t *p, int len)
{
    (void)ctx;
    if (g_n >= MAXF) return;
    g_f[g_n].type = type;
    g_f[g_n].len = len;
    if (len > 0) memcpy(g_f[g_n].data, p, (size_t)len);
    g_n++;
}

static void reset(void) { g_n = 0; }

int main(void)
{
    static uint8_t buf[8192];
    up_parser_t par;
    int n;

    /* ---- a frame survives a round trip ---- */
    {
        const char *msg = "HELLO MODEM";
        n = up_encode(UP_EVT_LOG, msg, (int)strlen(msg), buf, sizeof(buf));
        reset();
        up_parser_init(&par);
        up_parser_push(&par, buf, n, sink, 0);
        check("round trip: one frame in, one out",
              n == UP_FRAME_LEN((int)strlen(msg)) && g_n == 1 &&
              g_f[0].type == UP_EVT_LOG &&
              g_f[0].len == (int)strlen(msg) &&
              memcmp(g_f[0].data, msg, strlen(msg)) == 0);
    }

    /* ---- the capacity check is exact ----
     * up_encode must refuse a buffer one byte short and accept one that
     * is exactly right. An off-by-one here writes past the caller's
     * buffer, and the frame length is easy to get wrong: a FIVE-byte
     * header and a TWO-byte CRC trailer (UP_FRAME_LEN). */
    {
        uint8_t small[16];
        int payload = 8;
        int exact = up_encode(UP_CMD_PING, "abcdefgh", payload, small,
                              UP_FRAME_LEN(payload));
        int over = up_encode(UP_CMD_PING, "abcdefgh", payload, small,
                             UP_FRAME_LEN(payload) - 1);
        check("encode: exact capacity accepted, one short refused",
              exact == UP_FRAME_LEN(payload) && over == -1);
    }

    /* ---- frames split across arbitrary chunk boundaries ----
     * USB delivers whatever the host asks for, and a 64-byte endpoint
     * cuts long frames wherever it likes. Feeding one byte at a time is
     * the worst case and must behave identically. */
    {
        uint8_t big[600];
        int i, k;
        for (i = 0; i < (int)sizeof(big); i++)
            big[i] = (uint8_t)(i * 31 + 7);
        n = up_encode(UP_EVT_MESSAGE, big, (int)sizeof(big), buf,
                      sizeof(buf));
        reset();
        up_parser_init(&par);
        for (k = 0; k < n; k++)
            up_parser_push(&par, buf + k, 1, sink, 0);
        check("frame reassembles when fed one byte at a time",
              g_n == 1 && g_f[0].len == (int)sizeof(big) &&
              memcmp(g_f[0].data, big, sizeof(big)) == 0 &&
              par.resyncs == 0);
    }

    /* ---- several frames coalesced into one read ---- */
    {
        int pos = 0, k;
        for (k = 0; k < 5; k++) {
            uint8_t body[3] = { (uint8_t)k, 0xAA, 0x55 };
            pos += up_encode(UP_EVT_DIAG, body, 3, buf + pos,
                             (int)sizeof(buf) - pos);
        }
        reset();
        up_parser_init(&par);
        up_parser_push(&par, buf, pos, sink, 0);
        check("five coalesced frames come out as five",
              g_n == 5 && g_f[4].data[0] == 4 && par.resyncs == 0);
    }

    /* ---- garbage before a good frame is skipped, not swallowed ----
     * The device may be mid-transmission when the host opens the
     * endpoint. Resynchronising must find the next real frame rather
     * than lose it. */
    {
        uint8_t junk[9] = { 0x00, 0xFF, 0xA5, 0x11, 0x5A, 0xA5, 0xA5,
                            0x01, 0x02 };
        int good;
        memcpy(buf, junk, sizeof(junk));
        good = up_encode(UP_CMD_PING, "wxyz", 4, buf + sizeof(junk),
                         (int)sizeof(buf) - (int)sizeof(junk));
        reset();
        up_parser_init(&par);
        up_parser_push(&par, buf, (int)sizeof(junk) + good, sink, 0);
        check("leading garbage is resynced past, frame still delivered",
              g_n == 1 && g_f[0].type == UP_CMD_PING &&
              g_f[0].len == 4 &&
              memcmp(g_f[0].data, "wxyz", 4) == 0 && par.resyncs > 0);
    }

    /* ---- a length field larger than the protocol allows is rejected ----
     * Otherwise a corrupted header stalls the parser forever waiting for
     * a frame that will never arrive. */
    {
        uint8_t evil[5] = { UP_SYNC0, UP_SYNC1, UP_EVT_LOG, 0xFF, 0xFF };
        int good;
        memcpy(buf, evil, sizeof(evil));
        good = up_encode(UP_RSP_PONG, "ok", 2, buf + sizeof(evil),
                         (int)sizeof(buf) - (int)sizeof(evil));
        reset();
        up_parser_init(&par);
        up_parser_push(&par, buf, (int)sizeof(evil) + good, sink, 0);
        check("impossible length is rejected, parser recovers",
              g_n == 1 && g_f[0].type == UP_RSP_PONG && par.resyncs > 0);
    }

    /* ---- oversize payloads are refused at encode ---- */
    {
        static uint8_t huge[UP_MAX_PAYLOAD + 1];
        check("payload above UP_MAX_PAYLOAD refused",
              up_encode(UP_EVT_MESSAGE, huge, UP_MAX_PAYLOAD + 1, buf,
                        sizeof(buf)) == -1 &&
              up_encode(UP_EVT_MESSAGE, huge, UP_MAX_PAYLOAD, buf,
                        sizeof(buf)) == UP_MAX_FRAME);
    }

    /* ---- zero-length payloads are legal (UP_CMD_INFO has none) ---- */
    {
        n = up_encode(UP_CMD_INFO, 0, 0, buf, sizeof(buf));
        reset();
        up_parser_init(&par);
        up_parser_push(&par, buf, n, sink, 0);
        check("zero-length frame round trips",
              n == UP_FRAME_LEN(0) && g_n == 1 && g_f[0].len == 0 &&
              g_f[0].type == UP_CMD_INFO);
    }

    /* ---- fixed-layout payloads survive, byte order included ---- */
    {
        up_info_t in, out2;
        int i;
        memset(&in, 0, sizeof(in));
        in.proto_ver = 1;
        in.n_modes = 3;
        in.fw_ver = 0x0104;
        for (i = 0; i < 12; i++)
            in.uid[i] = (uint8_t)(0x10 + i);
        in.caps = UP_CAP_LDPC | UP_CAP_BURST;
        in.sample_rate = 12000;
        n = up_encode_info(&in, buf, sizeof(buf));
        reset();
        up_parser_init(&par);
        up_parser_push(&par, buf, n, sink, 0);
        memset(&out2, 0, sizeof(out2));
        check("info payload round trips exactly",
              g_n == 1 && g_f[0].type == UP_RSP_INFO &&
              up_decode_info(g_f[0].data, g_f[0].len, &out2) == 0 &&
              out2.proto_ver == 1 && out2.n_modes == 3 &&
              out2.fw_ver == 0x0104 && out2.caps == in.caps &&
              out2.sample_rate == 12000 &&
              memcmp(out2.uid, in.uid, 12) == 0);
    }
    {
        up_status_t in, out2;
        memset(&in, 0, sizeof(in));
        in.rung = -1;                 /* the "nothing yet" value */
        in.snr_q8 = -1536;            /* -6.0 dB, and negative on the wire */
        in.tx_frames = 4000000000u;   /* past INT32_MAX, must not wrap */
        in.rx_frames = 7;
        in.q_bulk = 3;
        in.busy = 1;
        n = up_encode_status(&in, buf, sizeof(buf));
        reset();
        up_parser_init(&par);
        up_parser_push(&par, buf, n, sink, 0);
        memset(&out2, 0, sizeof(out2));
        check("status payload round trips, negatives and >2^31 intact",
              g_n == 1 &&
              up_decode_status(g_f[0].data, g_f[0].len, &out2) == 0 &&
              out2.rung == -1 && out2.snr_q8 == -1536 &&
              out2.tx_frames == 4000000000u && out2.rx_frames == 7 &&
              out2.q_bulk == 3 && out2.busy == 1);
    }

    /* ---- the status frame fits the buffer callers are told to use --
     * this is the regression for a field appended to up_status_t while
     * a caller still sized its buffer from the old literal: encode
     * refused, and the board stopped pushing status altogether. ---- */
    {
        up_status_t in;
        uint8_t exact[UP_FRAME_LEN(UP_STATUS_LEN)];
        uint8_t tight[UP_FRAME_LEN(UP_STATUS_LEN) - 1];
        up_status_t out3;
        memset(&in, 0, sizeof(in));
        in.temp_q8 = (int16_t)(37 * 256);
        in.rung_now = 9;
        in.dropped = 1234;
        in.station_id = 5;
        in.dst = 7;
        in.active = 9;
        in.bulk_acked = 65535;          /* wraps: carried as is */
        in.bulk_dropped = 2;
        in.tx_done = 1600;
        in.tx_len = 3200;
        in.rx_done = 400;
        in.rx_len = 3184;
        in.ctl_acked = 3;
        in.ctl_dropped = 4;
        in.inter_acked = 65534;
        in.inter_dropped = 6;
        in.busy = UP_CHAN_VALID | UP_CHAN_RX | UP_CHAN_CARRIER;
        n = up_encode_status(&in, exact, (int)sizeof(exact));
        memset(&out3, 0, sizeof(out3));
        check("status encodes into UP_FRAME_LEN(UP_STATUS_LEN) exactly",
              n == (int)sizeof(exact));
        check("a status frame one byte short is refused, not truncated",
              up_encode_status(&in, tight, (int)sizeof(tight)) < 0);
        reset();
        up_parser_init(&par);
        up_parser_push(&par, exact, n, sink, 0);
        check("die temperature survives the round trip",
              g_n == 1 &&
              up_decode_status(g_f[0].data, g_f[0].len, &out3) == 0 &&
              out3.temp_q8 == (int16_t)(37 * 256));
        check("the current rung survives the round trip",
              out3.rung_now == 9);
        {   /* the record GREW for peer_codecs: a 43-byte frame from a
             * firmware that predates it must still decode, with the
             * codec field reading 0 = "never said" rather than being
             * refused. Same contract temp_q8 and rung_now established. */
            up_status_t o43;
            /* `exact` holds a full frame; its payload truncated to 43
             * bytes is precisely what a pre-codec firmware would send */
            check("a 43-byte status decodes, peer_codecs absent",
                  up_decode_status(exact + UP_HDR_LEN, 43, &o43) == 0
                  && o43.peer_codecs == 0 && o43.rung_now == 9);
            /* and the drop counter: present at 46, 0 from a 44-byte
             * frame (a firmware with no retransmission limit) */
            check("the dropped-message count survives the round trip",
                  up_decode_status(exact + UP_HDR_LEN, UP_STATUS_LEN,
                                   &o43) == 0 && o43.dropped == 1234);
            /* station addressing: three bytes at 46..48, and a 46-byte
             * frame (a firmware without addressing) reads them as 0 */
            check("station id, destination and active peer round-trip",
                  up_decode_status(exact + UP_HDR_LEN, UP_STATUS_LEN,
                                   &o43) == 0 && o43.station_id == 5
                  && o43.dst == 7 && o43.active == 9);
            check("a 46-byte status decodes, addressing absent = 0",
                  up_decode_status(exact + UP_HDR_LEN, 46, &o43) == 0
                  && o43.station_id == 0 && o43.dst == 0 && o43.active == 0
                  && o43.dropped == 1234);
            /* bulk delivery: six u16 at 49..60, all or none */
            check("bulk delivery counters and progress round-trip",
                  up_decode_status(exact + UP_HDR_LEN, UP_STATUS_LEN,
                                   &o43) == 0 && o43.xfer == 1
                  && o43.bulk_acked == 65535 && o43.bulk_dropped == 2
                  && o43.tx_done == 1600 && o43.tx_len == 3200
                  && o43.rx_done == 400 && o43.rx_len == 3184);
            /* control / interactive delivery: four u16 at 61..68, all
             * or none; a 61-byte frame is the firmware before them */
            check("the channel byte round-trips (reported, receiving, "
                  "carrier)",
                  up_decode_status(exact + UP_HDR_LEN, UP_STATUS_LEN,
                                   &o43) == 0
                  && o43.busy == (UP_CHAN_VALID | UP_CHAN_RX
                                  | UP_CHAN_CARRIER));
            check("control and interactive delivery counters round-trip",
                  up_decode_status(exact + UP_HDR_LEN, UP_STATUS_LEN,
                                   &o43) == 0 && o43.msgs == 1
                  && o43.ctl_acked == 3 && o43.ctl_dropped == 4
                  && o43.inter_acked == 65534 && o43.inter_dropped == 6);
            check("a 61-byte status decodes, message delivery absent",
                  up_decode_status(exact + UP_HDR_LEN, 61, &o43) == 0
                  && o43.msgs == 0 && o43.inter_acked == 0
                  && o43.inter_dropped == 0 && o43.xfer == 1
                  && o43.rx_len == 3184);
            check("a 49-byte status decodes, bulk delivery absent",
                  up_decode_status(exact + UP_HDR_LEN, 49, &o43) == 0
                  && o43.xfer == 0 && o43.bulk_acked == 0
                  && o43.tx_len == 0 && o43.rx_len == 0
                  && o43.active == 9);
            check("a 44-byte status decodes, dropped absent = 0",
                  up_decode_status(exact + UP_HDR_LEN, 44, &o43) == 0
                  && o43.dropped == 0 && o43.rung_now == 9);
        }
        /* an older firmware's 40-byte status must still decode, with
         * the temperature reported ABSENT rather than as 0 C */
        memset(&out3, 0, sizeof(out3));
        check("a 40-byte status decodes, temperature absent",
              up_decode_status(g_f[0].data, 40, &out3) == 0 &&
              out3.temp_q8 == UP_TEMP_NONE
              && out3.rung_now == UP_RUNG_ABSENT);
        /* -1 is a legitimate value ("no rung yet") and must not be
         * confused with the field being missing */
        memset(&out3, 0, sizeof(out3));
        in.rung_now = -1;
        n = up_encode_status(&in, exact, (int)sizeof(exact));
        reset();
        up_parser_init(&par);
        up_parser_push(&par, exact, n, sink, 0);
        check("rung -1 (none yet) is distinct from the field being absent",
              g_n == 1 &&
              up_decode_status(g_f[0].data, g_f[0].len, &out3) == 0 &&
              out3.rung_now == -1 && out3.rung_now != UP_RUNG_ABSENT);
    }

    /* ---- truncated fixed payloads are refused, not read past ---- */
    {
        up_info_t o;
        up_status_t s;
        uint8_t short_[8] = { 0 };
        check("short fixed payloads are refused",
              up_decode_info(short_, 8, &o) == -1 &&
              up_decode_status(short_, 8, &s) == -1);
    }

    /* ---- the host's goodbye: a payload-less command ---- */
    {
        n = up_encode(UP_CMD_DISCONNECT, "", 0, buf, sizeof(buf));
        reset();
        up_parser_init(&par);
        up_parser_push(&par, buf, n, sink, 0);
        check("DISCONNECT (0x07, empty) frames in 7 bytes and parses",
              n == UP_FRAME_LEN(0) && g_n == 1 &&
              g_f[0].type == UP_CMD_DISCONNECT && g_f[0].len == 0);
    }

    /* ---- callsign beacon: CMD_BEACON framing, EVT_BEACON round trip ---- */
    {
        static const uint8_t set[UP_BEACON_SET_LEN] = {
            UP_BEACON_SET, 'R', '9', 'F', 'E', 'U', ' ', ' ', ' ', ' ', ' ',
            'L', 'O', '8', '8', 'C', 'A' };
        uint8_t send[2] = { UP_BEACON_SEND, 0xFF };
        up_beacon_evt_t e = { 0, -770, 15, "R9FEU", "LO88CA" }, d;
        int ok;
        reset();
        up_parser_init(&par);
        n = up_encode(UP_CMD_BEACON, set, sizeof(set), buf, sizeof(buf));
        up_parser_push(&par, buf, n, sink, 0);
        n = up_encode(UP_CMD_BEACON, send, sizeof(send), buf, sizeof(buf));
        up_parser_push(&par, buf, n, sink, 0);
        check("BEACON (0x0A) set (17 B) and send (2 B) frame and parse",
              g_n == 2 && g_f[0].type == UP_CMD_BEACON
              && g_f[0].len == UP_BEACON_SET_LEN
              && g_f[1].type == UP_CMD_BEACON && g_f[1].len == 2);
        n = up_encode_beacon_evt(&e, buf, sizeof(buf));
        ok = n == UP_FRAME_LEN(UP_BEACON_EVT_LEN) && UP_BEACON_EVT_LEN == 20
             && buf[2] == UP_EVT_BEACON
             && memcmp(buf + UP_HDR_LEN + 4, "R9FEU     LO88CA", 16) == 0;
        ok &= up_decode_beacon_evt(buf + UP_HDR_LEN, UP_BEACON_EVT_LEN, &d)
                  == 0
              && d.rung == 0 && d.snr_q8 == -770 && d.mode == 15
              && strcmp(d.call, "R9FEU") == 0 && strcmp(d.qth, "LO88CA") == 0;
        ok &= up_decode_beacon_evt(buf + UP_HDR_LEN, UP_BEACON_EVT_LEN - 1,
                                   &d) == -1;
        check("EVT_BEACON (0x8B) is 20 B, space-padded, round-trips; "
              "a short one is refused", ok);
    }

    /* ---- framing v2: the CRC trailer ---- */
    {
        static const uint8_t goodbye[7] = {
            UP_SYNC0, UP_SYNC1, UP_CMD_DISCONNECT, 0x00, 0x00, 0x0C, 0x49 };
        check("CRC-16/CCITT-FALSE check value: \"123456789\" -> 0x29B1",
              up_crc16((const uint8_t *)"123456789", 9, 0xFFFFu) == 0x29B1);
        n = up_encode(UP_CMD_DISCONNECT, "", 0, buf, sizeof(buf));
        check("the goodbye is A5 5A 07 00 00 0C 49 (pinned in "
              "host/test_modem.py too)",
              n == 7 && memcmp(buf, goodbye, 7) == 0);
    }
    {   /* one flipped payload bit: refused and counted, the next frame
         * still arrives */
        int a = up_encode(UP_EVT_LOG, "corrupt me", 10, buf, sizeof(buf));
        int b = up_encode(UP_RSP_PONG, "ok", 2, buf + a,
                          (int)sizeof(buf) - a);
        buf[UP_HDR_LEN + 3] ^= 0x10;
        reset();
        up_parser_init(&par);
        up_parser_push(&par, buf, a + b, sink, 0);
        check("a corrupted frame is refused and counted; the next arrives",
              g_n == 1 && g_f[0].type == UP_RSP_PONG && par.crc_errors == 1);
    }
    {   /* THE FIELD FAILURE: a host lost 128 bytes (two 64-byte packets)
         * at frame offset 64 of a 2172-byte file part, between status
         * frames. Framing v1 filled the hole from the next frames and
         * delivered the part corrupted; v2 must drop it and deliver every
         * status frame. */
        static uint8_t msg[2172], stream[8192], v1[8192];
        static const uint8_t st[UP_STATUS_LEN] = { 0 };
        int i, pos = 0, len_m, ok1, k, statuses, p1 = 0, frames[8], nf = 0;
        for (i = 0; i < (int)sizeof(msg); i++)
            msg[i] = (uint8_t)(i * 131 + 7);
        for (k = 0; k < 6; k++) {               /* S M S S S S */
            int at = pos;
            if (k == 1)
                pos += up_encode(UP_EVT_MESSAGE, msg, sizeof(msg),
                                 stream + pos, (int)sizeof(stream) - pos);
            else
                pos += up_encode(UP_EVT_STATUS, st, UP_STATUS_LEN,
                                 stream + pos, (int)sizeof(stream) - pos);
            frames[nf++] = at;
        }
        frames[nf] = pos;
        /* v1 copy of the same frames, each without its trailer */
        for (k = 0; k < nf; k++) {
            int fl = frames[k + 1] - frames[k] - UP_CRC_LEN;
            memcpy(v1 + p1, stream + frames[k], (size_t)fl);
            p1 += fl;
        }
        /* the hole: 128 bytes at offset 64 of the message frame, in both */
        len_m = frames[1];
        memmove(stream + len_m + 64, stream + len_m + 192,
                (size_t)(pos - len_m - 192));
        pos -= 128;
        memmove(v1 + len_m + 64, v1 + len_m + 192,
                (size_t)(p1 - len_m - 192));
        p1 -= 128;

        reset();
        up_parser_init(&par);
        up_parser_push(&par, stream, pos, sink, 0);
        for (k = 0, statuses = 0, ok1 = 1; k < g_n; k++) {
            statuses += g_f[k].type == UP_EVT_STATUS;
            ok1 &= g_f[k].type != UP_EVT_MESSAGE;
        }
        check("v2: the holed file part is dropped, all 5 status frames "
              "arrive", ok1 && statuses == 5 && par.crc_errors >= 1);

        reset();
        up_parser_init(&par);
        par.framing = UP_FRAMING_V1;
        up_parser_push(&par, v1, p1, sink, 0);
        for (k = 0, ok1 = 0; k < g_n; k++)
            if (g_f[k].type == UP_EVT_MESSAGE && g_f[k].len == 2172
                && memcmp(g_f[k].data, msg, sizeof(msg)) != 0)
                ok1 = 1;
        check("control, v1: the same hole is delivered as a full-length, "
              "CORRUPTED part", ok1);
    }
    {   /* old firmware: a v1 frame is the v2 frame without its trailer */
        n = up_encode(UP_EVT_LOG, "legacy", 6, buf, sizeof(buf));
        reset();
        up_parser_init(&par);
        par.framing = UP_FRAMING_V1;
        up_parser_push(&par, buf, n - UP_CRC_LEN, sink, 0);
        check("framing v1 (old firmware) still parses",
              g_n == 1 && g_f[0].len == 6
              && memcmp(g_f[0].data, "legacy", 6) == 0 && par.resyncs == 0);
    }

    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
