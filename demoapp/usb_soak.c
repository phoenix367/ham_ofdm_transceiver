/* usb_soak: measure the board -> host USB stream for losses.
 * Framing v2 (CRC) boards report lost packets as CRC ERRORS, frames
 * refused whole; a v1 board can only show them as resyncs.
 *
 *   usb_soak SERIAL SECONDS [TAP_DECIM] [READ_TIMEOUT_MS]
 *
 * Attaches like a console, turns the board's receive audio tap on (a
 * continuous stream of large frames, so almost every read lands
 * mid-frame), reads for SECONDS with the given per-read timeout, and
 * counts what the frame parser saw. A lost packet shows as RESYNCS (the
 * parser hunting for the next sync) and, on framing-v2 firmware, as CRC
 * ERRORS; on v1 firmware also as frames of unknown type. A healthy
 * stream reads 0 everywhere.
 *
 * OFDM_USB_SYNC_READ=1 selects usb_host.c's old cancelling reader: the
 * A/B that pinned "corrupt compressed stream" on a received file part. */
#define _POSIX_C_SOURCE 200809L
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "../cport/src/usb_proto.h"
#include "usb_host.h"

static usbh_t *g_u;
static long g_frames, g_audio, g_status, g_other, g_unknown, g_audio_bytes;

static void send(uint8_t type, const void *p, int len)
{
    uint8_t out[UP_MAX_FRAME];
    int n = up_encode(type, p, len, out, (int)sizeof(out));
    if (n > 0 && usbh_framing(g_u) < UP_FRAMING_V2)
        n -= UP_CRC_LEN;                /* old firmware: no trailer */
    if (n > 0 && usbh_write(g_u, out, n) != n)
        fprintf(stderr, "usb write failed\n");
}

static void config(int key, int32_t v)
{
    uint8_t b[5];
    b[0] = (uint8_t)key;
    memcpy(b + 1, &v, 4);
    send(UP_CMD_CONFIG, b, 5);
}

static void on_frame(void *ctx, uint8_t type, const uint8_t *pl, int len)
{
    (void)ctx; (void)pl;
    g_frames++;
    if (type == UP_EVT_AUDIO) {
        g_audio++;
        g_audio_bytes += len;
    } else if (type == UP_EVT_STATUS) {
        g_status++;
    } else if (type >= 0x80 && type <= 0x8F) {
        g_other++;
    } else {
        g_unknown++;                    /* a frame cut from the wrong bytes */
    }
}

static double now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

int main(int argc, char **argv)
{
    up_parser_t p;
    uint8_t buf[512];
    double t0, last_ping = 0;
    int secs, decim, tmo;
    long bytes = 0, quiet_reads = 0, reads = 0;

    if (argc < 3) {
        fprintf(stderr, "usage: %s SERIAL SECONDS [TAP_DECIM] "
                        "[READ_TIMEOUT_MS]\n", argv[0]);
        return 2;
    }
    secs = atoi(argv[2]);
    decim = argc > 3 ? atoi(argv[3]) : 1;
    tmo = argc > 4 ? atoi(argv[4]) : 50;
    g_u = usbh_open(argv[1]);
    if (!g_u)
        return 1;
    up_parser_init(&p);
    p.framing = usbh_framing(g_u);
    send(UP_CMD_INFO, 0, 0);
    config(5, decim);                   /* audio_tap */
    t0 = now();
    while (now() - t0 < secs) {
        int n;
        if (now() - last_ping >= 1.0) {
            uint32_t tok = (uint32_t)(now() * 1000);
            send(UP_CMD_PING, &tok, 4);
            last_ping = now();
        }
        n = usbh_read(g_u, buf, (int)sizeof(buf), tmo);
        reads++;
        if (n < 0) {
            fprintf(stderr, "usb read failed\n");
            break;
        }
        if (!n)
            quiet_reads++;
        bytes += n;
        up_parser_push(&p, buf, n, on_frame, 0);
    }
    config(5, 0);
    send(UP_CMD_DISCONNECT, 0, 0);
    printf("%s reader, %d ms reads, %d s: %ld bytes in %ld reads (%ld "
           "quiet), %ld frames: %ld audio (%ld B), %ld status, %ld other, "
           "%ld UNKNOWN; RESYNCS %u; CRC ERRORS %u (framing v%d); "
           "ring overflow %ld\n",
           getenv("OFDM_USB_SYNC_READ") ? "old (cancelling)" : "queued",
           tmo, secs, bytes, reads, quiet_reads, g_frames, g_audio,
           g_audio_bytes, g_status, g_other, g_unknown, p.resyncs,
           p.crc_errors, usbh_framing(g_u), usbh_overflow(g_u));
    usbh_close(g_u);
    return 0;
}
