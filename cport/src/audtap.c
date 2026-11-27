/* Receive audio tap: the FIFO-to-frames half (audtap.h has the design). */
#include "audtap.h"

void audtap_init(audtap_t *t, const int16_t *ring, uint32_t ring_n,
                 const volatile audtap_seam_t *seam, uint32_t seam_n)
{
    t->ring = ring;
    t->ring_n = ring_n;
    t->seam = seam;
    t->seam_n = seam_n;
    t->on = 0;
    t->r = 0;
    t->off = 0;
    t->seam_rd = 0;
    t->lost = 0;
}

/* Consume the seams at or before FIFO index x (their offset now
 * applies); return the index of the next seam after x if it lies before
 * lim, else lim. */
static uint32_t seams_upto(audtap_t *t, uint32_t x, uint32_t lim,
                           uint32_t seams)
{
    if (seams - t->seam_rd > t->seam_n)   /* lapped: keep what is held */
        t->seam_rd = seams - t->seam_n;
    while (t->seam_rd != seams) {
        const volatile audtap_seam_t *s =
            &t->seam[t->seam_rd & (t->seam_n - 1)];
        uint32_t w = s->w;
        if ((int32_t)(w - x) > 0)
            return (int32_t)(w - lim) < 0 ? w : lim;
        t->off = s->off;
        t->seam_rd++;
    }
    return lim;
}

int audtap_poll(audtap_t *t, int decim, uint32_t w, uint32_t seams,
                audtap_room_fn room, audtap_emit_fn emit, void *ctx)
{
    uint32_t mask = t->ring_n - 1, n = (uint32_t)decim;
    int frames = 0;

    if (decim <= 0 || !t->on) {
        /* off, or just switched on: stand at the live edge */
        t->r = w;
        t->lost = 0;
        (void)seams_upto(t, w, w, seams);
        t->on = decim > 0;
        if (decim <= 0)
            return 0;
    }
    if (w - t->r > t->ring_n - AUDTAP_LAP_MARGIN) {   /* about to be lapped */
        uint32_t to = w - t->ring_n / 2;
        t->lost += to - t->r;
        t->r = to;
    }
    while (room(ctx)) {
        uint8_t p[AUDTAP_HDR + 2 * AUDTAP_MAX];
        uint32_t end, x, tick, m, k;
        uint32_t lost;

        (void)seams_upto(t, t->r, t->r, seams);
        end = t->r + AUDTAP_MAX * n;
        if ((int32_t)(end - w) > 0)
            end = w;
        end = seams_upto(t, t->r, end, seams);  /* never span a seam */
        m = (end - t->r) / n;
        if (m == 0) {
            if (end != w) {          /* < N samples before a seam: skip */
                t->r = end;
                continue;
            }
            break;                   /* nothing more yet */
        }
        if (m < AUDTAP_MAX && end == w)
            break;                   /* wait for a whole frame */
        tick = t->r + t->off;
        lost = t->lost > 0xFFFFu ? 0xFFFFu : t->lost;
        p[0] = (uint8_t)tick;
        p[1] = (uint8_t)(tick >> 8);
        p[2] = (uint8_t)(tick >> 16);
        p[3] = (uint8_t)(tick >> 24);
        p[4] = (uint8_t)n;
        p[5] = 0;
        p[6] = (uint8_t)lost;
        p[7] = (uint8_t)(lost >> 8);
        x = t->r;
        for (k = 0; k < m; k++) {
            int32_t acc = 0, v;
            uint32_t j;
            for (j = 0; j < n; j++, x++)
                acc += t->ring[x & mask];
            v = n == 1 ? acc
                       : (acc + (acc >= 0 ? (int32_t)n / 2
                                          : -(int32_t)n / 2)) / (int32_t)n;
            p[AUDTAP_HDR + 2 * k] = (uint8_t)v;
            p[AUDTAP_HDR + 2 * k + 1] = (uint8_t)((uint16_t)v >> 8);
        }
        emit(ctx, p, AUDTAP_HDR + 2 * (int)m);
        frames++;
        t->lost = 0;
        t->r = x;
    }
    return frames;
}
