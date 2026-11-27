/* RECEIVE AUDIO TAP (`config audio_tap <N>`, UP_CFG_AUDIO_TAP): streams
 * what the converter captured -- the DC-blocked samples in the firmware's
 * capture FIFO -- to the host as EVT_AUDIO frames, so a board's input can
 * be recorded over USB for as long as wanted. Shared and host-testable
 * (tests/test_tap.c), like csense.c; the firmware owns the FIFO, the ISR
 * and the USB staging ring, this file owns everything in between.
 *
 * TIMELINE. The FIFO index counts CAPTURED samples: it stands still while
 * the board transmits (the tick drives the DAC instead) and while the
 * FIFO overruns. So the ISR also counts every tick, and records a SEAM --
 * (FIFO index, tick - index) -- whenever that difference changes, which
 * is at the first sample after each transmission or overrun
 * (audtap_note). A sample's tick is its index plus the offset of the
 * latest seam at or before it, and every frame says the tick of its
 * first sample, so the host can lay the recording on a real 12 kHz
 * timeline and see where the board was not listening.
 *
 * OWN READ INDEX. The tap reads the FIFO through its own index and never
 * moves the receivers' one, so it cannot affect reception. It could not
 * be fed from the receive path anyway: rxs_push blocks for ~2.5 s at a
 * frame's commit and then catches up at ~20x real time, far more than
 * USB carries, so a tap fed there would shed exactly around frames.
 * Reading the ring, it lags and catches up instead; a slot stays valid
 * until the writer laps it, and only a tap that falls that far behind
 * skips ahead (half a ring) and reports the samples it lost.
 *
 * FRAME PAYLOAD (EVT_AUDIO, 0x87), little-endian:
 *   u32 tick of the first sample, u8 N, u8 0, u16 samples LOST since the
 *   previous frame (saturating), then int16 samples spaced N ticks.
 * N = 1 is every sample (12 kHz, ~25 kB/s); N > 1 is the mean of each N
 * consecutive samples -- a boxcar, not an anti-alias filter. A frame
 * never spans a seam, and a frame shorter than AUDTAP_MAX is only sent
 * when a seam ends it; the samples in front of a seam that do not make
 * a whole N-group are skipped. */
#ifndef OFDM_AUDTAP_H
#define OFDM_AUDTAP_H

#include <stdint.h>

#define AUDTAP_HDR 8
#define AUDTAP_MAX 184          /* (384 - 8) / 2: usb_modem_emit's cap */
#define AUDTAP_LAP_MARGIN 512u  /* stay this far clear of the writer */

typedef struct { uint32_t w, off; } audtap_seam_t;

typedef struct {
    const int16_t *ring;                 /* the capture FIFO */
    uint32_t ring_n;                     /* power of two */
    const volatile audtap_seam_t *seam;  /* written by audtap_note */
    uint32_t seam_n;                     /* entries, power of two */
    int on;
    uint32_t r;                          /* next FIFO index to send */
    uint32_t off;                        /* tick - index at r */
    uint32_t seam_rd;                    /* seams consumed */
    uint32_t lost;                       /* skipped, not yet reported */
} audtap_t;

/* nonzero if one more frame may be staged now */
typedef int (*audtap_room_fn)(void *ctx);
typedef void (*audtap_emit_fn)(void *ctx, const uint8_t *p, int len);

void audtap_init(audtap_t *t, const int16_t *ring, uint32_t ring_n,
                 const volatile audtap_seam_t *seam, uint32_t seam_n);

/* One pass: send as many frames as room() allows. `w` is the writer's
 * FIFO index and `seams` its seam count, READ IN THAT ORDER (a seam at
 * an index below w is then guaranteed to be counted). decim <= 0 turns
 * the tap off, which keeps it at the live edge. Returns frames sent. */
int audtap_poll(audtap_t *t, int decim, uint32_t w, uint32_t seams,
                audtap_room_fn room, audtap_emit_fn emit, void *ctx);

/* ISR side, once per CAPTURED sample, before the FIFO index moves past
 * it: record a seam if tick - w changed. *count is published after the
 * entry is written. */
static inline void audtap_note(volatile audtap_seam_t *seam,
                               uint32_t seam_n, volatile uint32_t *count,
                               uint32_t *last_off, uint32_t w,
                               uint32_t tick)
{
    uint32_t off = tick - w;
    if (off != *last_off) {
        uint32_t k = *count;
        seam[k & (seam_n - 1)].w = w;
        seam[k & (seam_n - 1)].off = off;
        *count = k + 1;
        *last_off = off;
    }
}

#endif /* OFDM_AUDTAP_H */
