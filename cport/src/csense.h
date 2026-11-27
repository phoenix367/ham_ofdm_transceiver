#ifndef OFDM_CSENSE_H
#define OFDM_CSENSE_H

/* Carrier sense, extracted from the radio firmware so its state machine
 * can be TESTED on the host (`make cstest`). Two detectors.
 *
 * ENERGY (the original): busy when the 40-ms mean square exceeds 9x a
 * tracked floor. Every constant here has a scar attached (the 8 kB
 * stress campaign):
 *
 *  - the floor's climb rate is per 40 ms WINDOW, not per call: at the
 *    firmware's 1 kHz call rate a per-call climb rose 40x too fast;
 *  - the warm-up gate covers the CONSUMER: evaluating the zeroed mean
 *    during ADC settling snapped the floor to its clamp and latched
 *    busy on a quiet wire until the rebase -- both boards' first-ever
 *    key-ups landed at CS_REBASE_MS to the millisecond;
 *  - CS_REBASE_MS must exceed the longest frame the STATION can emit
 *    (300 s > the 255-byte EXTREME worst case), not demoapp's 38 s;
 *  - feed it DC-FREE samples (dcblock.h): cs is mean SQUARE, and a
 *    peer DAC parked 0.83 V off mid-rail reads as 2.7e8 of permanent
 *    carrier while frames decode fine through it.
 *
 * NOISE SQUELCH (for an FM radio with its squelch OPEN). Such a
 * receiver is LOUDEST with nothing on the air: the radio stand measured
 * idle hiss at rms 13400 and a received frame 9 dB under it, so the
 * energy detector is inverted -- each peer carrier's quieting dragged
 * its floor down and the hiss that followed read busy for the 300-s
 * rebase (both boards held their transmitters; 0 of 6 messages). Radios
 * themselves detect a carrier by the QUIETING of the discriminator noise
 * above the voice band (classic noise squelch; the BK4819's "Ex-noise"
 * beside RSSI and glitch counts), and the board sees that noise in the
 * radio's audio: above 3.6 kHz the frame carries nothing (the
 * converter's floor) and the hiss is 23-34 dB over it. So:
 *
 *  - a 6th-order elliptic high-pass (-56..-88 dB over 0.3-2.9 kHz, flat
 *    from 3.6) and an 85-ms energy average in the feed (integer, ISR);
 *  - every 40 ms: a slow minimum (the floor, ~the converter's own noise)
 *    and the HISS level, learned only from windows 18 dB over that floor
 *    (a squelched radio's frames reach +9..+13 dB there and must never
 *    teach it);
 *  - the input is OPEN-SQUELCH FM once such hiss has been present most
 *    of the time (on after ~10 s, off only after ~3 min without it, so
 *    a 45-s frame cannot switch it off);
 *  - then busy = quieted: 8 dB under the hiss for 80 ms, released at
 *    5 dB under it for 80 ms (measured: a frame quiets it 26 dB on board
 *    A, ~15 on B's weaker hiss, the PTT lead 34). A quieting held for
 *    CS_QUIET_REBASE_MS is a new floor (the squelch was closed).
 *  - otherwise busy = the energy detector, exactly as before.
 *
 * The caller owns time: pass milliseconds to cs_busy(). cs_feed() is
 * ISR-safe (integer state, published means). */

#include <stdint.h>

#define CS_WIN 480               /* 40 ms at 12 kHz */
#define CS_RATIO_SQ 9.0          /* busy when mean > 9x floor */
#define CS_REBASE_MS 300000u     /* > the longest emittable frame */
#define CS_WARMUP_MS 1000u       /* no verdicts before the ring is real */
#define CS_CLIMB_MS 40u          /* floor climb cadence (0.05%/window) */

#define CS_HF_SHIFT 10           /* HF energy average: 1024 samples, 85 ms */
#define CS_HF_HISS_X 64.0        /* hiss: >= 18 dB over the HF floor */
#define CS_HF_OPEN 0.316         /* quieted: < -5 dB re the hiss ... */
#define CS_HF_CLOSE 0.5          /* ... released at > -3 dB */
/* The quieting is NOT always deep. The stand measured 25 dB on board A
 * in the morning and 8 dB (median, 10 % of windows less than 7.6) in the
 * evening, against 9.5 dB on B: under a carrier the far radio's own
 * transmit noise above 3.6 kHz -- its mic line, pre-emphasised -- comes
 * through. At the old -8 dB, 39 % of A's carrier windows read idle. Idle
 * hiss is steady: the quietest 1 % of its 85-ms averages sit 1.9-2.9 dB
 * under the median on both boards, which is the margin under -3/-5 dB.
 * And the hiss level is learned only from windows within CS_HF_LEARN of
 * it (after a CS_HF_ACQ-window acquisition): a carrier's frames sit 18+
 * dB over the converter's floor too, and learning from them dragged the
 * hiss estimate to the frame's own level, so the quieting of a long
 * frame vanished within a second or two of its start. A hiss that
 * really drops more than 3 dB is caught by CS_QUIET_REBASE_MS. */
#define CS_HF_LEARN 0.5          /* -3 dB */
#define CS_HF_ACQ 25             /* windows learned freely at first */
#define CS_HF_DELAY 2            /* decisions (x 40 ms) to open / close */
#define CS_QUIET_REBASE_MS 90000u /* > the longest frame (45 s) */
/* The HF floor is the CONVERTER's own noise above 3.6 kHz -- a hardware
 * constant, not a channel property. It drops at once to anything lower
 * (bounded below, so an anomalous silent input cannot pull it to zero
 * and make every frame look like hiss) and climbs only 2x per 6 h. It
 * first climbed 2x per 10 min: after ~40 min of idle on the stand the
 * floor had risen 16x, board B's weaker hiss (~38 dB re 1 LSB^2, against
 * A's ~50) no longer cleared CS_HF_HISS_X over it, the FM verdict
 * released, and the inverted energy detector held B's transmitter for
 * its 300-s rebase -- 6 messages queued, none sent. */
#define CS_HF_FLOOR_CLIMB 1.00000128 /* per 40 ms: 2x per 6 h */
#define CS_HF_FLOOR_MIN 8.0          /* below the converter: ~20-30 */

/* RECEIVE GATE support: cs_carrier() is the per-SAMPLE carrier flag the
 * firmware stamps beside the capture FIFO (rx_stream.c "RECEIVE GATE"),
 * so the receiver -- which can run seconds behind the air -- learns
 * whether a carrier was up AT the samples it is examining. It compares
 * the ISR's running averages with a threshold cs_busy() publishes, and
 * only where that comparison means something:
 *  - open-squelch FM: HF energy under CS_HF_OPEN x the hiss (quieted);
 *  - a QUIET input (energy floor under CS_GATE_QUIET: the wire, a
 *    squelched radio): the 40-ms mean over CS_RATIO_SQ x the floor;
 *  - anything else -- a loud input that is not recognised FM hiss (SSB
 *    noise, an FM radio before its hiss is learned), or no verdict yet:
 *    always 1. Energy cannot tell a frame under such noise from the
 *    noise, so the gate stays OPEN rather than deafen the receiver. */
#define CS_GATE_QUIET 1e6            /* mean square, ~-30 dBFS; quiet ~2e4 */
/* The gate's energy test is 64x the floor, not the verdict's 9x: a
 * squelched radio's muted output wanders ~10 dB over its quietest
 * window (measured: floor ~90, idle ~800), so 9x flickered on idle and
 * let the receivers start on it; frames sit 37 dB (wire) to 57 dB
 * (squelched radio) over the floor. */
#define CS_GATE_ENERGY_X 64.0
#define CS_GATE_OPEN 0u
#define CS_GATE_FM 1u
#define CS_GATE_ENERGY 2u

typedef struct {
    int16_t ring[CS_WIN];
    int pos;
    int64_t acc;
    volatile uint32_t mean;      /* published by cs_feed for cross-context reads */
    double floor_;
    uint32_t busy_since_ms;      /* 0 = not in a busy run */
    uint32_t climb_ms;
    /* noise squelch: ISR side */
    int32_t hz[3][4];            /* x1 x2 y1 y2 per biquad */
    int64_t hf_acc;
    volatile uint32_t hf_mean;   /* mean square above 3.6 kHz, published */
    /* noise squelch: main-loop side */
    double hf_floor, hf_hiss, hf_frac;
    int hf_acq;                  /* hiss windows learned so far, to CS_HF_ACQ */
    int fm_open, quieted, q_run, uq_run;
    uint32_t hf_ms, quiet_since_ms;
    /* receive gate: mode << 30 | threshold, ONE store so the ISR never
     * pairs one mode with the other's threshold */
    volatile uint32_t gate_word;
} csense_t;

void cs_init(csense_t *c);
void cs_feed(csense_t *c, int16_t v);          /* one sample, ISR-safe */
int cs_busy(csense_t *c, uint32_t now_ms);     /* verdict + floor update */
int cs_carrier(const csense_t *c);             /* per sample, ISR-safe */

#endif /* OFDM_CSENSE_H */
