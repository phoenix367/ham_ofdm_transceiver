#include <string.h>
#ifdef RXS_TRACE
#include <stdio.h>
#endif

#include "rx_stream.h"
#include "rx_internal.h"
#include "rx_detect.h"
#include "packets.h"
#include "conv.h"
#include "ldpc.h"
#include "fxp.h"
#include "fft.h"
#include "dsp.h"
#include "rom_tables.h"
#include "rom_modes.h"


#define MAX_SHIFTS 33                    /* +-16 mask-roll grid, EXTREME */
/* Summary ring per instance, sized by that instance's OWN mode: it only
 * ever scans its own tone window (15 / 30 / 120 blocks). Giving all
 * three the EXTREME count cost 110 kB for nothing. Caps are powers of
 * two so the index stays a mask. */
#define BLK_CAP 128                      /* EXTREME: >= 120 blocks */
#ifndef WEAK_COMMIT_X      /* -DWEAK_COMMIT_X=1 disables the gate (A/B) */
#define WEAK_COMMIT_X 64   /* region-end commit needs metric >= 64x thr^2 */
#endif
#define BLK_CAP_NORMAL 16                /* >= 15  */
#define BLK_CAP_ROBUST 32                /* >= 30  */
#define BLK_TOTAL (BLK_CAP_NORMAL + BLK_CAP_ROBUST + BLK_CAP)
#define DECLINE_BLOCKS 3
/* PREEMPTION. The tone stage keeps evaluating windows while the header
 * and data states run, as a CHALLENGER tracked by the same region /
 * stability rules as the search. A challenger that would commit and
 * whose preamble arrives with more tone-bin energy than the one this
 * frame was committed on (by RXS_PREEMPT_LOG2_Q4) aborts the decode
 * and is committed in its place.
 *
 * Why: a same-mode frame 20 dB below ours (10 dB under the noise at
 * +10 dB SNR) still detects -- its tone comb has ~+9 dB per-bin SNR --
 * and its header often decodes, after which this receiver used to spend
 * the stranger's whole data block (2.1 s NORMAL, 32 s EXTREME) deaf;
 * our own preamble inside that window was consumed and, the search
 * being newest-block-only, never revisited. Measured 18-28 % PER at
 * NORMAL +10 dB from ISR -20 dB up against a frame-at-once model that
 * lost nothing (experiments/interference.py). The ratio, not a plain
 * "any new peak": an interferer at or above our own power destroys the
 * frame in progress anyway (ISR 0 dB is ~100 % PER in the sweep), so
 * switching to the stronger signal is right on average, and the 3 dB
 * margin keeps an equal-power stranger, which may or may not kill the
 * frame in hand, from taking it for certain.
 * -DRXS_PREEMPT=0 builds the old behaviour for A/B. */
#ifndef RXS_PREEMPT
#define RXS_PREEMPT 1
#endif
/* COLOURED-NOISE MODE of the tone metric (RXS_WHITEN).
 *
 * The tone contrast compares the comb bins with the whole band's average,
 * the right statistic in WHITE noise and the wrong one in coloured noise:
 * an FM receiver with its squelch open delivers hiss ~30 dB stronger at
 * 300-1000 Hz than at 3-5 kHz, and the frequency search slides the comb
 * toward the loud end and finds "contrast" with no tone present. Measured
 * on the radio stand's own hiss (replayed through this receiver): ~1
 * NORMAL tone commit a second, ~1/3 s ROBUST, ~1/9 s EXTREME, nearly all
 * at the low EDGE of the shift range, most passing the ZC stage into a
 * failed header -- deaf ~25 % of the time in each mode, and in Gaussian
 * noise COLOURED to that hiss (same false-alarm rates, so it is the
 * spectrum, nothing else) the shipped receiver decoded 0 of 200 frames
 * at any SNR tried, NORMAL and EXTREME alike.
 *
 * So when the input is coloured, two things change, together:
 *  - WHITENING: every bin's power is divided by a slowly learned noise
 *    shape, the LOG-domain average of log2(pow_k) - log2(block mean)
 *    (the ratio average is biased: bins carrying most of the band ARE
 *    most of the mean they are divided by -- measured 2.4 dB under-read
 *    at bin 7). Learned only while SEARCHING, time constant 1024 blocks
 *    (22 s NORMAL, 44 s ROBUST/EXTREME), 64 for the first 256 so a board
 *    learns its input within seconds; weights within +-6 octaves.
 *  - REACH BAND: the contrast's reference is only the bins the comb can
 *    reach (its lowest/highest tooth +- max_shift + 2: NORMAL 5..55 =
 *    230-2580 Hz, EXTREME 13..107 = 300-2510 Hz), not 0-6 kHz -- above
 *    an FM radio's ~3 kHz cutoff the hiss is 30-50 dB down, beyond what
 *    any weight clamp could undo, and whitening alone changed nothing.
 *    Scaled (cfac) so its white-noise baseline equals the full band's:
 *    the contrast counts the comb in its bin total, so without the scale
 *    the reach band alone read 1.31 instead of 1.10 in white noise and
 *    NORMAL committed 97 times in 90 s of it.
 *
 * Why only when COLOURED: each change costs sensitivity in white noise,
 * measured paired at the EXTREME knee (-18 dB, 300 trials): 211 decoded
 * shipped, 131 reach band alone, 127 whitening alone (the shape learns a
 * little of the preamble's own 5-s tone field; the reach band makes the
 * tones' leakage into neighbouring bins a 3x larger share of the
 * reference). So the receiver measures how coloured its input is --
 * the TILT of the learned log shape, median of the reach band's lowest
 * third minus median of its highest (FM hiss ~4.4 octaves; a median
 * ignores the narrow things that must not engage it: a carrier's bin, a
 * notch's hole, a preamble comb) -- and engages above 1 octave, releases
 * below 0.6, deciding every 16 blocks. On a white input it IS the
 * shipped detector, bit for bit. A switch leaves one tone window
 * unevaluated so no window mixes the two kinds of block. The learning
 * itself is gated so only NOISE teaches it (see block_summary), and a
 * notch added to the bank restarts its fast phase.
 *
 * Results (paired, byte-identical inputs): white noise IDENTICAL at both
 * knees (NORMAL 70/117/150 of 200 at -10/-9.5/-9 dB, EXTREME 72/211/252
 * of 300 at -19/-18/-17.5); noise coloured to the stand's hiss: NORMAL
 * 39/149/196 of 200 at -8/-6/-4 dB (shipped 0/0/0), EXTREME 42/133/191
 * at -14/-12/-9 (shipped 0/0/0); 90 s of each board's real hiss: 8-10
 * NORMAL, 2-4 ROBUST, 1 EXTREME tone commits, all inside the first
 * 5.5 s of learning (shipped 123 / 33-36 / 7-10); the interference
 * sweep's C-stream rows unchanged, the CW-carrier row included.
 * RXS_WHITEN 0 = never (the shipped detector), 1 = when coloured, 2 =
 * always (for measurement). */
#ifndef RXS_WHITEN
#define RXS_WHITEN 1
#endif
#define WHITEN_TAU_LOG2 10        /* steady state: 1024 blocks */
#define WHITEN_FAST_LOG2 6        /* the first WHITEN_FAST_N updates */
#define WHITEN_FAST_N 256
#define WHITEN_CLAMP_Q12 (6 << 12) /* weights within +-6 octaves of 1 */
#define WHITEN_ON_Q16 65536       /* engage: band tilt > 1 octave */
#define WHITEN_OFF_Q16 39322      /* release: band tilt < 0.6 octave */
#define WHITEN_DECIDE_EVERY 16    /* blocks between colour decisions */
#define WHITEN_STEP_Q16 (2 << 16) /* one update moves a bin <= 2 octaves */
#define WHITEN_HOLE_LOG2 20       /* a bin 2^20 (60 dB) under the mean:
                                   * the block is not noise */
#define WHITEN_PEAK_LOG2 6        /* ... or one 2^6 (18 dB) over the
                                   * mean of the OTHER reach bins */
#define WHITEN_LVL_WIN_Q16 65536  /* learn only within +-3 dB of the
                                   * background level ... */
#define WHITEN_REBASE_S 60        /* ... which moves to a new level held
                                   * this long (> the longest frame) */
/* The bar is the challenger's TONE-BIN ENERGY against the locked
 * frame's, as log2 in Q4 (16 = one octave = 3 dB), not the metric
 * ratio: the contrast metric saturates against its 1 % floor
 * regularizer once the per-bin SNR passes ~20 dB, so two strong
 * preambles 12 dB apart score the same and the ratio cannot order
 * them. Tone-bin energy is what "stronger" means and does not
 * saturate. Our own data symbols in the challenger's window put only
 * n_mask/N_DATA_CARRIERS of our power in the tone bins (~-8 dB), below
 * the bar even before the challenger has to pass the commit rule. */
#ifndef RXS_PREEMPT_LOG2_Q4
#define RXS_PREEMPT_LOG2_Q4 16
#endif
/* ZC search margin either side of the tone field's end, in blocks.
 *
 * Counted in BLOCKS, not samples, so it tracks B -- which is what the
 * candidate's error tracks: cs_abs is a block boundary, so it is wrong
 * by up to a block from quantisation alone, plus whatever the tone
 * arg-max adds. Measured total error is well under one block in every
 * mode (+37 / -219 / -220 samples).
 *
 * TUNED, and bounded on BOTH sides, only a factor of two apart:
 *   too small (4) -- the window stops covering the ZC and acquisitions
 *     are lost;
 *   too large (16) -- NORMAL's tone field is only 3840 samples, so
 *     16*256 exceeds it, the anchor clamps to 0, and the window grows
 *     wide enough to reach past the preamble into data symbols, where a
 *     correlator will eventually find a spurious peak.
 * Both fail test_stream. Re-run `make zcab` if you move this. */

/* a block is a PREAMBLE block (kept out of the carrier finder) when one
 * comb mask holds >= NUM/DEN of its band at some shift and the mask's
 * SECOND strongest tone holds >= 1/COMB_TONE2_DEN of it (block_summary) */
#define COMB_BLOCK_NUM 1
#define COMB_BLOCK_DEN 2
#define COMB_TONE2_DEN 8

#define ZC_ANCHOR_MARGIN_BLK 8
#define ZC_WIN_MAX 71000
#define STREAM_MAX_SYM (CP_LEN + 64 * FFT_BINS)
#define RXS_MAX_INST 3

typedef struct {
    int64_t band;
    int64_t dot[2][MAX_SHIFTS];
    int exp;
} blk_sum_t;

/* STATIONARY-CARRIER EXCISION, streaming twin of rx_find_tones (reasoning
 * in ofdm.py, FullOFDMModem.IND_X). Each instance keeps a rolling history
 * of its blocks' ON bins, EXC_HIST_SAMPLES deep = one EXTREME tone
 * field (3 x 160 x 128 samples, 5.1 s) WHATEVER ITS OWN MODE, so that a
 * bin lit by a tone comb -- ours, a stranger's preamble train, or a
 * peer's EXTREME preamble seen by the NORMAL instance -- is on for at
 * most 2/3 of the history and never reaches the 85 % stationarity
 * fraction, while a carrier does. The bank is GLOBAL and filters the
 * SHARED ring, so a NORMAL instance sized for its own 0.32 s window
 * would notch the EXTREME peer's comb out from under the EXTREME
 * instance (measured: it did, 3 notches per frame on the other-mode
 * preamble arm of the sweep). A carrier's frequency comes from the
 * inter-block phase advance over the summary window, and the request
 * goes to that one bank on the push path: every consumer (tone stage,
 * ZC, demod, every instance) then reads the notched samples. The bank
 * releases a notch by its own monitor once the carrier is gone
 * (dsp.c). 5.1 s of latency at onset is the price of never notching a
 * preamble; the sweep gives the streaming receiver that lead.
 *
 * A stationary group is judged from per-bin running averages of the
 * bin/mean ratio (one division per bin per block, tau 64 blocks): the
 * averaged-ratio and comb tests of rx_internal.h need nothing else.
 * Only a candidate that passes them has its FREQUENCY measured, once,
 * by re-reading the last DET_FIND_BLOCKS blocks of the raw ring as REAL
 * samples (the positive bins of a real block's FFT are the analytic
 * signal's, no Hilbert needed) for the bin's phase advance between
 * consecutive blocks. A first version re-read the ring to judge every
 * group: during an EXTREME frame all 23 subcarriers are stationary,
 * each its own group, and that was 1472 FFTs per 43 ms block -- hours
 * under QEMU, impossible on the part. Once a notch is up the ring
 * holds notched samples, so a bin that already has a notch within a
 * bin's width only refreshes it. */
#define HIST_MAX 256
#define EXC_HIST_SAMPLES (3 * 160 * FFT_BINS)   /* EXTREME tone field */

/* Raw (NOT derotated) lag-FFT_BINS correlation per block, including the
 * products that straddle the previous block. Summing these over the tone
 * segment replaces RE-READING it: derotating by a constant per-sample
 * phase multiplies every lag-L product by the same e^{-jTL}, so the
 * coarse word comes off as one angle SUBTRACTION at commit instead of a
 * pass over 40960 samples. Verified against the old path on a real
 * EXTREME preamble across +-120 Hz: worst disagreement 316 word units =
 * 0.00088 Hz, against a 93.75 Hz coarse bin. This is what stops the raw
 * ring having to reach back to cs_abs.
 *
 * It lives in its OWN ring, not in blk_sum_t, and that is the whole
 * point: the tone detector commits about TWO tone windows after the
 * peak, so at commit the segment's blocks are already out of g_blk,
 * which only holds one window. At 16 bytes per block this ring can
 * afford to hold two (plus slack) where g_blk's ~544 bytes could not. */
#define LAG_N FFT_BINS
#define LAG_CAP_NORMAL   64      /* >= 2*15  + slack */
#define LAG_CAP_ROBUST  128      /* >= 2*30  + slack */
#define LAG_CAP_EXTREME 256      /* >= 2*120 + slack */
#define LAG_TOTAL (LAG_CAP_NORMAL + LAG_CAP_ROBUST + LAG_CAP_EXTREME)

typedef struct {
    int64_t re, im;      /* lag N   = FFT_BINS   -- the fine estimate */
    int64_t re2, im2;    /* lag N/2 = FFT_BINS/2 -- resolves its wrap */
} lag_sum_t;
#define LAG_N2 (FFT_BINS / 2)

static int64_t div_round_signed(int64_t a, int64_t b)
{
    return a >= 0 ? (a + b / 2) / b : -((-a + b / 2) / b);
}

/* tone-peak tracker: the argmax over one contiguous above-threshold
 * region of window offsets, plus the decline count that ends it. One
 * for the search, one for the challenger that runs during a decode. */
typedef struct {
    int crossed, decline;
    int64_t best_metric;
    int64_t best_energy;  /* tone-bin energy at the argmax, log2 Q4 */
    int64_t best_off_blk, min_blk; /* min_blk: earliest window START */
    int best_shift;
    int64_t best_eval_blk; /* when the argmax was last improved */
} peak_t;

struct rxs_state {
    int inst;
    rxd_t demod;
    link_mode_t mode;
    int B, T, max_shift, thr_q10, n_mask_bins;
    int64_t word_per_bin;
    const uint8_t *mask0, *mask1;
    int tone0, tone1, total_blocks;
    int zc_win, zc_anchor;

    int64_t abs_n; /* samples consumed so far */

    /* state machine */
    enum { S_SEARCH, S_ZC_WAIT, S_HEADER, S_DATA } st;
    int active;               /* 0 = consume samples, skip the work */
    peak_t pk;                /* the search */
    peak_t ch;                /* the challenger, live during a decode */
    int64_t locked_metric;    /* what the frame in progress committed on */
    int64_t locked_energy;    /* its tone-bin energy, log2 Q4 */
    /* rolling carrier finder (see HIST_MAX): per block one bit per bin
     * ("on" = above 1.5x the in-band mean), a ring hist_len blocks deep,
     * and the per-bin count of set bits in the ring */
    uint8_t ind[EXC_HIST_SAMPLES / 16];   /* hist_len blocks x B/16 bytes = 3840 */
    uint8_t hits[512 / 2];
    uint16_t ravg[512 / 2];   /* per-bin EWMA of pow/mean, Q8, tau 64 blocks */
    int32_t lshape[512 / 2];  /* RXS_WHITEN: log2(pow) - log2(mean), Q16 */
    uint32_t nshape_n;        /* updates so far (saturating) */
    int band_lo, band_hi;     /* the tone metric's reference band */
    int64_t cfac;             /* reach-band contrast scale, Q10 */
    int wh_on;                /* coloured-noise mode engaged */
    int wh_settle;            /* blocks until a window is all one mode */
    int32_t wh_mad;           /* last colour (band tilt), Q16 octaves */
    int64_t prev_metric;      /* the last SEARCH window's tone metric */
    uint32_t notch_adds_seen; /* g_notch_adds when the learning restarted */
    int32_t lvl;              /* background log2(block mean), Q16 */
    uint32_t lvl_n;           /* 0 = no level yet */
    uint32_t lvl_out;         /* consecutive blocks away from it */
    int hist_len, hist_fill, hist_pos;
    int64_t preempts;         /* decodes abandoned for a stronger peak */
    /* RECEIVE GATE (rxs_set_gate): the caller's carrier flag, tracked
     * per sample as one run with a hang-over (GATE_HANG) */
    int gate;                 /* 0 off, 1 on, 2 strict (no strong pass) */
    int car_on;               /* the flag for the samples being pushed */
    int64_t car_since;        /* first sample of the current carrier run */
    int64_t car_last;         /* last carrier sample, -1 = none yet */
    int64_t gated;            /* commits the gate refused */
    int64_t cs_abs, start_abs, cfo_word;
    int64_t cw; /* coarse tone word */
    int sym_idx, n_hdr, n_data, mu, cap, use_ldpc;
    int fec;           /* header ver - 1: tx.h TX_FEC_* */
    /* streamed bursts: data_base is the first symbol of the CURRENT
     * block, so continuing a burst is a matter of stepping it on */
    int64_t data_base;
    int blk_idx, burst_resync;
    int64_t burst_resume_abs;
    int64_t last_eval_blk;
    int blk_base, blk_mask;   /* this instance's slice of g_blk */
    int lag_base, lag_mask;   /* and of g_lag */
    int64_t ring_hwm; /* deepest raw lookback (incl. FIR history) */
    int64_t ring_miss; /* reads refused because the samples were gone */
    rxd_header_t hdr;
    int hdr_scale, data_scale;
    uint8_t hdr_bits[HEADER_BITS];
    int pkt_bits_count; /* PKT_BITS_FROM_HDR(hdr.typ, hdr.len) */
};

static struct rxs_state g_pool[RXS_MAX_INST];
/* persistent per-instance state */
/* ONE shared raw ring for all instances: every receiver is fed the same
 * audio (mode self-labeling by preamble root), so concurrent instances
 * write identical values -- idempotent. Instances fed different streams
 * must not be live concurrently (sequential reuse is fine: an instance
 * only reads samples it wrote itself). The analytic signal is
 * reconstructed on extraction (Hilbert-on-read), which costs one 63-tap
 * FIR per extracted sample and removes the per-instance analytic rings
 * entirely (2 B/sample raw vs 8 B/sample analytic per instance). */
static int16_t g_raw[RXS_RAW_RING_LEN];
/* the notch bank in front of the shared ring, and the last sample index
 * it has processed: instances push the same samples, the first to push
 * an index filters and writes it, the others skip (idempotent ring) */
static notch_bank_t g_bank;
/* notches ADDED to the bank so far: each instance's coloured-noise
 * learning restarts its fast phase when this moves (see block_summary) */
static uint32_t g_notch_adds;
static int64_t g_notch_done = -1;
static blk_sum_t g_blk[BLK_TOTAL];
static lag_sum_t g_lag[LAG_TOTAL];
static const int BLK_CAP_OF[3] = { BLK_CAP_NORMAL, BLK_CAP_ROBUST, BLK_CAP };
static const int BLK_OFF_OF[3] = { 0, BLK_CAP_NORMAL,
                                   BLK_CAP_NORMAL + BLK_CAP_ROBUST };
static const int LAG_CAP_OF[3] = { LAG_CAP_NORMAL, LAG_CAP_ROBUST,
                                   LAG_CAP_EXTREME };
static const int LAG_OFF_OF[3] = { 0, LAG_CAP_NORMAL,
                                   LAG_CAP_NORMAL + LAG_CAP_ROBUST };
static llr_t g_h64[RXS_MAX_INST][MAX_LLRS], g_d64[RXS_MAX_INST][MAX_LLRS];
static int g_hexps[RXS_MAX_INST][MAX_SYMS], g_dexps[RXS_MAX_INST][MAX_SYMS];
static rxd_wacc_t g_wacc[RXS_MAX_INST];   /* interference weighting, per block */
/* per-call scratch (never live across rxs_push calls) */
/* No segment scratch: the tone stage's residual and the ZC scan both
 * pull through zc_ring_fetch, which reads the shared raw ring directly
 * and derotates on the way out. This pair held 1.1 MB. */

/* decode phase, arena slot 0 (see rx_internal.h) */
static llr_t *const g_q64 = (llr_t *)rx_arena;
/* One symbol's samples, shared by the header and data demod states.
 *
 * Both are call-scoped -- ring_copy fills it and rxd_demod_symbol
 * consumes it within the same step, nothing survives the return -- and
 * the states are mutually exclusive: the header completes before the
 * first data symbol. Two separate copies cost 128 kB to hold the same
 * thing at different times. */
/* also from the shared arena: demod runs only after detection has
 * finished with it (see rx_internal.h) */
typedef char sym_arena_fits[4 * STREAM_MAX_SYM * sizeof(samp_t)
                            <= RX_ARENA_BYTES ? 1 : -1];
static samp_t *const g_sym_i = (samp_t *)rx_arena;
static samp_t *const g_sym_q = (samp_t *)(rx_arena + STREAM_MAX_SYM * sizeof(samp_t));

/* analytic extraction: recompute the streaming Hilbert from the raw
 * ring, bit-identical to the former write-time FIR (zero prehistory;
 * i[n] = x[n-31] pairs with the group-delayed q[n]) */
/* Is every raw sample this call will touch still in the ring?
 *
 * The ring holds only the last RXS_RAW_RING_LEN samples written, and
 * ring_copy addresses it by modulo alone -- so a request that has fallen
 * off the back does not fail, it silently returns samples from the
 * PREVIOUS wrap. Those decode to a CRC failure indistinguishable from
 * noise, which is the worst possible way for a receiver to report that
 * it could not keep up. The FIR reaches HILBERT_TAPS_N-1 samples behind
 * abs_start, so that history has to be resident too.
 *
 * This does not fire in normal operation: the deepest lookback measured
 * on a heavily-lagged receiver was 124478 of 147456. It is here so that
 * if it ever does, it is visible as a miss rather than as mystery
 * corruption. */
static void rearm(rxs_t *r, int64_t guard_abs);

static int ring_resident(const rxs_t *r, int64_t abs_start, int n)
{
    if (r->abs_n - abs_start + (HILBERT_TAPS_N - 1) > RXS_RAW_RING_LEN)
        return 0;                     /* overwritten since it was written */
    if (abs_start + n > r->abs_n)
        return 0;                     /* not written yet */
    return 1;
}

static int ring_copy(rxs_t *r, int64_t abs_start, int n,
                     samp_t *di, samp_t *dq)
{
    int k, j;
    int ok = ring_resident(r, abs_start, n);

    if (r->abs_n - abs_start + (HILBERT_TAPS_N - 1) > r->ring_hwm)
        r->ring_hwm = r->abs_n - abs_start + (HILBERT_TAPS_N - 1);
    if (!ok)
        r->ring_miss++;   /* copied anyway -- the caller decides */
    for (k = 0; k < n; k++) {
        int64_t abs = abs_start + k;
        int64_t acc = 0;
        int idx = (int)(abs % RXS_RAW_RING_LEN);
        int nt = abs + 1 < HILBERT_TAPS_N ? (int)(abs + 1)
                                          : HILBERT_TAPS_N;
        for (j = 0; j < nt; j++) {
            acc += (int64_t)HILBERT_TAPS[j] * g_raw[idx];
            if (--idx < 0)
                idx += RXS_RAW_RING_LEN;
        }
        dq[k] = (samp_t)rshift_round(acc, Q15);
        di[k] = abs >= HILBERT_DELAY
                    ? (samp_t)g_raw[(int)((abs - HILBERT_DELAY)
                                          % RXS_RAW_RING_LEN)]
                    : 0;
    }
    return ok ? 0 : -1;
}

/* ZC scan source: the samples are already in the shared raw ring, so
 * materialising a derotated int64 copy of the whole search window cost
 * 1.1 MB to hold data we had. The scan's live span is only
 * preamble_len+1 samples (see zc_src_t), so it pulls what it needs and
 * we derotate on the way out.
 *
 * The derotation phase is a pure function of the index -- phase =
 * k * cw, mod 2^32 -- which is what makes random access possible. */
typedef struct {
    rxs_t *r;
    int64_t base_abs, cw;
} zc_ring_ctx_t;

static void zc_ring_fetch(void *ctx, int k, int n, samp_t *di, samp_t *dq)
{
    zc_ring_ctx_t *z = (zc_ring_ctx_t *)ctx;
    ring_copy(z->r, z->base_abs + k, n, di, dq);
    nco_derotate(di, dq, n, z->cw, (uint32_t)((int64_t)(uint32_t)z->cw * k),
                 di, dq);
}

rxs_t *rxs_open(link_mode_t mode, int calibrate)
{
    /* keyed by MODE, not round-robin: the summary slice below is sized
     * for this mode's tone window, so the two must agree. One live
     * instance per mode, which is how the stack uses it (demoapp opens
     * exactly one receiver per link mode). */
    rxs_t *r = &g_pool[(int)mode];
    int inst = (int)mode;
    int k_lo, k_hi, k;
    static const struct {
        int B, T, max_shift, thr, nmask;
        int64_t wpb;
        const uint8_t *m0, *m1;
    } D[3] = {
        { DET_B_NORMAL, DET_T_NORMAL, DET_MAX_SHIFT_NORMAL,
          DET_NEWMAN_THR_Q10_NORMAL, DET_N_MASK_BINS_NORMAL,
          DET_WORD_PER_BIN_NORMAL, DET_MASK0_NORMAL, DET_MASK1_NORMAL },
        { DET_B_ROBUST, DET_T_ROBUST, DET_MAX_SHIFT_ROBUST,
          DET_NEWMAN_THR_Q10_ROBUST, DET_N_MASK_BINS_ROBUST,
          DET_WORD_PER_BIN_ROBUST, DET_MASK0_ROBUST, DET_MASK1_ROBUST },
        { DET_B_EXTREME, DET_T_EXTREME, DET_MAX_SHIFT_EXTREME,
          DET_NEWMAN_THR_Q10_EXTREME, DET_N_MASK_BINS_EXTREME,
          DET_WORD_PER_BIN_EXTREME, DET_MASK0_EXTREME, DET_MASK1_EXTREME },
    };
    memset(r, 0, sizeof(*r));
    r->inst = inst;
    /* RXS_WHITEN: lshape starts at 0 = flat, the unwhitened detector */
    r->notch_adds_seen = g_notch_adds;
    /* the shared raw ring is NOT cleared: another instance may be live,
     * and a fresh instance only ever reads samples it has written */
    rxd_init(&r->demod, mode);
    r->demod.calibrate = calibrate;
    r->mode = mode;
    r->B = D[mode].B;
    r->T = D[mode].T;
    r->max_shift = D[mode].max_shift;
    r->thr_q10 = D[mode].thr;
    r->n_mask_bins = D[mode].nmask;
    r->word_per_bin = D[mode].wpb;
    r->mask0 = D[mode].m0;
    r->mask1 = D[mode].m1;
    /* the comb's reach (coloured-noise mode's reference band) */
    k_lo = r->B;
    k_hi = 0;
    for (k = 0; k < r->B; k++)
        if (r->mask0[k] || r->mask1[k]) {
            if (k < k_lo)
                k_lo = k;
            k_hi = k;
        }
    r->band_lo = k_lo - r->max_shift - 2;
    r->band_hi = k_hi + r->max_shift + 2;
    if (r->band_lo < 1)
        r->band_lo = 1;
    if (r->band_hi > r->B / 2 - 1)
        r->band_hi = r->B / 2 - 1;
    {   /* Keep the WHITE-NOISE baseline the thresholds were tuned on. The
         * contrast divides by the WHOLE band's bin count, comb included,
         * so in white noise it reads n_band / (n_band - n_mask): 1.10
         * over the full NORMAL band (127 / 115) but 1.31 over the reach
         * band (51 / 39) -- and that alone took NORMAL from 0 to 97 tone
         * commits in 90 s of white noise. So the reach-band contrast is
         * the per-bin ratio times the FULL band's baseline. */
        int64_t full = r->B / 2 - 1;
        int64_t n_ref = (int64_t)(r->band_hi - r->band_lo + 1)
                        - r->n_mask_bins;
        r->cfac = (n_ref * full * 1024)
                  / ((full - r->n_mask_bins) * r->n_mask_bins);
    }
    r->tone0 = 2 * r->T * FFT_BINS / r->B;
    r->tone1 = r->T * FFT_BINS / r->B;
    r->total_blocks = r->tone0 + r->tone1;
    r->blk_base = BLK_OFF_OF[(int)mode];
    r->blk_mask = BLK_CAP_OF[(int)mode] - 1;
    r->lag_base = LAG_OFF_OF[(int)mode];
    r->lag_mask = LAG_CAP_OF[(int)mode] - 1;
    if (r->total_blocks > BLK_CAP_OF[(int)mode])
        return 0;   /* window does not fit its slice -- caps are wrong */
    /* The ZC sits at the END of the tone field, and cs_abs is accurate to
     * a few hundred samples (measured +37 / -219 / -220 for the three
     * modes). Scanning from cs_abs across the whole tone field therefore
     * searched ~60000 offsets to find something within a block or two of
     * a known place -- and, worse, anchored the read at cs_abs, which is
     * two tone fields behind the write head by the time the detector
     * commits. Anchor at the tone field's end instead, with a margin of
     * four blocks either way. */
#ifdef ZC_ANCHOR_LEGACY
    /* pre-anchoring behaviour, kept buildable so the two can be A/B'd on
     * identical waveforms -- see bench/zc_anchor_ab.c */
    r->zc_anchor = 0;
    r->zc_win = 3 * r->T * FFT_BINS + r->demod.symbol_len + 4 * FFT_BINS
                + r->B;
#else
    r->zc_anchor = 3 * r->T * FFT_BINS - ZC_ANCHOR_MARGIN_BLK * r->B;
    if (r->zc_anchor < 0)
        r->zc_anchor = 0;
    r->zc_win = r->demod.symbol_len + 2 * ZC_ANCHOR_MARGIN_BLK * r->B;
#endif
    r->hist_len = EXC_HIST_SAMPLES / r->B;   /* 240 / 120 / 120 blocks */
    if (r->hist_len > HIST_MAX)
        r->hist_len = HIST_MAX;
    /* one bank for the shared ring; a fresh instance starts a fresh
     * stream (every live instance is opened before the first push) */
    notch_bank_clear(&g_bank);
    g_notch_done = -1;
    r->st = S_SEARCH;
    r->active = 1;
    r->pk.best_metric = -1;
    r->ch.best_metric = -1;
    r->locked_metric = -1;
    r->last_eval_blk = -1;
    r->car_on = 1;            /* no caller flag: every sample is carrier */
    r->car_last = -1;
    r->ring_hwm = 0;
    r->ring_miss = 0;
    return r;
}

int64_t rxs_ring_hwm(const rxs_t *r)
{
    return r->ring_hwm;
}

int64_t rxs_ring_miss(const rxs_t *r)
{
    return r->ring_miss;
}

int64_t rxs_preempts(const rxs_t *r)
{
    return r->preempts;
}

void rxs_set_gate(rxs_t *r, int on)
{
    if (r)
        r->gate = on < 0 ? 0 : on > 2 ? 2 : on;
}

void rxs_carrier(rxs_t *r, int present)
{
    if (r)
        r->car_on = !!present;
}

int64_t rxs_gated(const rxs_t *r)
{
    return r ? r->gated : 0;
}

int rxs_coloured(const rxs_t *r, int32_t *tilt_q16)
{
    if (tilt_q16)
        *tilt_q16 = r->wh_mad;
    return r->wh_on;
}

int rxs_notches(void)
{
    return notch_bank_active(&g_bank);
}

#ifdef STREAM_DEBUG
#include <stdio.h>
void rxs_dump_bank(void)
{
    int i;
    for (i = 0; i < NOTCH_MAX; i++)
        fprintf(stderr, "bank slot %d: active %d word %u idle %d\n", i,
                g_bank.active[i], (unsigned)g_bank.word[i], g_bank.idle[i]);
}
#endif

#ifdef STREAM_DEBUG
#include <stdio.h>
#define SDBG(...) fprintf(stderr, __VA_ARGS__)
#else
#define SDBG(...)
#endif

/* rolling stationary-carrier finder (see HIST_MAX): fold this block's ON
 * bits into the history and, for any bin ON in 85 % of the last
 * hist_len blocks, judge the group from the raw ring and request a
 * notch */
static void carrier_track(rxs_t *r, int64_t blk_idx, const uint8_t *bits)
{
    int H = r->hist_len, half = r->B / 2, S = r->B / FFT_BINS, k, byte;
    int nbytes = half / 8;
    uint8_t *slot = r->ind + r->hist_pos * nbytes;
    if (r->hist_fill == H) {   /* drop the oldest block */
        const uint8_t *old = slot;
        for (k = 1; k < half; k++)
            if (old[k >> 3] & (1u << (k & 7)))
                r->hits[k]--;
    } else {
        r->hist_fill++;
    }
    for (byte = 0; byte < nbytes; byte++)
        slot[byte] = bits[byte];
    for (k = 1; k < half; k++)
        if (bits[k >> 3] & (1u << (k & 7)))
            r->hits[k]++;
    r->hist_pos = (r->hist_pos + 1) % H;
    if (r->hist_fill < H)
        return;
    for (k = 1; k < half; k++) {
        int j, q, best, comb = 0;
        int64_t sr = 0, si = 0, pr = 0, pi = 0, ang, mag, b, first;
        int K = r->hist_len < DET_FIND_BLOCKS ? r->hist_len : DET_FIND_BLOCKS;
        if (r->hits[k] * DET_STAT_DEN < DET_STAT_NUM * H)
            continue;
        j = k;
        while (j + 1 < half && r->hits[j + 1] * DET_STAT_DEN >= DET_STAT_NUM * H)
            j++;
        /* the strongest bin of the group, by running average */
        best = k;
        for (q = k; q <= j; q++)
            if (r->ravg[q] > r->ravg[best])
                best = q;
        if (r->ravg[best] < DET_AVG_Q8) {
            k = j;
            continue;
        }
        /* a modulated comb is not a carrier (rx_internal.h) */
        for (q = best - S; q <= best + S; q += 2 * S)
            if (q >= 1 && q < half && r->hits[q] * 2 >= H
                && (int64_t)r->ravg[q] * DET_COMB_RATIO >= r->ravg[best])
                comb = 1;
        if (comb) {
            k = j;
            continue;
        }
        /* a notch already within a bin's width of it: refresh, no
         * re-estimate (the ring is notched there by now) */
        if (notch_bank_near(&g_bank, (uint32_t)(((int64_t)best << 32) / r->B),
                            (uint32_t)(((int64_t)1 << 32) / r->B))) {
            k = j;
            continue;
        }
        /* its frequency: the bin's phase advance over the last K blocks
         * of the raw ring, real input */
        first = blk_idx - K + 1;
        if (first < 0)
            first = 0;
        for (b = first; b <= blk_idx; b++) {
            int64_t re[512], im[512];
            int t, exp;
            for (t = 0; t < r->B; t++) {
                re[t] = g_raw[(int)((b * r->B + t) % RXS_RAW_RING_LEN)];
                im[t] = 0;
            }
            fft_bfp(re, im, r->B, 13, &exp);
            if (b > first) {
                sr += pr * re[best] + pi * im[best];
                si += pr * im[best] - pi * re[best];
            }
            pr = re[best];
            pi = im[best];
        }
        if (sr != 0 || si != 0) {
            uint32_t word;
            cordic_atan2(si, sr, &ang, &mag);
            word = (uint32_t)((((int64_t)best << 32) + ang + r->B / 2)
                              / r->B);
            SDBG("carrier: bin %d word %u -> notch\n", best, word);
            if (notch_bank_request(&g_bank, word) == 2) {
                g_notch_adds++;
                /* A carrier just got its notch: whatever tone region
                 * the search has been tracking was built on the raw
                 * carrier, not on a preamble. Measured at EXTREME:
                 * the carrier sat in a mask bin of one CFO shift for
                 * the 5.1 s before the notch engaged, its region's
                 * stability commit fired 123 blocks later -- as the
                 * frame arrived -- and the ZC and header attempts on
                 * that anchor held the receiver through the frame's
                 * tone field, which at 10 dB below the carrier could
                 * not preempt them. Only windows starting after this
                 * block count from here (NORMAL never noticed: its
                 * window is 15 blocks, the false attempt is over long
                 * before a frame can arrive). */
                if (r->pk.best_metric < (int64_t)r->thr_q10 * r->thr_q10
                                            * WEAK_COMMIT_X) {
                    /* ...but only a WEAK region: a carrier's is (7x the
                     * threshold on the traced failure), a genuine peak's
                     * is above the 64x strong-commit bar even at the
                     * knee. A borderline carrier engages its notch at a
                     * random moment, mid-frame included, and dropping a
                     * strong region then cost 68 % of the frames at ISR
                     * -3 dB at EXTREME. */
                    r->pk.crossed = 0;
                    r->pk.decline = 0;
                    r->pk.best_metric = -1;
                    r->pk.min_blk = blk_idx + 1;
                }
                r->ch.crossed = 0;
                r->ch.decline = 0;
                r->ch.best_metric = -1;
            }
        }
        k = j;
    }
}

/* per-block summary: BFP spectrum -> band power + mask dots per shift */
static void block_summary(rxs_t *r, int64_t blk_idx)
{
    int64_t re[512], im[512], pow_[512];
    int64_t comb_dot = 0, tone2 = 0;
    uint8_t cbits[512 / 16];
    uint16_t crq[512 / 2];
    blk_sum_t *bs = &g_blk[r->blk_base + (int)(blk_idx & r->blk_mask)];
    int B = r->B, k, sh, exp, best_m = 0, best_sh = 0;

    /* Status ignored on purpose. The detection stages validate
     * themselves -- a stale read fails the ZC correlation threshold or
     * the header CRC and costs one acquisition attempt. Refusing them
     * instead was measured to throw away GOOD acquisitions: with a ring
     * deliberately undersized to 8192, aborting here took a receiver
     * that decoded 16 of 16 blocks down to 0. */
    {   /* the ring yields samp_t; the FFT works in int64 */
        samp_t sre[512 + LAG_N], sim[512 + LAG_N];   /* DET_B max + lag */
        int t;
        int64_t base = blk_idx * B - LAG_N;
        int hist = LAG_N;

        if (base < 0) {           /* first block: no history to correlate */
            base = 0;
            hist = 0;
        }
        ring_copy(r, base, B + hist, sre, sim);
        for (t = 0; t < B; t++) {
            re[t] = sre[hist + t];
            im[t] = sim[hist + t];
        }
        {   /* Raw correlations at BOTH lags, same term order as
             * lag_words_src(). Two lags for the reason rx_detect.c gives
             * and CLAUDE.md insists on: the lag-N phase wraps at
             * +-fs/2N = +-46.9 Hz, exactly one coarse bin, and the
             * coarse mask-shift search is a near-tie between adjacent
             * bins -- so a one-bin miss makes lag-N wrap and land
             * 93.75 Hz out, which kills the frame. Lag N/2 is
             * unambiguous over +-fs/N and picks the right cycle.
             *
             * The streaming receiver never had the second lag: its
             * commit used lag-N alone, and the frame-at-once path's
             * unwrap was never carried across. Found on the analog test
             * stand, then reproduced digitally: a NORMAL frame whose
             * tone field starts exactly on a block boundary (lead 0 or
             * 512) failed at -94.07 Hz in every modulation, while lead
             * 700 decoded -- on every receiver back to before the
             * acquisition changes. */
            lag_sum_t *ls = &g_lag[r->lag_base
                                   + (int)(blk_idx & r->lag_mask)];
            ls->re = 0;  ls->im = 0;
            ls->re2 = 0; ls->im2 = 0;
            for (t = (hist ? 0 : LAG_N); t < B; t++) {
                int a = hist + t - LAG_N, b = hist + t;
                ls->re += (int64_t)sre[a] * sre[b] + (int64_t)sim[a] * sim[b];
                ls->im += (int64_t)sre[a] * sim[b] - (int64_t)sim[a] * sre[b];
            }
            for (t = (hist ? 0 : LAG_N2); t < B; t++) {
                int a = hist + t - LAG_N2, b = hist + t;
                ls->re2 += (int64_t)sre[a] * sre[b] + (int64_t)sim[a] * sim[b];
                ls->im2 += (int64_t)sre[a] * sim[b] - (int64_t)sim[a] * sre[b];
            }
        }
    }
    fft_bfp(re, im, B, 13, &exp);
    bs->exp = exp;
    bs->band = 0;
    for (k = 0; k < B; k++)
        pow_[k] = re[k] * re[k] + im[k] * im[k];
    for (k = 1; k < B / 2; k++)
        bs->band += pow_[k];
    {   /* carrier finder: which bins are above 1.5x the in-band mean,
         * and each bin's ratio to the mean -- folded into its history
         * and running average at the END of this function, once the
         * block is known not to be a preamble's (see there) */
        uint8_t *bits = cbits;
        int64_t mean = bs->band / (B / 2 - 1);
#if RXS_WHITEN
        /* The noise shape learns from SEARCH blocks only (see the
         * RXS_WHITEN comment), from raw powers, in the LOG domain:
         * log2(pow_k) - log2(block mean). The first version averaged
         * the RATIO pow_k / mean, and that is biased exactly where it
         * matters -- on hiss, bins 6..11 carry ~60 % of the band, so
         * they ARE most of the mean they are divided by, and their
         * ratio is compressed: measured 2.4 dB under-read at bin 7,
         * which over-weighted the comb's lowest teeth at shift -8 and
         * left NORMAL at 33 false commits a minute. A log difference
         * subtracts the SAME per-block number from every bin, so the
         * between-bin shape is unbiased (log of an exponential is a
         * constant offset), and it stays level-invariant: a loud
         * preamble cannot dominate it as an average of powers would. */
        /* Only NOISE teaches it. Three gates, each for a measured case:
         * not while decoding; not while the last tone window was STRONG
         * (>= WEAK_COMMIT_X thr^2, where real preambles score 1e4-1e6x:
         * a preamble being detected must not teach the detector to
         * discount it -- and not the plain threshold, which unwhitened
         * hiss crosses ~1x a second at ~20x, so that gate kept the mode
         * from ever learning the hiss it exists for); and not from a
         * block with a bin 60
         * dB under its mean -- real noise practically never has one
         * (P ~ 1e-6 per bin), a tone field over digital silence always
         * does: the C suites' noiseless synthetic streams otherwise
         * learned their own preamble combs as "noise" (3-5 octaves of
         * colour), engaged, and the broadcast soak lost a group. And
         * not from a block with a bin 18 dB over the mean of the OTHER
         * reach-band bins (not the block mean: a dominant carrier IS
         * most of that, which caps its ratio at the bin count): a CW
         * carrier
         * 30-40 dB up leaks across many bins through the rectangular
         * window, the fast phase learned that skirt as a 1-2 octave
         * tilt in the seconds before the notch bank caught the carrier,
         * the mode engaged, and frames were whitened by a shape the
         * notch had already removed (interference sweep, tone row:
         * 16.7 % PER at ISR +10 dB, never 10 % before). Noise peaks at
         * ~5x the rest, FM hiss at ~8x; a strong preamble's teeth go
         * over, which is one more reason they teach nothing.
         * Each step is also clipped to +-2 octaves, so a strong signal
         * on a quiet channel moves the shape slowly however loud. */
        /* A notch ADDED means the input changed under the learning: the
         * carrier's leakage skirt, learned in the seconds before the
         * bank caught it, reads as a 1-2 octave tilt (measured: 7 of 55
         * ISR +10 dB carrier recordings engaged at the first decision
         * and 4 lost the frame). Restart the fast phase on the notched
         * input; the mode holds its state until the next decision. */
        if (r->notch_adds_seen != g_notch_adds) {
            r->notch_adds_seen = g_notch_adds;
            r->nshape_n = 0;
        }
        /* ... and only at the BACKGROUND LEVEL. An FM receiver's carrier
         * QUIETS its hiss: for the whole of a peer's frame (an EXTREME
         * one is up to 45 s, and a NORMAL receiver hears it as search
         * blocks) the input is the frame 9 dB under the hiss, or near
         * silence during the PTT lead. Those blocks passed every other
         * gate, so a NORMAL receiver learned an EXTREME frame's carrier
         * pattern as its noise, kept its tilt, and fired on the hiss
         * after it: measured on the stand (A, 16 failed headers in a
         * minute where a fresh receiver on the same audio made none)
         * and reproduced on the host (30-44 commits per 30 s of hiss
         * after each quieted frame, the mode released at tilt 0.34). The
         * level is a log2 tracker of the block mean, learned from the
         * blocks inside its own +-3 dB window; a new level held for
         * WHITEN_REBASE_S (a squelch opened or closed) becomes the
         * background and restarts the fast phase. */
        if (mean > 0) {
            /* the TRUE level: the block-floating-point mantissas are
             * renormalised per block (true = mantissa >> 2*exp), so the
             * mantissa mean alone is nearly level-invariant -- the first
             * version of this gate saw a frame 9 dB under the hiss as
             * the same level and let it teach */
            int32_t L = (rxd_log2_q4(mean) - 32 * exp) * 4096; /* Q16 */
            if (r->lvl_n == 0) {
                r->lvl = L;
                r->lvl_n = 1;
            }
            if (L > r->lvl - WHITEN_LVL_WIN_Q16
                && L < r->lvl + WHITEN_LVL_WIN_Q16) {
                r->lvl += (L - r->lvl) / 64;
                r->lvl_out = 0;
            } else if (++r->lvl_out
                       > (uint32_t)(WHITEN_REBASE_S * 12000 / r->B)) {
                r->lvl = L;
                r->lvl_out = 0;
                r->nshape_n = 0;
            }
        }
        if (r->st == S_SEARCH && mean > 0 && r->lvl_out == 0
            && r->prev_metric < (int64_t)r->thr_q10 * r->thr_q10
                                    * WEAK_COMMIT_X) {
            int hole = 0;
            int64_t rsum = 0, rmax = 0;
            for (k = r->band_lo; k <= r->band_hi; k++) {
                rsum += pow_[k];
                if (pow_[k] > rmax)
                    rmax = pow_[k];
                if ((pow_[k] << WHITEN_HOLE_LOG2) < mean)
                    hole = 1;
            }
            if (rmax > (((rsum - rmax) << WHITEN_PEAK_LOG2)
                        / (r->band_hi - r->band_lo)))
                hole = 1;
            if (!hole) {
                int lg = r->nshape_n < WHITEN_FAST_N ? WHITEN_FAST_LOG2
                                                     : WHITEN_TAU_LOG2;
                int lm = rxd_log2_q4(mean);
                for (k = r->band_lo; k <= r->band_hi; k++) {
                    /* Q16: at tau 1024 a Q12 shape had a 0.25-octave
                     * dead zone per update */
                    int32_t d = (int32_t)(rxd_log2_q4(pow_[k] + 1) - lm)
                                * 4096;  /* Q4 -> Q16; may be negative */
                    if (d > r->lshape[k] + WHITEN_STEP_Q16)
                        d = r->lshape[k] + WHITEN_STEP_Q16;
                    if (d < r->lshape[k] - WHITEN_STEP_Q16)
                        d = r->lshape[k] - WHITEN_STEP_Q16;
                    r->lshape[k] += (d - r->lshape[k]) / (1 << lg);
                }
                if (r->nshape_n < 0xFFFFFFFFu)
                    r->nshape_n++;
            }
        }
#endif
        memset(cbits, 0, sizeof cbits);
        for (k = 1; k < B / 2; k++) {
            int64_t rq = mean > 0 ? (pow_[k] << 8) / mean : 0;
            if (rq > 65535)
                rq = 65535;
            if (pow_[k] * DET_IND_DEN > DET_IND_NUM * mean)
                bits[k >> 3] |= (uint8_t)(1u << (k & 7));
            crq[k] = (uint16_t)rq;
        }
    }
#if RXS_WHITEN
    /* coloured-noise mode: decide, then whiten the reach band by
     * 2^(c - lshape[k]), c the band's mean log shape (any constant
     * cancels in the contrast; this one keeps the weights near 1 for the
     * regularizer and the int64 headroom), clamped to +-6 octaves */
    {
        static const int32_t EXP2_Q14[17] = {
            16384, 17112, 17873, 18667, 19497, 20363, 21269, 22214, 23170,
            24200, 25276, 26400, 27574, 28799, 30080, 31417, 32768 };
        int64_t acc = 0;
        int32_t c;
        int nb = r->band_hi - r->band_lo + 1, on = r->wh_on;
        for (k = r->band_lo; k <= r->band_hi; k++)
            acc += r->lshape[k];
        c = (int32_t)(acc / nb);
        /* The COLOUR measure is the band's TILT: the median log shape
         * of its lowest third minus that of its highest. FM hiss is a
         * broad slope (~4-5 octaves between the thirds); what must NOT
         * engage this mode is narrow -- a CW carrier's bin (the notch
         * bank's job), a notch's hole, the learned trace of a preamble
         * comb (3 bins in 8) -- and a median ignores all of those. The
         * first measure, the mean |deviation|, counted one carrier bin
         * enough to engage under a CW interferer, and the interference
         * sweep's tone row went from never reaching 10 % PER to 20 %
         * at ISR +10 dB. */
        if (blk_idx % WHITEN_DECIDE_EVERY == 0) {
            int32_t v[512 / 2 / 3 + 1] = { 0 }, med[2];
            int third = nb / 3, part, a, b;
            for (part = 0; part < 2; part++) {
                int k0 = part ? r->band_hi - third + 1 : r->band_lo;
                for (a = 0; a < third; a++) {      /* insertion sort */
                    int32_t x = r->lshape[k0 + a];
                    for (b = a; b > 0 && v[b - 1] > x; b--)
                        v[b] = v[b - 1];
                    v[b] = x;
                }
                med[part] = v[third / 2];
            }
            r->wh_mad = med[0] - med[1];
            if (RXS_WHITEN == 2)
                on = 1;
            else if (r->nshape_n >= WHITEN_FAST_N)   /* else: hold */
                on = (r->wh_mad > 0 ? r->wh_mad : -r->wh_mad)
                     > (r->wh_on ? WHITEN_OFF_Q16 : WHITEN_ON_Q16);
        }
        if (on != r->wh_on) {
            SDBG("whiten: %s at blk %lld, colour %.2f octave\n",
                 on ? "ENGAGED" : "released", (long long)blk_idx,
                 r->wh_mad / 65536.0);
            r->wh_on = on;
            r->wh_settle = r->total_blocks;
        }
        for (k = r->band_lo; r->wh_on && k <= r->band_hi; k++) {
            int32_t e = (c - r->lshape[k]) / 16, f, n, m, i;  /* Q12 */
            if (e > WHITEN_CLAMP_Q12)
                e = WHITEN_CLAMP_Q12;
            if (e < -WHITEN_CLAMP_Q12)
                e = -WHITEN_CLAMP_Q12;
            n = e >> 12;                 /* floor: arithmetic shift */
            f = e - n * 4096;            /* n may be negative */
            i = f >> 8;
            m = EXP2_Q14[i] + (((EXP2_Q14[i + 1] - EXP2_Q14[i])
                                * (f & 255)) >> 8);   /* 2^frac, Q14 */
            pow_[k] = n >= 0 ? ((pow_[k] * m) << n) >> 14
                             : (pow_[k] * m) >> (14 - n);
        }
        if (r->wh_on) {   /* the reference becomes the reach band */
            bs->band = 0;
            for (k = r->band_lo; k <= r->band_hi; k++)
                bs->band += pow_[k];
        }
        if (r->wh_settle > 0)
            r->wh_settle--;
    }
#endif
    for (sh = -r->max_shift; sh <= r->max_shift; sh++) {
        int64_t s0 = 0, s1 = 0;
        for (k = 0; k < B; k++) {
            int src = (k - sh) & (B - 1);
            if (r->mask0[src])
                s0 += pow_[k];
            if (r->mask1[src])
                s1 += pow_[k];
        }
        bs->dot[0][sh + r->max_shift] = s0;
        bs->dot[1][sh + r->max_shift] = s1;
        if (s0 > comb_dot) {
            comb_dot = s0;
            best_m = 0;
            best_sh = sh;
        }
        if (s1 > comb_dot) {
            comb_dot = s1;
            best_m = 1;
            best_sh = sh;
        }
    }
    {   /* the comb's TONES at that shift: each is a run of adjacent mask
         * bins (the comb sits in the system band, far below B/2, so every
         * run ends inside the loop); keep the second strongest (see the
         * guard below) */
        const uint8_t *mk = best_m ? r->mask1 : r->mask0;
        int64_t t = 0, t1 = 0;
        for (k = 1; k < B / 2; k++) {
            if (mk[k]) {
                t += pow_[(k + best_sh) & (B - 1)];
                continue;
            }
            if (t > t1) {
                tone2 = t1;
                t1 = t;
            } else if (t > tone2) {
                tone2 = t;
            }
            t = 0;
        }
    }
    /* A PREAMBLE BLOCK TEACHES THE CARRIER FINDER NOTHING. A tone field
     * puts most of the block into one comb mask at some shift, spread
     * over its four tones; a CW carrier puts it into ONE tone -- a tone
     * is three bins wide and the shift search can always centre one on a
     * carrier, split between two bins or not -- so the second test keeps
     * a real carrier's blocks in (else a carrier inside the comb's reach,
     * which every carrier there is at SOME shift, would never be
     * notched). The finder's guard against notching our own comb was
     * that a comb bin is ON only 2/3 of a tone field, short of the 85 %
     * bar -- but anything that keeps the bin ON just before the preamble
     * crosses it with the tone field:
     *  - board A's idle noise humped at 1-2.5 kHz (2x the band mean): the
     *    finder notched 1875 and 2250 Hz, comb-A tones, 35 times in 60
     *    EXTREME frames, the notch reset the still-weak search region mid
     *    tone field, and 27 of the 60 were lost at +16 dB (header CRC,
     *    commit seconds late); 60/60 with these blocks kept out;
     *  - the PEER'S PREVIOUS FRAME: a station keys a queued message
     *    0.15 s after its own ack, and the ack's data kept comb bin 48 ON
     *    110 of the 120 history blocks; through the preamble its
     *    neighbours' averages decayed below 1/8 of its own, the
     *    modulated-comb exemption lapsed 2 s in, and 1125-2250 Hz were
     *    notched -- the frame lost, delivered by the retransmission.
     * The second case is why the tone test is a COUNT and not "no bin
     * holds 1/3 of the band", which it was: over the two FM radios the
     * tones arrive tilted (0.36/0.29/0.20/0.15 of the comb, stand,
     * 2026-12-02), the strongest held 0.35 of the band, and every
     * preamble block was counted again. "No bin holds 1/2" would have
     * passed the radio but drops a strong carrier that falls between two
     * bins (~0.4 of it in each) from the finder for good. The second
     * strongest tone is >= 0.27 of the comb on the stand and needs a
     * ~8 dB-per-tone tilt to fall under 1/8, while a carrier's second
     * tone holds the noise of three bins. The mask energies are the
     * detector's own, computed just above (the reference band is the
     * reach band in coloured-noise mode, like the dots). */
    if (!(comb_dot * COMB_BLOCK_DEN >= COMB_BLOCK_NUM * bs->band
          && tone2 * COMB_TONE2_DEN >= comb_dot)) {
        for (k = 1; k < B / 2; k++)
            r->ravg[k] = (uint16_t)(r->ravg[k]
                                    + (((int64_t)crq[k] - r->ravg[k]) >> 6));
        carrier_track(r, blk_idx, cbits);
    }
}

/* running tone contrast for the window ending at blk_idx (windowed
 * exponent alignment + windowed median floor -- the causal divergence) */
static void eval_tone_window(rxs_t *r, int64_t blk_idx, int64_t *metric_out,
                             int *shift_out, int64_t *energy_out)
{
    int64_t band_al[BLK_CAP];
    int64_t off0 = blk_idx - r->total_blocks + 1;
    int e_min = 1 << 30, sh, b;
    int64_t floor_v = 0, best = -1, best_sig = 0;
    int best_sh = 0;
    int n_band_bins = r->B / 2 - 1;

    if (r->wh_settle > 0) {   /* the window still mixes the two modes */
        *metric_out = -1;
        *shift_out = 0;
        *energy_out = 0;
        return;
    }

    for (b = 0; b < r->total_blocks; b++) {
        int e = g_blk[r->blk_base + (int)((off0 + b) & r->blk_mask)].exp;
        if (e < e_min)
            e_min = e;
    }
    for (b = 0; b < r->total_blocks; b++) {
        blk_sum_t *bs = &g_blk[r->blk_base + (int)((off0 + b) & r->blk_mask)];
        int s2 = 2 * (bs->exp - e_min);
        if (s2 > 62)
            s2 = 62;
        band_al[b] = bs->band >> s2;
        /* causal floor: the frame-at-once model regularizes with 1% of the
         * whole capture's MEDIAN block power, which is acausal (it counts
         * the frame's loud data blocks). The causal analogue with the same
         * intent is 1% of the window's MAXIMUM block power: tone-bearing
         * windows self-regularize, so partial-overlap windows on a quiet
         * channel cannot saturate the contrast and out-score the true
         * alignment (measured failure without this). */
        if (band_al[b] > floor_v)
            floor_v = band_al[b];
    }

    for (sh = 0; sh < 2 * r->max_shift + 1; sh++) {
        int64_t sig0 = 0, sig1 = 0, band0 = 0, band1 = 0;
        int64_t rest0, rest1, c0, c1, metric;
        for (b = 0; b < r->tone0; b++) {
            blk_sum_t *bs = &g_blk[r->blk_base + (int)((off0 + b) & r->blk_mask)];
            int s2 = 2 * (bs->exp - e_min);
            if (s2 > 62)
                s2 = 62;
            sig0 += bs->dot[0][sh] >> s2;
            band0 += band_al[b];
        }
        for (b = r->tone0; b < r->total_blocks; b++) {
            blk_sum_t *bs = &g_blk[r->blk_base + (int)((off0 + b) & r->blk_mask)];
            int s2 = 2 * (bs->exp - e_min);
            if (s2 > 62)
                s2 = 62;
            sig1 += bs->dot[1][sh] >> s2;
            band1 += band_al[b];
        }
        rest0 = band0 - sig0;
        rest1 = band1 - sig1;
        if (rest0 < 1)
            rest0 = 1;
        if (rest1 < 1)
            rest1 = 1;
        rest0 += (floor_v * r->tone0) / 100;
        rest1 += (floor_v * r->tone1) / 100;
        if (r->wh_on) {
            c0 = (sig0 * r->cfac) / rest0;
            c1 = (sig1 * r->cfac) / rest1;
        } else {
            c0 = (sig0 * n_band_bins * 1024) / (rest0 * r->n_mask_bins);
            c1 = (sig1 * n_band_bins * 1024) / (rest1 * r->n_mask_bins);
        }
        metric = c0 * c1;
        if (metric > best) {
            best = metric;
            best_sh = sh - r->max_shift;
            best_sig = sig0 + sig1;
        }
    }
    *metric_out = best;
    *shift_out = best_sh;
    /* absolute tone-bin energy: the window's mantissas are aligned to
     * e_min, and a BFP exponent counts headroom LEFT-shifts, so the true
     * energy is the aligned sum >> 2*e_min (fft_bfp, rx_demod.c) */
    *energy_out = (best_sig > 0 ? rxd_log2_q4(best_sig) : 0)
                  - (int64_t)32 * e_min;
}


/* RECEIVE GATE. With the gate on (rxs_set_gate), a tone peak may start
 * a frame only if the caller's carrier flag (rxs_carrier) was up when
 * that peak's tone field began and is still up: an IDLE receiver
 * commits nothing, so noise cannot hold it in a ZC wait, a header or a
 * data block. Why: an FM radio with its squelch open hands the board
 * loud hiss, and on the radio stand the receivers committed on it every
 * ~3 s even with the coloured-noise mode (57 failed attempts on board A
 * in 150 s), each one a stretch of deafness and, at EXTREME, a data
 * block of tens of seconds. The detector keeps evaluating while idle --
 * its noise learning, notches and history stay current -- and a frame
 * loses nothing: its commit comes at the END of the tone field, long
 * after the carrier rose. GATE_LATE is how far into the tone field the
 * flag may rise (the noise squelch's 85-ms average reaches -8 dB ~170
 * ms after a carrier with no PTT lead); GATE_HANG bridges a flag that
 * flickers inside one transmission. Only the search and the challenger
 * are gated -- a decode in progress and a burst walk are not. */
#define GATE_LATE 3600   /* 0.3 s */
#define GATE_HANG 6000   /* 0.5 s */
/* ...and a preamble this far over the threshold starts a frame with or
 * without the flag: carrier sense can be wrong (a radio whose hiss it
 * misjudges), and a gate that trusted it alone would make the board
 * deaf. Measured on the stand's recordings, all six: commits on noise
 * (hiss, a squelched radio's idle) scored 1..105 x thr^2, every decoded
 * frame 944 x or more (NORMAL >= 1953); 512 sits between with ~5x on
 * the noise side. */
#define GATE_STRONG_X 512
static int gate_pass(rxs_t *r, const peak_t *p)
{
    int64_t tone = p->best_off_blk * r->B;
    if (!r->gate
        || (r->gate == 1 && p->best_metric
                                >= (int64_t)r->thr_q10 * r->thr_q10
                                       * GATE_STRONG_X))
        return 1;
    if (r->car_last >= 0 && r->abs_n - 1 - r->car_last <= GATE_HANG
        && r->car_since <= tone + GATE_LATE)
        return 1;
    r->gated++;
    SDBG("gate: refused off_blk=%lld (tone %lld, carrier %lld..%lld, now %lld)\n",
         (long long)p->best_off_blk, (long long)tone,
         (long long)r->car_since, (long long)r->car_last,
         (long long)r->abs_n);
    return 0;
}

/* commit the tone peak: coarse CFO word from shift + lag-N residual */
static void tone_commit(rxs_t *r)
{
    int seg_n = 2 * r->T * FFT_BINS;
    SDBG("tone_commit: off_blk=%lld cs=%lld shift=%d metric=%lld energy=%lld\n",
         (long long)r->pk.best_off_blk, (long long)(r->pk.best_off_blk * r->B),
         r->pk.best_shift, (long long)r->pk.best_metric,
         (long long)r->pk.best_energy);
    r->cs_abs = r->pk.best_off_blk * r->B;
    r->cw = (int64_t)r->pk.best_shift * r->word_per_bin;
    /* arm the challenger: only windows starting AFTER this peak, and
     * this peak's metric is the bar it has to clear (x RXS_PREEMPT_X) */
    r->locked_metric = r->pk.best_metric;
    r->locked_energy = r->pk.best_energy;
    r->ch.crossed = 0;
    r->ch.decline = 0;
    r->ch.best_metric = -1;
    r->ch.min_blk = r->pk.best_off_blk + 1;
    {   /* Summed from the per-block summaries -- the tone segment is NOT
         * re-read. The blocks were correlated raw, so the coarse word is
         * removed here as an angle subtraction (blk_sum_t). Before this,
         * the re-read anchored at cs_abs and single-handedly set the raw
         * ring's size. */
        int64_t rr = 0, ri = 0, rr2 = 0, ri2 = 0, ang, mag;
        int nb = seg_n / r->B, b;
        for (b = 0; b < nb; b++) {
            const lag_sum_t *ls =
                &g_lag[r->lag_base
                       + (int)((r->pk.best_off_blk + b) & r->lag_mask)];
            rr += ls->re;   ri += ls->im;
            rr2 += ls->re2; ri2 += ls->im2;
        }
        cordic_atan2(ri, rr, &ang, &mag);
        ang = (int64_t)(int32_t)(uint32_t)(ang - r->cw * LAG_N);
        {
            int64_t fine = div_round_signed(ang, LAG_N);
            int64_t coarse, ambig = ((int64_t)1 << PHASE_BITS) / FFT_BINS, k;
            /* the lag-N/2 estimate, same coarse-word subtraction, and
             * the unwrap exactly as rx_residual_word_src() does it */
            cordic_atan2(ri2, rr2, &ang, &mag);
            ang = (int64_t)(int32_t)(uint32_t)(ang - r->cw * LAG_N2);
            coarse = div_round_signed(ang, LAG_N2);
            k = div_round_signed(coarse - fine, ambig);
            fine += k * ambig;
#ifdef LAG_AB
            {   /* the old path, for comparison only */
                zc_ring_ctx_t z; zc_src_t src; int64_t ref;
                z.r = r; z.base_abs = r->cs_abs; z.cw = r->cw;
                src.ctx = &z; src.fetch = zc_ring_fetch;
                ref = rx_lag_n_word_src(&src, seg_n);
                fprintf(stderr,
                        "[lag] mode=%d nb=%d off_blk=%lld  old=%lld new=%lld"
                        "  diff=%lld (%.4f Hz)\n",
                        (int)r->mode, nb, (long long)r->pk.best_off_blk,
                        (long long)ref, (long long)fine,
                        (long long)(fine - ref),
                        (double)(fine - ref) * 12000.0 / 4294967296.0);
            }
#endif
            r->cw += fine;
        }
    }
    r->st = S_ZC_WAIT;
}

static void rearm(rxs_t *r, int64_t guard_abs)
{
    int64_t newest = r->abs_n / r->B - 1;
    r->st = S_SEARCH;
    if (r->ch.crossed
        && newest - r->ch.best_eval_blk <= r->total_blocks + DECLINE_BLOCKS
        && r->ch.best_metric >= (int64_t)r->thr_q10 * r->thr_q10
                                    * WEAK_COMMIT_X) {
        /* A challenger region is still open as the decode ends: carry it
         * into the search instead of restarting past the frame. Measured
         * need: a weak stranger's frame FAILED its data CRC three blocks
         * after our +10 dB preamble had become the challenger's argmax
         * (metric 3.5e9, energy 67 Q4 over the bar) but before its region
         * had ended, and the old reset put the search's floor past our
         * preamble -- the next commits were garbage on our own data
         * symbols. The recency test keeps a stale region from an unmute
         * (rxs_set_active) or a long-finished decode out of it, and the
         * strength gate keeps out the data-hover regions that only ever
         * commit by stability: carrying those cost one failed header per
         * decoded frame on a busy channel (measured 3 -> 6 commits per
         * 10 s of a stranger's traffic) for nothing. */
        r->pk = r->ch;
    } else {
        r->pk.crossed = 0;
        r->pk.decline = 0;
        r->pk.best_metric = -1;
        r->pk.min_blk = (guard_abs + r->B - 1) / r->B;
    }
    r->ch.crossed = 0;
    r->ch.decline = 0;
    r->ch.best_metric = -1;
}

/* Fold one window evaluation into a peak tracker, S_SEARCH's rule for
 * both the search and the challenger. Returns 1 when the tracker's
 * commit rule fires: the above-threshold region ended on a STRONG
 * argmax, or the argmax has held for a full window span of newer
 * evaluations (see the S_SEARCH comment for why each clause exists). */
static int track_peak(const rxs_t *r, peak_t *p, int64_t blk,
                      int64_t metric, int shift, int64_t energy)
{
    int64_t thr2 = (int64_t)r->thr_q10 * r->thr_q10;
    int64_t off = blk - r->total_blocks + 1;
    if (metric > thr2 && off >= p->min_blk) {
        p->crossed = 1;
        p->decline = 0;
        if (metric > p->best_metric) {
            p->best_metric = metric;
            p->best_energy = energy;
            p->best_off_blk = off;
            p->best_shift = shift;
            p->best_eval_blk = blk;
        }
    } else if (p->crossed) {
        p->decline++;
    }
    return p->crossed
           && ((p->decline >= DECLINE_BLOCKS
                && p->best_metric >= thr2 * WEAK_COMMIT_X)
               || blk - p->best_eval_blk >= r->total_blocks + DECLINE_BLOCKS);
}

/* The challenger: evaluate the newest window while a decode is in
 * progress and, if a later peak commits with RXS_PREEMPT_LOG2_Q4 more
 * tone-bin energy than this frame was committed on, abandon the frame
 * for it.
 * Returns 1 when the state machine has been redirected. */
static int challenge(rxs_t *r)
{
#if RXS_PREEMPT
    int64_t blk = r->abs_n / r->B - 1, metric, energy;
    int shift;
    if (blk < r->total_blocks - 1 || blk == r->last_eval_blk
        || blk - r->total_blocks + 1 < r->ch.min_blk)
        return 0;
    r->last_eval_blk = blk;
    eval_tone_window(r, blk, &metric, &shift, &energy);
    if (metric > (int64_t)r->thr_q10 * r->thr_q10 || r->ch.crossed) {
        SDBG("challenge: st=%d blk=%lld metric=%lld sh=%d e=%lld crossed=%d "
             "decline=%d best=%lld off=%lld\n", (int)r->st, (long long)blk,
             (long long)metric, shift, (long long)energy, r->ch.crossed,
             r->ch.decline, (long long)r->ch.best_metric,
             (long long)r->ch.best_off_blk);
    }
    if (!track_peak(r, &r->ch, blk, metric, shift, energy))
        return 0;
    if (r->ch.best_energy < r->locked_energy + RXS_PREEMPT_LOG2_Q4
        || !gate_pass(r, &r->ch)) {
        /* not worth the frame in hand (or no carrier under it): drop
         * this region, keep listening */
        r->ch.crossed = 0;
        r->ch.decline = 0;
        r->ch.best_metric = -1;
        return 0;
    }
    SDBG("preempt: st=%d locked=%lld/e%lld challenger=%lld/e%lld off_blk=%lld\n",
         (int)r->st, (long long)r->locked_metric, (long long)r->locked_energy,
         (long long)r->ch.best_metric, (long long)r->ch.best_energy,
         (long long)r->ch.best_off_blk);
    r->preempts++;
    r->pk = r->ch;
    r->burst_resume_abs = 0;   /* a burst walk cannot continue from here */
    tone_commit(r);
    return 1;
#else
    (void)r;
    return 0;
#endif
}

/* finish the data block: quantize/calibrate, decode, CRC, SNR estimate */
static int finish_frame(rxs_t *r, rxs_event_t *ev)
{
    static uint8_t coded[MAX_LLRS];
    static int8_t ref[MAX_LLRS];
    int n_llr = r->n_data * r->cap;
    int e_min, s, k, ok;

    e_min = g_dexps[r->inst][0];
    for (s = 1; s < r->n_data; s++)
        if (g_dexps[r->inst][s] < e_min)
            e_min = g_dexps[r->inst][s];
    for (s = 0; s < r->n_data; s++) {
        int sh = 2 * (g_dexps[r->inst][s] - e_min);
        if (sh > 31)   /* see rx_demod: exact for values that fit int32 */
            sh = 31;
        for (k = 0; k < r->cap; k++)
            g_d64[r->inst][s * r->cap + k] >>= sh;
    }
    r->data_scale = 2 * e_min;
    rxd_wacc_apply(&g_wacc[r->inst], g_d64[r->inst], r->mu);

    if (r->demod.calibrate && r->mu <= 2) {
        int fit_shift = 0;
        int64_t alpha;
        int ncod = conv_encoded_len(CC_R13, HEADER_BITS);
        conv_encode(CC_R13, r->hdr_bits, HEADER_BITS, coded);
        rxd_known_ref(coded, ncod, N_DATA_CARRIERS, ref);
        alpha = rxd_fit_alpha_q12(g_h64[r->inst], ref, ncod, &fit_shift);
        if (alpha > 0)
            rxd_calibrated_llrs(g_d64[r->inst], n_llr, r->data_scale, alpha,
                                r->hdr_scale + fit_shift, g_q64);
        else
            rxd_quantize(g_d64[r->inst], n_llr, r->mu == 4 ? 8 : 6, g_q64);
    } else {
        rxd_quantize(g_d64[r->inst], n_llr, r->mu == 4 ? 8 : 6, g_q64);
    }

    rxd_decode_block(g_q64, n_llr, (cc_rate_t)r->hdr.spd, r->fec,
                     r->pkt_bits_count, ev->bits);
    ok = pkt_check_crc(r->hdr.typ, ev->bits, r->pkt_bits_count) == 0;

    ev->hdr = r->hdr;
    ev->pkt_bits_n = r->pkt_bits_count;
    ev->start_abs = (int)r->start_abs;
    ev->cfo_word = r->cfo_word;
    ev->snr_db = -30.0;
    if (!ok) {
        ev->type = -3;
        return 1;
    }

    {
        int64_t num = 0, den = 0, bn, bd;
        int ncod = conv_encoded_len(CC_R13, HEADER_BITS);
        int nref;
        conv_encode(CC_R13, r->hdr_bits, HEADER_BITS, coded);
        nref = rxd_known_ref(coded, ncod, N_DATA_CARRIERS, ref);
        if (rxd_snr_block_moments(g_h64[r->inst], ref, nref, N_DATA_CARRIERS,
                                  &bn, &bd) == 0) {
            num += bn;
            den += bd;
        }
        if (r->mu <= 2) {
            int ncod_d;
            if (r->use_ldpc) {
                ldpc_encode(ev->bits, r->pkt_bits_count, coded);
                ncod_d = ldpc_cc_elements(r->pkt_bits_count);
            } else {
                conv_encode((cc_rate_t)r->hdr.spd, ev->bits,
                            r->pkt_bits_count, coded);
                ncod_d = conv_encoded_len((cc_rate_t)r->hdr.spd,
                                          r->pkt_bits_count);
            }
            nref = rxd_known_ref_ex(coded, ncod_d, r->cap, r->fec == 2,
                                    ref);
            if (rxd_snr_block_moments(g_d64[r->inst], ref, nref, r->cap, &bn, &bd)
                == 0) {
                num += bn;
                den += bd;
            }
        }
        if (num > 0 && den > 0) {
            int l2 = rxd_log2_q4(num) - rxd_log2_q4(den);
            ev->snr_db = rxd_snr_map(r->mode, r->mu, (double)l2 / 16.0 * TEN_LOG10_2
                         
                         - rxd_tile_db(r->mode) + SNR_CAL_DB);
        }
    }
    ev->type = 1;
    return 1;
}

/* advance the state machine as far as the ring allows; 1 = event filled */
static int advance(rxs_t *r, rxs_event_t *ev)
{
    for (;;) {
        switch (r->st) {
        case S_SEARCH: {
            int64_t blk = r->abs_n / r->B - 1; /* newest complete block */
            int64_t metric, energy;
            int shift;
            if (blk < r->total_blocks - 1 || blk < r->pk.min_blk
                || blk == r->last_eval_blk)
                return 0;
            r->last_eval_blk = blk;
            eval_tone_window(r, blk, &metric, &shift, &energy);
            r->prev_metric = metric;   /* gates the noise-shape learning */
            /* partial tone overlap already crosses the threshold ~a full
             * window before the true peak, so a decline-from-best rule
             * commits too early (measured). Instead: track the argmax over
             * the whole contiguous above-threshold REGION and commit when
             * the metric falls back below threshold -- causal, and the
             * true (fully-aligned) window is guaranteed to have been
             * evaluated (track_peak).
             *
             * Commit when the above-threshold region ends, OR when the
             * argmax has been stable for a full window span of newer
             * evaluations (quiet channels: data symbols can hover at the
             * threshold so the region never cleanly ends, but the aligned
             * tone peak scores far above them and stays the argmax).
             *
             * The region-end commit is gated on the metric being STRONG
             * (>= 64x the threshold). A tone field ENTERING the window
             * can produce an isolated above-threshold spike -- one or
             * two evaluations at ~10x threshold, at an ~8-sample window
             * of the frame's start offset mod 256 -- whose region dies
             * immediately, and committing it anchors ~2 blocks before
             * the REAL preamble: the failed ZC/header attempts then
             * consume the true peak's samples, which the search (newest
             * block only, summary ring one window deep) never revisits,
             * and the frame is lost whole. That was the entire 0.76%
             * "clean-wire" broadcast group loss of the voice campaign
             * (make bcsoak reproduces it: 28/720 frames). A WEAK argmax
             * instead takes the patient path: evaluation continues, the
             * true peak arrives within the next window, replaces the
             * argmax, and its own strong region-end commit fires.
             * Genuine peaks measure 1e4..1e6 x threshold at NORMAL and
             * ~1e3x at the EXTREME knee, so 64x costs a real frame
             * nothing but the stability wait it already tolerates on
             * quiet channels -- and a first fix that instead REWOUND
             * the search and recomputed summaries from the raw ring
             * melted both boards (cap_overruns in the millions: every
             * failed EXTREME acquisition re-scanned its excursion, on
             * noise, forever). Prefer not committing garbage over
             * recovering from having committed it. */
            if (track_peak(r, &r->pk, blk, metric, shift, energy)) {
                if (gate_pass(r, &r->pk)) {
                    tone_commit(r);
                    continue;
                }
                /* idle: drop the region, the search goes on */
                r->pk.crossed = 0;
                r->pk.decline = 0;
                r->pk.best_metric = -1;
            }
            return 0;
        }
        case S_ZC_WAIT: {
            int ft;
            int64_t fw;
            /* the challenger runs here too: the ZC wait is ~25 blocks at
             * NORMAL, longer than the 15-block tone window, so a stronger
             * preamble landing inside it would otherwise be seen only by
             * its partial-overlap tail windows once the header started
             * (measured: a residual 8 % loss at ISR -20 dB without this) */
            if (challenge(r))
                continue;
            if (r->abs_n < r->cs_abs + r->zc_anchor + r->zc_win)
                return 0;
            {
                zc_ring_ctx_t z;
                zc_src_t src;
                z.r = r;
                z.base_abs = r->cs_abs + r->zc_anchor;
                z.cw = r->cw;
                src.ctx = &z;
                src.fetch = zc_ring_fetch;
                ft = 0;
                fw = 0;
                if (rx_detect_zc_src(r->mode, &src, r->zc_win, &ft, &fw)
                    != 0) {
                    SDBG("zc: no lock at cs=%lld\n", (long long)r->cs_abs);
                    rearm(r, r->cs_abs + r->B);
                    continue;
                }
            }
            if (0) {
                SDBG("zc: no lock at cs=%lld\n", (long long)r->cs_abs);
                rearm(r, r->cs_abs + r->B); /* false tone hit */
                continue;
            }
            SDBG("zc: ft=%d fw=%lld -> start=%lld\n", ft, (long long)fw,
                 (long long)(r->cs_abs + ft));
            r->start_abs = r->cs_abs + r->zc_anchor + ft;
            r->cfo_word = r->cw + fw;
            r->n_hdr = (conv_cc_elements(CC_R13, HEADER_BITS)
                        + N_DATA_CARRIERS - 1) / N_DATA_CARRIERS;
            r->sym_idx = 0;
            r->demod.last_hyp = -1;
            rxd_wacc_reset(&g_wacc[r->inst]);
            r->st = S_HEADER;
            continue;
        }
        case S_HEADER: {
            samp_t *si = g_sym_i, *sq = g_sym_q;
            int64_t pos = r->start_abs + (int64_t)r->sym_idx
                          * r->demod.symbol_len;
            int win_buf[5], win_n = 0;
            const int *window = 0;
            if (challenge(r))
                continue;
            if (r->abs_n < pos + r->demod.symbol_len)
                return 0;
            if (r->demod.last_hyp >= 0) {
                int lo = r->demod.last_hyp - 2 < 0 ? 0 : r->demod.last_hyp - 2;
                int hi = r->demod.last_hyp + 2 >= r->demod.n_words
                             ? r->demod.n_words - 1 : r->demod.last_hyp + 2;
                int k;
                for (k = lo; k <= hi; k++)
                    win_buf[win_n++] = k;
                window = win_buf;
            }
            if (ring_copy(r, pos, r->demod.symbol_len, si, sq) != 0) {
                /* stale samples here decode to a CRC failure that is
                 * indistinguishable from noise -- say so instead */
                rearm(r, pos + r->demod.symbol_len);
                continue;
            }
            {
                int64_t rho[N_DATA_CARRIERS];
                g_hexps[r->inst][r->sym_idx] = rxd_demod_symbol(
                    &r->demod, si, sq, (int)pos, r->cfo_word, 1, window, win_n,
                    g_h64[r->inst] + r->sym_idx * N_DATA_CARRIERS, rho);
                rxd_wacc_add(&g_wacc[r->inst], rho, g_hexps[r->inst][r->sym_idx]);
            }
            r->sym_idx++;
            if (r->sym_idx < r->n_hdr)
                continue;
            {
                int e_min = g_hexps[r->inst][0], s, k;
                for (s = 1; s < r->n_hdr; s++)
                    if (g_hexps[r->inst][s] < e_min)
                        e_min = g_hexps[r->inst][s];
                for (s = 0; s < r->n_hdr; s++) {
                    int sh = 2 * (g_hexps[r->inst][s] - e_min);
                    if (sh > 31)   /* see rx_demod */
                        sh = 31;
                    for (k = 0; k < N_DATA_CARRIERS; k++)
                        g_h64[r->inst][s * N_DATA_CARRIERS + k] >>= sh;
                }
                r->hdr_scale = 2 * e_min;
            }
            rxd_wacc_apply(&g_wacc[r->inst], g_h64[r->inst], 1);
            rxd_quantize(g_h64[r->inst], r->n_hdr * N_DATA_CARRIERS, 6, g_q64);
            rxd_decode_block(g_q64, r->n_hdr * N_DATA_CARRIERS, CC_R13, 0,
                             HEADER_BITS, r->hdr_bits);
            if (header_decode(r->hdr_bits, &r->hdr.ver, &r->hdr.typ,
                              &r->hdr.mod, &r->hdr.spd, &r->hdr.len) != 0) {
                ev->type = -1;
                ev->start_abs = (int)r->start_abs;
                ev->cfo_word = r->cfo_word;
                /* false anchor: resume the search just past it so the true
                 * preamble (still in the ring) can be re-acquired */
                rearm(r, r->cs_abs + r->B);
                return 1;
            }
            if (r->hdr.ver < 1 || r->hdr.ver > 3   /* 3 = spreading */
                || (r->hdr.typ == PKT_TYP_EXT_DATA && r->hdr.ver == 2)
                || (r->hdr.typ == PKT_TYP_BEACON
                    && r->hdr.len != BEACON_BITS)) {   /* one size only */
                ev->type = -2;
                rearm(r, r->start_abs + r->n_hdr * r->demod.symbol_len);
                return 1;
            }
            r->use_ldpc = r->hdr.ver == 2;
            r->fec = r->hdr.ver - 1;
            r->mu = r->hdr.mod == 2 ? 4 : (r->hdr.mod == 1 ? 2 : 1);
            r->cap = N_DATA_CARRIERS * r->mu;
            {
                int coded_len;
                r->pkt_bits_count = PKT_BITS_FROM_HDR(r->hdr.typ, r->hdr.len);
                coded_len = r->use_ldpc
                                    ? ldpc_cc_elements(r->pkt_bits_count)
                                    : conv_cc_elements((cc_rate_t)r->hdr.spd,
                                                       r->pkt_bits_count);
                r->n_data = (coded_len + r->cap - 1) / r->cap;
            }
            /* A frame the buffers cannot hold must be REFUSED here, not
             * discovered later: nothing downstream checks, so an
             * oversized header walks g_d64[inst] straight into the
             * neighbouring instance's rows and g_dexps past its row --
             * and decodes garbage that fails CRC in a way that looks
             * like a bad channel. Found on the two-board stand: the
             * radio firmware shipped with -DMAX_LLRS=1024 (copied from
             * the small-frame bench builds) and every burst engage with
             * frag_size >= 100 produced exactly that signature -- host
             * repro decodes 0/3 blocks at MAX_LLRS=1024 and 3/3 at the
             * default. The reject takes the bad-version exit: the
             * header WAS valid, but this receiver build cannot decode
             * the frame it announces, which is the same contract. */
            if (r->n_data > MAX_SYMS || r->n_data * r->cap > MAX_LLRS) {
                ev->type = -2;
                rearm(r, r->start_abs + r->n_hdr * r->demod.symbol_len);
                return 1;
            }
            r->sym_idx = 0;
            r->data_base = r->start_abs
                           + (int64_t)r->n_hdr * r->demod.symbol_len;
            r->blk_idx = 0;
            r->burst_resume_abs = 0;
            rxd_wacc_reset(&g_wacc[r->inst]);
            r->st = S_DATA;
            continue;
        }
        case S_DATA: {
            samp_t *si = g_sym_i, *sq = g_sym_q;
            int64_t pos = r->data_base
                          + (int64_t)r->sym_idx * r->demod.symbol_len;
            int win_buf[5], win_n = 0;
            const int *window = 0;
            int k;
            if (challenge(r))
                continue;
            if (r->abs_n < pos + r->demod.symbol_len)
                return 0;
            if (r->demod.last_hyp >= 0) {
                int lo = r->demod.last_hyp - 2 < 0 ? 0 : r->demod.last_hyp - 2;
                int hi = r->demod.last_hyp + 2 >= r->demod.n_words
                             ? r->demod.n_words - 1 : r->demod.last_hyp + 2;
                for (k = lo; k <= hi; k++)
                    win_buf[win_n++] = k;
                window = win_buf;
            }
            if (ring_copy(r, pos, r->demod.symbol_len, si, sq) != 0) {
                /* abandon the frame rather than decode stale ring
                 * contents into a CRC failure that looks like noise */
                rearm(r, pos + r->demod.symbol_len);
                continue;
            }
            {
                int64_t rho[N_DATA_CARRIERS];
                g_dexps[r->inst][r->sym_idx] = rxd_demod_symbol(
                    &r->demod, si, sq, (int)pos, r->cfo_word, r->mu, window,
                    win_n, g_d64[r->inst] + r->sym_idx * r->cap, rho);
                rxd_wacc_add(&g_wacc[r->inst], rho, g_dexps[r->inst][r->sym_idx]);
            }
            r->sym_idx++;
            if (r->sym_idx < r->n_data)
                continue;
            {
                int rc = finish_frame(r, ev);
                int64_t end = r->data_base
                              + (int64_t)r->n_data * r->demod.symbol_len;
                /* remember where this block ended: if the caller
                 * recognises the frame as part of a streamed burst it
                 * calls rxs_continue_burst() before pushing more samples,
                 * and the next block is decoded from here without
                 * re-detecting a preamble */
#ifdef RXS_TRACE
                fprintf(stderr, "[rxs] block done: blk_idx %d base %lld "
                        "end %lld rc %d type %d  lag %lld hwm %lld/%d%s\n",
                        r->blk_idx, (long long)r->data_base, (long long)end,
                        rc, ev->type, (long long)(r->abs_n - r->data_base),
                        (long long)r->ring_hwm, RXS_RAW_RING_LEN,
                        r->ring_hwm > RXS_RAW_RING_LEN ? "  RING OVERRUN" : "");
#endif
                r->burst_resume_abs = end;
                rearm(r, end);
                return rc;
            }
        }
        }
    }
}

void rxs_set_active(rxs_t *r, int active)
{
    if (!r || r->active == !!active)
        return;
    r->active = !!active;
    if (r->active)
        rearm(r, r->abs_n);   /* start looking from now, not from then */
}

int rxs_active(const rxs_t *r) { return r ? r->active : 0; }
int rxs_locked(const rxs_t *r)
{
    return r && r->active && r->st != S_SEARCH;
}

int rxs_push(rxs_t *r, const int16_t *chunk, int n, rxs_event_t *ev)
{
    int got = 0, m;
    arena_claim(ARENA_RX); /* half-duplex arena: see arena.h */
    for (m = 0; m < n; m++) {
        /* the ring write and the abs_n advance happen even when muted:
         * the ring is shared and indexed by abs_n, so an instance that
         * stopped counting would corrupt the others' history */
        if (r->abs_n > g_notch_done) {   /* first instance to see this index */
            g_raw[(int)(r->abs_n % RXS_RAW_RING_LEN)] =
                notch_bank_push(&g_bank, chunk[m]);
            g_notch_done = r->abs_n;
        }
        if (r->car_on) {      /* the receive gate's carrier run */
            if (r->car_last < 0 || r->abs_n - r->car_last > GATE_HANG)
                r->car_since = r->abs_n;
            r->car_last = r->abs_n;
        }
        r->abs_n++;
        if (!r->active)
            continue;
        if ((r->abs_n % r->B) == 0) {
            block_summary(r, r->abs_n / r->B - 1);
            if (!got)
                got = advance(r, ev);
        }
    }
    if (r->active && !got)
        got = advance(r, ev);
    return got;
}

int rxs_flush(rxs_t *r, rxs_event_t *ev)
{
    static const int16_t zeros[512];
    int left = r->demod.symbol_len, got = 0;
    if (!r->active)
        return 0;
    arena_claim(ARENA_RX); /* half-duplex arena: see arena.h */
    while (left > 0 && !got) {
        int n = left > 512 ? 512 : left;
        got = rxs_push(r, zeros, n, ev);
        left -= n;
    }
    return got;
}

int rxs_continue_burst(rxs_t *r, int resync_every)
{
    int64_t base;
    arena_claim(ARENA_RX); /* half-duplex arena: see arena.h */

    if (r->burst_resume_abs <= 0)
        return 0;
#ifdef RXS_TRACE
    fprintf(stderr, "[rxs] continue: blk_idx %d -> %d  resume_abs %lld  "
            "skip_zc %d  n_data %d symlen %d\n", r->blk_idx, r->blk_idx + 1,
            (long long)r->burst_resume_abs,
            (resync_every > 0 && (r->blk_idx + 1) % resync_every == 0),
            r->n_data, r->demod.symbol_len);
#endif
    base = r->burst_resume_abs;
    r->burst_resume_abs = 0;
    r->blk_idx++;
    /* the transmitter inserts its ZC block before every resync_every-th
     * block; step over it. This receiver does not re-lock on it the way
     * the frame-at-once path does -- one more documented divergence,
     * benign here because bursts are NORMAL-only (BURST_MIN_RUNG) and an
     * open-loop NORMAL stream was measured to hold far longer than any
     * burst lasts. */
    if (resync_every > 0 && r->blk_idx % resync_every == 0)
        base += r->demod.symbol_len;
    r->data_base = base;
    r->burst_resync = resync_every;
    r->sym_idx = 0;
    rxd_wacc_reset(&g_wacc[r->inst]);
    r->st = S_DATA;
    return 1;
}
