#include "csense.h"

/* scipy.signal.ellip(6, 1, 55, ellipord(3600, 2900, 1, 55, fs=12000)[1],
 * 'high', fs=12000, output='sos'), Q28 (b0 b1 b2 a1 a2; a0 = 1) */
static const int32_t CS_HF_SOS[3][5] = {
    { 5232886, -8201921, 5232886, 318898814, 123890819 },
    { 268435456, -82462767, 268435456, 217349937, 197486452 },
    { 268435456, 33855220, 268435456, 160942357, 250015291 } };

void cs_init(csense_t *c)
{
    int i, j;
    for (i = 0; i < CS_WIN; i++)
        c->ring[i] = 0;
    c->pos = 0;
    c->acc = 0;
    c->mean = 0;
    c->floor_ = 1e9;             /* first real evaluation snaps it down */
    c->busy_since_ms = 0;
    c->climb_ms = 0;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 4; j++)
            c->hz[i][j] = 0;
    c->hf_acc = 0;
    c->hf_mean = 0;
    /* the converter's own noise above 3.6 kHz, measured on the boards
     * (squelched radio, 40-ms windows: 13-15 dB re 1 LSB^2, ~20-30): an
     * open-squelch radio's hiss is then recognised from boot instead of
     * after the first peer carrier shows a quieter level. Lower floors
     * are learned at once; a higher one in ~1 h (CS_HF_FLOOR_CLIMB). */
    c->hf_floor = 64.0;
    c->hf_hiss = 0.0;
    c->hf_frac = 0.0;
    c->hf_acq = 0;
    c->fm_open = 0;
    c->quieted = 0;
    c->q_run = 0;
    c->uq_run = 0;
    c->hf_ms = 0;
    c->quiet_since_ms = 0;
    c->gate_word = CS_GATE_OPEN << 30;
}

void cs_feed(csense_t *c, int16_t v)
{
    int16_t old = c->ring[c->pos];
    int32_t x = v;
    int s;
    c->acc += (int64_t)v * v - (int64_t)old * old;
    c->ring[c->pos] = v;
    if (++c->pos >= CS_WIN)
        c->pos = 0;
    c->mean = (uint32_t)(c->acc / CS_WIN);
    /* noise squelch: elliptic high-pass, DF-I, Q28, then the energy
     * average (hf_acc holds 2^CS_HF_SHIFT x the mean square) */
    for (s = 0; s < 3; s++) {
        const int32_t *k = CS_HF_SOS[s];
        int32_t *z = c->hz[s];
        int64_t a = (int64_t)k[0] * x + (int64_t)k[1] * z[0]
                    + (int64_t)k[2] * z[1] - (int64_t)k[3] * z[2]
                    - (int64_t)k[4] * z[3];
        int32_t y = (int32_t)((a + (1 << 27)) >> 28);
        z[1] = z[0];
        z[0] = x;
        z[3] = z[2];
        z[2] = y;
        x = y;
    }
    c->hf_acc += (int64_t)x * x - (c->hf_acc >> CS_HF_SHIFT);
    c->hf_mean = (uint32_t)((c->hf_acc >> CS_HF_SHIFT) > 0xFFFFFFFFll
                            ? 0xFFFFFFFFu
                            : (uint32_t)(c->hf_acc >> CS_HF_SHIFT));
}

/* one noise-squelch decision per CS_CLIMB_MS */
static void hf_decide(csense_t *c, uint32_t now_ms)
{
    double h = (double)c->hf_mean + 1.0;
    int hiss;

    /* the floor drops at once and climbs MULTIPLICATIVELY and slowly
     * (csense.h, CS_HF_FLOOR_CLIMB): a linear climb toward h rose to
     * within 18 dB of 300x louder hiss in 20 s, and even 2x per 10 min
     * lost a weak radio's hiss after 40 min of idle */
    if (h < c->hf_floor)
        c->hf_floor = h;
    else
        c->hf_floor *= CS_HF_FLOOR_CLIMB;
    if (c->hf_floor < CS_HF_FLOOR_MIN)
        c->hf_floor = CS_HF_FLOOR_MIN;
    hiss = h > CS_HF_HISS_X * c->hf_floor;
    if (hiss) {
        c->hf_frac += (1.0 - c->hf_frac) / 250.0;       /* ~10 s */
        /* the hiss level: freely for the first CS_HF_ACQ windows, then
         * only from windows within CS_HF_LEARN of it (csense.h) */
        if (c->hf_hiss <= 0.0) {
            c->hf_hiss = h;
            c->hf_acq = 1;
        } else if (c->hf_acq < CS_HF_ACQ || h > CS_HF_LEARN * c->hf_hiss) {
            c->hf_hiss += (h - c->hf_hiss) / 25.0;      /* ~1 s */
            if (c->hf_acq < CS_HF_ACQ)
                c->hf_acq++;
        }
    } else {
        c->hf_frac -= c->hf_frac / 3000.0;              /* ~2 min */
    }
    if (!c->fm_open && c->hf_frac > 0.6)
        c->fm_open = 1;
    else if (c->fm_open && c->hf_frac < 0.2)
        c->fm_open = 0;

    if (!c->fm_open) {
        c->quieted = 0;
        c->q_run = c->uq_run = 0;
        return;
    }
    if (h < CS_HF_OPEN * c->hf_hiss) {
        c->uq_run = 0;
        if (!c->quieted && ++c->q_run >= CS_HF_DELAY) {
            c->quieted = 1;
            c->quiet_since_ms = now_ms;
        }
    } else if (h > CS_HF_CLOSE * c->hf_hiss) {
        c->q_run = 0;
        if (c->quieted && ++c->uq_run >= CS_HF_DELAY)
            c->quieted = 0;
    } else {
        c->q_run = c->uq_run = 0;   /* between the thresholds: hold */
    }
    /* quieted for longer than any frame: the hiss went away (squelch
     * closed, radio turned down) -- that is the new floor, not a carrier */
    if (c->quieted
        && (uint32_t)(now_ms - c->quiet_since_ms) > CS_QUIET_REBASE_MS) {
        c->quieted = 0;
        c->hf_hiss = h;
    }
}

int cs_busy(csense_t *c, uint32_t now_ms)
{
    double p = (double)c->mean;
    int busy;

    if (now_ms < CS_WARMUP_MS)
        return 0;                /* no verdict, floor untouched */
    if (p < c->floor_) {
        c->floor_ = p;
    } else if ((uint32_t)(now_ms - c->climb_ms) >= CS_CLIMB_MS) {
        c->floor_ *= 1.0005;
        c->climb_ms = now_ms;
    }
    if (c->floor_ < 25.0)
        c->floor_ = 25.0;
    busy = p > CS_RATIO_SQ * c->floor_;
    if (!busy) {
        c->busy_since_ms = 0;
    } else if (c->busy_since_ms == 0) {
        c->busy_since_ms = now_ms ? now_ms : 1;
    } else if ((uint32_t)(now_ms - c->busy_since_ms) > CS_REBASE_MS) {
        /* sustained energy longer than any frame IS the new floor */
        c->floor_ = p;
        c->busy_since_ms = 0;
        busy = 0;
    }
    if ((uint32_t)(now_ms - c->hf_ms) >= CS_CLIMB_MS) {
        c->hf_ms = now_ms;
        hf_decide(c, now_ms);
    }
    {   /* the receive gate's threshold, for cs_carrier() */
        uint32_t mode = CS_GATE_OPEN;
        double thr = 0.0;
        if (c->fm_open) {
            mode = CS_GATE_FM;
            thr = CS_HF_OPEN * c->hf_hiss;
        } else if (c->floor_ < CS_GATE_QUIET) {
            mode = CS_GATE_ENERGY;
            thr = CS_GATE_ENERGY_X * c->floor_;
        }
        if (thr > (double)0x3FFFFFFF)
            thr = (double)0x3FFFFFFF;
        c->gate_word = (mode << 30) | (uint32_t)thr;
    }
    return c->fm_open ? c->quieted : busy;
}

int cs_carrier(const csense_t *c)
{
    uint32_t g = c->gate_word, thr = g & 0x3FFFFFFFu;
    switch (g >> 30) {
    case CS_GATE_FM:
        return c->hf_mean < thr;
    case CS_GATE_ENERGY:
        return c->mean > thr;
    default:
        return 1;
    }
}
