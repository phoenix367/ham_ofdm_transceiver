/* Host scenario tests for carrier sense -- every scenario here is a
 * failure that actually happened on the two-board stand, replayed
 * against the real csense.c + dcblock.h. The decode path proved robust
 * to input abuse (burst_repro's matrix decodes 8/8 bare); carrier
 * sense is where every real failure lived, so carrier sense is what
 * gets the regression suite. */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include "csense.h"
#include "dcblock.h"

static int g_pass, g_fail;
static uint32_t g_car_ms;   /* ms with the receive gate's flag up */
static void check(const char *name, int ok)
{
    printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (ok) g_pass++; else g_fail++;
}

/* drive n_ms of a given sample generator at 12 kHz + 1 kHz cs_busy
 * calls, mirroring the firmware's cadence. Returns ms spent busy. */
typedef int16_t (*gen_t)(long n, void *ctx);
static uint32_t drive(csense_t *c, dcblock_t *b, uint32_t *ms, gen_t gen,
                      void *ctx, uint32_t n_ms, int *last_busy)
{
    uint32_t busy_ms = 0;
    long i;
    for (i = 0; i < (long)n_ms * 12; i++) {
        int16_t v = gen(i, ctx);
        if (b)
            v = dcblock_step(b, v);
        if (*ms > 500)           /* the firmware's producer warm-up */
            cs_feed(c, v);
        if (i % 12 == 11) {
            (*ms)++;
            *last_busy = cs_busy(c, *ms);
            if (*last_busy)
                busy_ms++;
            if (cs_carrier(c))
                g_car_ms++;
        }
    }
    return busy_ms;
}

static int16_t gen_quiet(long n, void *ctx)
{ (void)ctx; return (int16_t)(-143 + (n * 1103515245 >> 16) % 61 - 30); }
static int16_t gen_park(long n, void *ctx)
{ (void)n; return (int16_t)(intptr_t)ctx; }
static int16_t gen_frame(long n, void *ctx)
{ (void)ctx; return (int16_t)(16000.0 * sin(2 * M_PI * 1500.0 * n / 12000.0)
                              * (0.7 + 0.3 * sin(2 * M_PI * 37.0 * n / 12000.0))); }

/* --- an FM radio with its squelch OPEN ------------------------------
 * Hiss: white noise through a one-pole 300 Hz low-pass (the de-emphasis
 * slope) at rms ~8000 -- loud, and with enough left above 3.6 kHz for
 * the noise squelch (the real radios: 23-34 dB over the converter's
 * floor there). A peer's carrier QUIETS it: the PTT lead is the
 * converter's floor alone, the frame an in-band signal 9 dB under the
 * hiss with nothing above 3 kHz. */
typedef struct { uint32_t lcg; double lp; } fm_t;
static double fm_white(fm_t *f)
{
    double x = -6.0;
    int u;
    for (u = 0; u < 12; u++) {
        f->lcg = f->lcg * 1103515245u + 12345u;
        x += (double)(f->lcg >> 8) / 16777216.0;
    }
    return x;
}
static int16_t gen_hiss(long n, void *ctx)
{
    fm_t *f = (fm_t *)ctx;
    (void)n;
    f->lp += 0.145 * (fm_white(f) * 50000.0 - f->lp);   /* 1-pole ~300 Hz */
    return (int16_t)(f->lp > 32767 ? 32767 : f->lp < -32768 ? -32768 : f->lp);
}
/* a quieter radio: board B's hiss above 3.6 kHz reads ~7e3 in hf_mean
 * (replay of its recording), against ~2.6e5 for gen_hiss / 4 -- the
 * synthetic hiss has no audio low-pass, so it is top-heavy; /22 puts it
 * at B's level */
static int16_t gen_hiss_weak(long n, void *ctx)
{ return (int16_t)(gen_hiss(n, ctx) / 22); }
static int16_t gen_lead(long n, void *ctx)          /* carrier, no audio */
{ (void)ctx; return (int16_t)((n * 1103515245 >> 16) % 61 - 30); }
/* a carrier that quiets the hiss only 8 dB: the far radio's own transmit
 * noise (its mic line, pre-emphasised) comes through at hiss / 2.5 --
 * measured on the stand: A 8.1 dB median, B 9.5 */
static int16_t gen_qframe(long n, void *ctx);
static int16_t gen_shallow(long n, void *ctx)
{ return (int16_t)(gen_hiss(n, ctx) / 2.5 + gen_qframe(n, 0)); }
/* a squelched radio's muted output, wandering 10 dB every 0.5 s (the
 * stand: floor ~90, idle ~800) */
static int16_t gen_wander(long n, void *ctx)
{
    (void)ctx;
    return (int16_t)(((n * 1103515245 >> 16) % 61 - 30)
                     * (((n / 6000) & 1) ? 33 : 10) / 10);
}
static int16_t gen_qframe(long n, void *ctx)        /* quieted frame */
{
    (void)ctx;
    return (int16_t)(2800.0 * (sin(2 * M_PI * 900.0 * n / 12000.0)
                               + sin(2 * M_PI * 1700.0 * n / 12000.0))
                     + (n * 1103515245 >> 16) % 61 - 30);
}

int main(void)
{
    csense_t cs;
    dcblock_t db;
    uint32_t ms;
    int busy;

    /* 1. boot latch: garbage warm-up then a quiet wire must read idle.
     * The measured failure: the zeroed mean snapped the floor to its
     * clamp and a quiet wire read busy for exactly CS_REBASE_MS. */
    cs_init(&cs); dcblock_init(&db); ms = 0; busy = 1;
    drive(&cs, &db, &ms, gen_quiet, 0, 5000, &busy);
    check("boot into quiet wire reads idle within 5 s", busy == 0);

    /* 2. the parked peer DAC (measured -16577 = 0.81 V) THROUGH the
     * blocker: must read idle -- the whole point of dcblock. */
    cs_init(&cs); dcblock_init(&db); ms = 0; busy = 1;
    drive(&cs, &db, &ms, gen_park, (void *)(intptr_t)-16577, 5000, &busy);
    check("parked DC through dcblock reads idle", busy == 0);

    /* 3. the same park BARE latches busy until the rebase -- the
     * documented reason the blocker is not optional. */
    cs_init(&cs); ms = 0; busy = 0;
    drive(&cs, 0, &ms, gen_quiet, 0, 3000, &busy);       /* settle quiet */
    {
        uint32_t busy_ms = drive(&cs, 0, &ms, gen_park,
                                 (void *)(intptr_t)-16577, 30000, &busy);
        check("bare parked DC latches busy (why dcblock exists)",
              busy_ms > 25000);
    }

    /* 4. a real frame must read BUSY promptly and STAY busy through
     * 45 s -- BURST_FRAG_MAX_AIR_S, the longest frame the station may
     * now emit. (The floor climb crosses the 9x threshold at ~176 s of
     * continuous signal: that is WHY frames are capped at 45 s.) */
    cs_init(&cs); dcblock_init(&db); ms = 0; busy = 0;
    drive(&cs, &db, &ms, gen_quiet, 0, 3000, &busy);
    {
        uint32_t busy_ms = drive(&cs, &db, &ms, gen_frame, 0, 45000, &busy);
        check("45 s frame stays busy end to end (>= 44 s busy)",
              busy_ms >= 44000 && busy == 1);
    }
    drive(&cs, &db, &ms, gen_quiet, 0, 2000, &busy);
    check("idle returns within 2 s of the frame ending", busy == 0);

    /* 5. frame/gap cycling: busy tracks the duty cycle, no ratchet. */
    cs_init(&cs); dcblock_init(&db); ms = 0; busy = 0;
    drive(&cs, &db, &ms, gen_quiet, 0, 3000, &busy);
    {
        int k, ok = 1;
        for (k = 0; k < 5; k++) {
            uint32_t bm = drive(&cs, &db, &ms, gen_frame, 0, 19000, &busy);
            if (bm < 18000) ok = 0;            /* frame must read busy */
            drive(&cs, &db, &ms, gen_quiet, 0, 5000, &busy);
            if (busy) ok = 0;                  /* gap must read idle */
        }
        check("5x 19 s frame + 5 s gap cycles track busy/idle", ok);
    }

    /* 6. a DC step (peer re-parks, bias cap charging) costs at most a
     * brief transient, never a latch. */
    cs_init(&cs); dcblock_init(&db); ms = 0; busy = 0;
    drive(&cs, &db, &ms, gen_quiet, 0, 3000, &busy);
    {
        uint32_t busy_ms = drive(&cs, &db, &ms, gen_park,
                                 (void *)(intptr_t)14000, 10000, &busy);
        check("DC step: transient busy < 2 s, then idle",
              busy_ms < 2000 && busy == 0);
    }

    /* 7. open-squelch hiss, nothing on the air: idle once the noise
     * squelch has recognised the input as FM (~10 s), and the energy
     * detector must not have read it busy either (its floor IS the
     * hiss). */
    {
        fm_t f = { 99u, 0.0 };
        uint32_t busy_ms;
        cs_init(&cs); dcblock_init(&db); ms = 0; busy = 0;
        busy_ms = drive(&cs, &db, &ms, gen_hiss, &f, 30000, &busy);
        check("open-squelch hiss: idle throughout, recognised as FM",
              busy_ms == 0 && cs.fm_open == 1);

        /* 8. a peer's carrier, five times: lead 0.4 s + frame 3 s, then
         * hiss. Busy before the PTT lead is over (measured: 240 ms in --
         * the 85-ms average falling 8 dB, then two 40-ms decisions) and
         * through the frame; IDLE within 250 ms of it ending. The energy detector alone read the
         * quieted carrier as a lower floor and the returning hiss as
         * busy for its 300-s rebase: 0 of 6 messages on the stand. */
        {
            int k, ok = 1, i;
            for (k = 0; k < 5; k++) {
                uint32_t lead_b = drive(&cs, &db, &ms, gen_lead, 0, 400, &busy);
                uint32_t fr_b = drive(&cs, &db, &ms, gen_qframe, 0, 3000, &busy);
                if (lead_b < 100 || fr_b < 3000)   /* busy within the lead */
                    ok = 0;
                for (i = 0; i < 250 && busy; i++)
                    drive(&cs, &db, &ms, gen_hiss, &f, 1, &busy);
                if (busy)
                    ok = 0;
                if (drive(&cs, &db, &ms, gen_hiss, &f, 8000, &busy) > 0)
                    ok = 0;                       /* and STAYS idle */
            }
            check("open squelch: each peer carrier reads busy inside its "
                  "0.4-s lead and through the frame, idle again within "
                  "250 ms of it ending (5 cycles)", ok);
        }

        /* 9. a 45-s quieted frame (the longest the station emits):
         * busy end to end, and the FM verdict survives it. */
        {
            uint32_t b45;
            drive(&cs, &db, &ms, gen_lead, 0, 400, &busy);
            b45 = drive(&cs, &db, &ms, gen_qframe, 0, 45000, &busy);
            drive(&cs, &db, &ms, gen_hiss, &f, 2000, &busy);
            check("open squelch: a 45-s frame stays busy end to end, FM "
                  "verdict kept, idle after", b45 >= 44800 && busy == 0
                                                && cs.fm_open == 1);
        }

        /* 10. the operator closes the squelch: the hiss is gone for
         * good. Quieted, but not for longer than CS_QUIET_REBASE_MS. */
        {
            uint32_t bq = drive(&cs, &db, &ms, gen_lead, 0, 150000, &busy);
            check("squelch closed: busy no longer than the quiet rebase, "
                  "then idle", bq <= CS_QUIET_REBASE_MS + 100 && busy == 0);
        }
    }

    /* 12. a WEAK radio's hiss (board B's level, ~12 dB under A's) and an
     * HOUR of idle after one peer carrier: the FM
     * verdict must survive it and the next carrier still read busy. With
     * the floor climbing 2x per 10 min it did not -- after ~40 min the
     * floor had risen past the weak hiss / 64, the verdict released, and
     * the inverted energy detector held board B's transmitter for 300 s
     * (6 messages queued, none sent). */
    {
        fm_t f = { 1234u, 0.0 };
        uint32_t idle_b, lead_b, fr_b;
        int i;
        cs_init(&cs); dcblock_init(&db); ms = 0; busy = 0;
        drive(&cs, &db, &ms, gen_hiss_weak, &f, 30000, &busy);
        drive(&cs, &db, &ms, gen_lead, 0, 400, &busy);
        drive(&cs, &db, &ms, gen_qframe, 0, 3000, &busy);
        drive(&cs, &db, &ms, gen_hiss_weak, &f, 1000, &busy);   /* release */
        idle_b = drive(&cs, &db, &ms, gen_hiss_weak, &f, 3599000, &busy);
        lead_b = drive(&cs, &db, &ms, gen_lead, 0, 400, &busy);
        fr_b = drive(&cs, &db, &ms, gen_qframe, 0, 3000, &busy);
        for (i = 0; i < 250 && busy; i++)
            drive(&cs, &db, &ms, gen_hiss_weak, &f, 1, &busy);
        check("weak hiss, then an hour idle: FM verdict kept, idle all hour, "
              "the next carrier busy in its lead and idle after",
              cs.fm_open == 1 && idle_b == 0 && lead_b >= 100
              && fr_b >= 3000 && busy == 0);
    }

    /* 13. SHALLOW quieting: the far radio's transmit noise leaves the
     * hiss only 8 dB down. A 45-s carrier must read busy -- and carry
     * the receive gate's flag -- end to end, and idle hiss neither.
     * Failed two ways before: the hiss level learned from the carrier's
     * own windows (they sit 18+ dB over the floor) and sank to them
     * within ~2 s, and the -8 dB threshold sat on the quieting itself. */
    {
        fm_t f = { 4711u, 0.0 };
        uint32_t idle_b, idle_c, car_b, car_c;
        int i;
        cs_init(&cs); dcblock_init(&db); ms = 0; busy = 0;
        drive(&cs, &db, &ms, gen_hiss, &f, 30000, &busy);
        g_car_ms = 0;
        idle_b = drive(&cs, &db, &ms, gen_hiss, &f, 30000, &busy);
        idle_c = g_car_ms;
        g_car_ms = 0;
        car_b = drive(&cs, &db, &ms, gen_shallow, &f, 45000, &busy);
        car_c = g_car_ms;
        for (i = 0; i < 250 && busy; i++)
            drive(&cs, &db, &ms, gen_hiss, &f, 1, &busy);
        printf("  shallow: idle busy %u flag %u ms; 45-s carrier busy %u "
               "flag %u ms; released after %d ms\n", idle_b, idle_c, car_b,
               car_c, i);
        check("shallow (8 dB) quieting: a 45-s carrier is busy and flagged "
              "end to end, idle hiss neither, released within 250 ms",
              idle_b == 0 && idle_c == 0 && car_b >= 44800 && car_c >= 44800
              && busy == 0 && cs.fm_open == 1);
    }

    /* 14. the receive gate on a SQUELCHED radio whose muted output
     * wanders 10 dB: never flagged at idle (the verdict's 9x threshold
     * flickered there and let the receivers start on it), every frame
     * flagged. */
    {
        uint32_t idle_c, fr_c = 0, worst = 3000;
        int k;
        cs_init(&cs); dcblock_init(&db); ms = 0; busy = 0;
        drive(&cs, &db, &ms, gen_wander, 0, 5000, &busy);
        g_car_ms = 0;
        for (k = 0; k < 10; k++) {
            uint32_t c0, d;
            /* the 40-ms average still holds the previous frame's end */
            drive(&cs, &db, &ms, gen_wander, 0, 50, &busy);
            c0 = g_car_ms;
            drive(&cs, &db, &ms, gen_wander, 0, 5950, &busy);
            idle_c = g_car_ms - c0;
            if (idle_c)
                worst = 0;
            c0 = g_car_ms;
            drive(&cs, &db, &ms, gen_frame, 0, 3000, &busy);
            d = g_car_ms - c0;
            fr_c += d;
            if (d < worst)
                worst = d;
        }
        printf("  wander: frames flagged %u of 30000 ms, worst frame %u\n",
               fr_c, worst);
        check("receive gate on a squelched radio wandering 10 dB: idle never "
              "flagged, every frame flagged (>= 2950 of 3000 ms)",
              worst >= 2950 && cs.fm_open == 0);
    }

    /* 11. a SQUELCHED radio: quiet idle, frames, and a squelch tail of
     * hiss after each one. Never FM (its frames' HF sits only +9..+13 dB
     * over the floor, a tail lasts 0.2 s), so the energy detector keeps
     * deciding: busy through each frame, idle in the gaps. */
    {
        fm_t f = { 7u, 0.0 };
        int k, ok = 1;
        cs_init(&cs); dcblock_init(&db); ms = 0; busy = 0;
        drive(&cs, &db, &ms, gen_quiet, 0, 3000, &busy);
        for (k = 0; k < 20; k++) {
            if (drive(&cs, &db, &ms, gen_frame, 0, 3000, &busy) < 2900)
                ok = 0;
            drive(&cs, &db, &ms, gen_hiss, &f, 200, &busy);   /* tail */
            drive(&cs, &db, &ms, gen_quiet, 0, 4000, &busy);
            if (busy)
                ok = 0;
        }
        check("squelched radio with squelch tails: never FM, frames busy, "
              "gaps idle (20 cycles)", ok && cs.fm_open == 0);
    }

    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
