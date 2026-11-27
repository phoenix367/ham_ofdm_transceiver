/* Receive audio tap (src/audtap.c): a simulated ISR writes a FIFO whose
 * sample value is a known function of its TICK, with transmissions
 * (ticks with no capture), FIFO overruns and a host that lags, and the
 * frames the tap emits are checked against that function sample by
 * sample. What must hold: every sample lands on the tick it was
 * captured at, no frame spans a gap, nothing is sent twice, and with
 * room to spare nothing is lost; when the tap is lapped, the loss is
 * reported exactly. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/audtap.h"

static int g_pass, g_fail;

static void check(const char *name, int ok)
{
    printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (ok)
        g_pass++;
    else
        g_fail++;
}

#define RING_N 4096u
#define SEAMS 16u
#define T_MAX 400000u

static int16_t g_ring[RING_N];
static volatile audtap_seam_t g_seam[SEAMS];
static volatile uint32_t g_seam_n;
static uint32_t g_seam_off;
static uint32_t g_w;                 /* FIFO write index */
static uint8_t g_captured[T_MAX];    /* 1 = this tick was captured */
static uint8_t g_seen[T_MAX];        /* 1 = the host received this tick */

static int16_t val(uint32_t tick)    /* the "audio": a function of time */
{
    return (int16_t)((int32_t)((tick * 2654435761u) >> 20) - 2048);
}

/* host side */
static int g_room_left, g_frames, g_bad_val, g_dup, g_span;
static long g_lost_reported;
static int g_decim;

static int room(void *ctx)
{
    (void)ctx;
    return g_room_left > 0;
}

static void emit(void *ctx, const uint8_t *p, int len)
{
    uint32_t tick = (uint32_t)p[0] | ((uint32_t)p[1] << 8)
                    | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    int n = p[4], m = (len - AUDTAP_HDR) / 2, k, j;
    (void)ctx;
    g_room_left--;
    g_frames++;
    g_lost_reported += p[6] | (p[7] << 8);
    if (n != g_decim)
        g_bad_val++;
    for (k = 0; k < m; k++) {
        int16_t got = (int16_t)(p[AUDTAP_HDR + 2 * k]
                                | (p[AUDTAP_HDR + 2 * k + 1] << 8));
        int32_t acc = 0, want;
        for (j = 0; j < n; j++) {
            uint32_t tk = tick + (uint32_t)(k * n + j);
            if (tk >= T_MAX || !g_captured[tk]) {
                g_span++;            /* a frame reached into a gap */
                continue;
            }
            if (g_seen[tk])
                g_dup++;
            g_seen[tk] = 1;
            acc += val(tk);
        }
        want = n == 1 ? acc
                      : (acc + (acc >= 0 ? n / 2 : -n / 2)) / n;
        if (got != (int16_t)want)
            g_bad_val++;
    }
}

/* the ISR: one tick; capture unless transmitting or overrunning */
static void isr(uint32_t tick, int capture)
{
    if (!capture)
        return;
    audtap_note(g_seam, SEAMS, &g_seam_n, &g_seam_off, g_w, tick);
    g_ring[g_w & (RING_N - 1)] = val(tick);
    g_w++;
    g_captured[tick] = 1;
}

typedef struct {
    const char *name;
    int decim;
    int tx_every, tx_len;     /* own transmissions: every N ticks, length */
    int ovr_every, ovr_len;   /* FIFO overruns */
    int poll_max;             /* host polls every 1..poll_max ticks */
    int room_max;             /* frames per poll: 1..room_max */
    int stall_at, stall_len;  /* one long host stall (ticks) */
    int on_at;                /* tap switched on at this tick */
} tap_case_t;

static void run(const tap_case_t *c, long *lost_ticks, long *covered,
                long *capt_after_on)
{
    static audtap_t t;
    uint32_t tick, next_poll = 0, last_tick = 0;
    long i;

    memset(g_captured, 0, sizeof(g_captured));
    memset(g_seen, 0, sizeof(g_seen));
    memset((void *)g_seam, 0, sizeof(g_seam));
    g_seam_n = 0;
    g_seam_off = 0;
    g_w = 0;
    g_frames = g_bad_val = g_dup = g_span = 0;
    g_lost_reported = 0;
    g_decim = c->decim;
    srand(12345);
    audtap_init(&t, g_ring, RING_N, g_seam, SEAMS);

    for (tick = 0; tick < T_MAX - 1000; tick++) {
        int tx = c->tx_every && (int)(tick % (uint32_t)c->tx_every)
                                    < c->tx_len;
        int ovr = c->ovr_every && (int)((tick + 777) % (uint32_t)c->ovr_every)
                                      < c->ovr_len;
        isr(tick + 1000, !tx && !ovr);   /* ticks start at 1000: off != 0 */
        last_tick = tick + 1000;
        if (tick >= next_poll
            && !(c->stall_len && tick >= (uint32_t)c->stall_at
                 && tick < (uint32_t)(c->stall_at + c->stall_len))) {
            uint32_t w = g_w, seams = g_seam_n;
            g_room_left = 1 + rand() % c->room_max;
            (void)audtap_poll(&t, tick >= (uint32_t)c->on_at ? c->decim : 0,
                              w, seams, room, emit, 0);
            next_poll = tick + 1 + (uint32_t)(rand() % c->poll_max);
        }
    }
    (void)last_tick;
    /* captured ticks after switch-on that the host never got */
    *lost_ticks = 0;
    *covered = 0;
    *capt_after_on = 0;
    /* from the first poll that can have seen the switch-on, to before the
     * last (still partial) frame */
    for (i = 1000 + c->on_at + c->poll_max; i < (long)T_MAX - 4000; i++) {
        if (!g_captured[i])
            continue;
        (*capt_after_on)++;
        if (g_seen[i])
            (*covered)++;
        else
            (*lost_ticks)++;
    }
}

int main(void)
{
    static const tap_case_t ample[] = {
        { "N=1, quiet wire, host keeps up", 1, 0, 0, 0, 0, 200, 4, 0, 0, 0 },
        { "N=1, own transmissions every 1.5 s", 1, 18000, 9000, 0, 0, 200, 4,
          0, 0, 0 },
        { "N=1, transmissions + FIFO overruns", 1, 24000, 6000, 5000, 3, 200,
          4, 0, 0, 0 },
        { "N=3, transmissions + overruns", 3, 24000, 6000, 5000, 3, 200, 4,
          0, 0, 0 },
        { "N=1, switched on mid-run", 1, 24000, 6000, 0, 0, 200, 4, 0, 0,
          50001 },
    };
    long lost, cov, capt;
    int k;

    for (k = 0; k < (int)(sizeof(ample) / sizeof(ample[0])); k++) {
        char name[160];
        run(&ample[k], &lost, &cov, &capt);
        snprintf(name, sizeof(name),
                 "%s: %d frames, every sample on its tick, no frame spans a "
                 "gap, nothing twice", ample[k].name, g_frames);
        check(name, g_frames > 100 && g_bad_val == 0 && g_span == 0
                    && g_dup == 0);
        /* with room to spare N=1 delivers every captured sample (a frame
         * cut by a seam goes out short); N>1 also skips the sub-N
         * remainder in front of each seam */
        snprintf(name, sizeof(name),
                 "%s: %ld of %ld captured samples delivered, none reported "
                 "lost", ample[k].name, cov, capt);
        check(name, g_lost_reported == 0
                    && (ample[k].decim == 1 ? lost == 0
                                            : lost <= capt / 100));
    }

    /* a host that stalls for 1.5 rings: the tap is lapped, skips ahead,
     * and says exactly how much it skipped */
    {
        tap_case_t c = { "N=1, host stalls 6000 ticks (ring 4096)", 1, 0, 0,
                         0, 0, 200, 4, 100000, 6000, 0 };
        run(&c, &lost, &cov, &capt);
        check("lapped tap: samples still land on their ticks, none twice",
              g_bad_val == 0 && g_span == 0 && g_dup == 0);
        check("lapped tap: it reports exactly the samples it skipped",
              lost > 0 && g_lost_reported == lost);
        printf("  lapped: %ld samples skipped, %ld reported\n", lost,
               g_lost_reported);
    }

    /* a host with no room most of the time: the tap waits, it does not
     * shed, so nothing is lost while it stays within one ring */
    {
        tap_case_t c = { "N=1, one frame per poll, polls every 1..300", 1,
                         24000, 6000, 0, 0, 300, 1, 0, 0, 0 };
        run(&c, &lost, &cov, &capt);
        check("starved tap (1 frame per poll): waits instead of shedding, "
              "nothing lost", g_bad_val == 0 && g_span == 0 && g_dup == 0
                              && lost == 0 && g_lost_reported == 0);
    }

    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
