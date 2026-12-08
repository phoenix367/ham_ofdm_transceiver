/* Link-layer validation: LC-word golden vectors, controller parity against
 * a Python-recorded op trace, and a full two-station simplex session over
 * the C fixed PHY (virtual time, deterministic channel). */
#include <stdio.h>
#include <string.h>

#include "../src/link.h"
#include "../src/station.h"
#include "../src/packets.h"
#include "../src/tx.h"
#include "../src/rx_demod.h"
#include "../src/rom_link.h"
#include "../src/usb_modem.h"
#include "../src/usb_proto.h"
#include "test_vectors.h"

static int g_pass, g_fail;

static void check(const char *name, int ok)
{
    printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (ok)
        g_pass++;
    else
        g_fail++;
}

/* Every frame any station in this suite builds, hashed (FNV-1a over the
 * packet bits, type, rung and the header's transmit address). Printed at
 * the end: a refactor that must not change behaviour keeps it identical.
 * Not asserted, because a deliberate protocol change moves it. */
static uint32_t g_fhash = 2166136261u;
static long g_fcount;

static void fh_byte(uint32_t v)
{
    g_fhash = (g_fhash ^ (v & 0xFFu)) * 16777619u;
}

static void fh(const uint8_t *bits, int n, int typ, int rung)
{
    int i;
    fh_byte((uint32_t)n); fh_byte((uint32_t)n >> 8);
    fh_byte((uint32_t)typ); fh_byte((uint32_t)rung);
    for (i = 0; i < n; i++)
        fh_byte(bits[i]);
    g_fcount++;
}

/* ---------------- LC word ---------------- */

static void test_lc(void)
{
    lc_word_t lc;
    int ok = 1;
#define LC_CASE(I)                                                          \
    do {                                                                    \
        lc_unpack((uint32_t)LC_PACKED[I], &lc);                             \
        if (lc_pack(&lc) != (uint32_t)LC_PACKED[I] || lc.seq != LC##I##_SEQ \
            || lc.ack != LC##I##_ACK || lc.req_rung != LC##I##_RUNG        \
            || lc.flags != LC##I##_FLAGS || lc.snr_db != LC##I##_SNR       \
            || lc.freq_corr_hz != LC##I##_FREQ)                            \
            ok = 0;                                                        \
    } while (0)
    LC_CASE(0); LC_CASE(1); LC_CASE(2); LC_CASE(3); LC_CASE(4);
    LC_CASE(5);
    check("lc word pack/unpack (incl. half-even rounding)", ok);
    /* the two ends of the "no measurement" code, which the cases above
     * only cover as data: a real report near the floor must never be
     * mistaken for an absent one, in either direction */
    {
        lc_word_t a, b;
        memset(&a, 0, sizeof(a));
        a.snr_db = LC_SNR_NONE;
        lc_unpack(lc_pack(&a), &b);
        check("no-measurement packs to code 0 and comes back as none",
              ((lc_pack(&a) >> 8) & 15) == 0 && LC_SNR_IS_NONE(b.snr_db));
        a.snr_db = -30.0;                    /* real, below the field */
        lc_unpack(lc_pack(&a), &b);
        check("a real report below the floor clamps to -22, not to none",
              ((lc_pack(&a) >> 8) & 15) == 1 && b.snr_db == -22.0);
    }
}

/* ---------------- controller parity ---------------- */

static void test_ctl(void)
{
    link_ctl_t c;
    lc_word_t lc;
    int i, ok = 1;
    ctl_init(&c);
    for (i = 0; i < CTL_OPS_N; i++) {
        int got = -12345;
        switch (CTL_OP[i]) {
        case 0:
            memset(&lc, 0, sizeof(lc));
            lc.req_rung = CTL_B[i];
            lc.snr_db = CTL_C[i];
            ctl_on_rx_frame(&c, CTL_A[i], &lc, CTL_T[i]);
            continue;
        case 1: got = ctl_rx_request(&c, CTL_T[i]); break;
        case 2: got = ctl_tx_rung(&c, CTL_T[i]); break;
        case 3: ctl_on_timeout(&c); continue;
        case 4: ctl_on_ack(&c); continue;
        case 5: ctl_note_outcome(&c, (int)CTL_A[i], CTL_B[i]); continue;
        case 6: {
            double s = ctl_filtered_snr(&c, CTL_T[i]) * 1000.0;
            got = (int)(s >= 0 ? s + 0.5 : s - 0.5);
            break;
        }
        case 7: got = ctl_tx_rung_for_class(&c, CTL_T[i], QOS_CONTROL); break;
        }
        if (got != CTL_WANT[i]) {
            printf("  ctl op %d (code %d): got %d want %d\n", i, CTL_OP[i],
                   got, CTL_WANT[i]);
            ok = 0;
        }
    }
    check("controller parity trace vs python", ok);
}

/* ------- burst timeout forgiveness (first ack miss is not a loss) ------ */

static int stub_build(void *ctx, const uint8_t *bits, int n, int typ,
                      int rung, int16_t *out, int out_cap)
{
    fh(bits, n, typ, rung);
    (void)ctx; (void)bits; (void)n; (void)typ; (void)rung; (void)out;
    (void)out_cap;
    return 1000; /* pretend a 1000-sample frame went out */
}

static void test_burst_forgiveness(void)
{
    static station_t C;
    static int16_t air[2000];
    station_phy_t phy = { 0, stub_build, 0, 0, 0 };
    static uint8_t bulk[250];
    lc_word_t lc;
    double t = 100.0;
    int sent = 0, guard;

    station_init(&C, &phy, 3);
    C.caps_disabled = 1;              /* not what this test is about */
    C.burst_window = 8;

    /* prime the controller: peer reports +6 dB and requests rung 11 */
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 11;
    lc.snr_db = 6.0;
    ctl_on_rx_frame(&C.ctl, 6.0, &lc, t);

    station_submit(&C, bulk, 250, QOS_BULK);
    /* drain the window: frames until one requests the ack */
    for (guard = 0; guard < 20 && !C.expects_reply; guard++) {
        int n = station_poll_tx(&C, t, 0, air, 2000);
        if (n > 0) {
            sent++;
            station_on_tx_end(&C, t + 0.1);
            t += 0.2;
        } else {
            t += 0.5;
        }
    }
    check("burst window sent, ack requested",
          C.btx.active && C.expects_reply && sent >= 1);

    /* let the ack window expire: first miss must NOT count as a loss */
    t = C.await_until + 0.1;
    station_poll_tx(&C, t, 0, air, 2000);
    check("first ack miss forgiven (no controller loss)",
          C.ctl.consecutive_losses == 0 && C.btx.miss == 1
          && C.stats.timeouts == 1);

    /* probe goes out and its miss DOES count */
    for (guard = 0; guard < 20; guard++) {
        int n = station_poll_tx(&C, t, 0, air, 2000);
        if (n > 0) {
            station_on_tx_end(&C, t + 0.1);
            break;
        }
        t += 1.0;
    }
    t = C.await_until + 0.1;
    station_poll_tx(&C, t, 0, air, 2000);
    check("second miss counts as a real loss",
          C.ctl.consecutive_losses == 1 && C.btx.miss == 2);
}

/* ------------- extended (255-byte) frame TX -> RX loopback ------------- */

static int16_t g_ext_air[600000];
static uint32_t g_nlcg; /* defined below with the session harness */
static int16_t nz(void);

static void test_ext_frame(void)
{
    static uint8_t payload[255], pkt_bits[2600], rx_bits[2600];
    rxd_t r;
    rxd_header_t h;
    int k, n, pkt_n, start, ok;
    int64_t cfo;

    for (k = 0; k < 255; k++)
        payload[k] = (uint8_t)(k * 13 + 7);
    pkt_n = data_encode(0x5A5A5, payload, 255, pkt_bits);
    check("ext packet is 2076 bits", pkt_n == 36 + 8 * 255);

    n = tx_build_frame(MODE_NORMAL, pkt_bits, pkt_n, PKT_TYP_EXT_DATA,
                       MOD_QPSK, CC_R12, g_ext_air);
    check("ext frame builds", n > 0);

    /* lead-in/out noise as in the session test */
    for (k = n - 1; k >= 0; k--)
        g_ext_air[700 + k] = g_ext_air[k];
    g_nlcg = 777;
    for (k = 0; k < 700; k++)
        g_ext_air[k] = nz();
    for (k = 0; k < 700; k++)
        g_ext_air[700 + n + k] = nz();

    rxd_init(&r, MODE_NORMAL);
    ok = rxd_receive(&r, g_ext_air, n + 1400, &h, rx_bits, &start, &cfo)
         == 0;
    check("ext frame decodes", ok);
    check("ext header: typ=EXT len=255 bytes",
          ok && h.typ == PKT_TYP_EXT_DATA && h.len == 255);
    check("ext frame payload bit-exact",
          ok && memcmp(rx_bits, pkt_bits, (size_t)pkt_n) == 0);

    /* LDPC + EXT is rejected at build time */
    check("ext + LDPC rejected",
          tx_build_frame_ex(MODE_NORMAL, pkt_bits, pkt_n, PKT_TYP_EXT_DATA,
                            MOD_QPSK, CC_R12, 1, g_ext_air) < 0);
}

/* ------------- oscillator fine-tune endpoint (AFC actuator) ------------ */

static double g_lo_hz; /* the simulated VCTCXO: accumulates relative trims */

static void lo_trim_stub(void *ctx, double hz)
{
    (void)ctx;
    g_lo_hz += hz;
}

static void test_freq_trim(void)
{
    static station_t C;
    station_phy_t phy = { 0, 0, 0, 0, 0 }; /* on_decoded never touches the PHY */
    static uint8_t pkt[128];
    lc_word_t lc;
    int pkt_n;
    uint8_t one = 0;
    double d;

    station_init(&C, &phy, 1);
    g_lo_hz = 0.0;
    station_set_freq_trim(&C, lo_trim_stub, 0, 10.0, 0);

    d = station_freq_trim(&C, 7.0);
    check("manual trim applied", d == 7.0 && g_lo_hz == 7.0);
    d = station_freq_trim(&C, 7.0);
    check("manual trim clamped at the budget",
          d == 3.0 && station_freq_trim_total(&C) == 10.0);
    d = station_freq_trim(&C, -25.0);
    check("manual trim clamped low side",
          d == -20.0 && station_freq_trim_total(&C) == -10.0
          && g_lo_hz == -10.0);

    /* peer requests +40 Hz via the LC word -> AFC nets gain*40 = +20 */
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.snr_db = 5.0;
    lc.freq_corr_hz = 40.0; /* multiple of FREQ_STEP_HZ: survives packing */
    pkt_n = data_encode(lc_pack(&lc), &one, 1, pkt);
    station_on_decoded(&C, pkt, pkt_n, 5.0, 0.0, 0, 1.0);
    check("AFC netting drives the actuator",
          station_freq_trim_total(&C) == 10.0 && g_lo_hz == 10.0
          && C.stats.afc_trims == 1);

    /* an anchor station ignores peer requests but obeys the operator */
    station_set_freq_trim(&C, lo_trim_stub, 0, 10.0, 1);
    station_on_decoded(&C, pkt, pkt_n, 5.0, 0.0, 0, 2.0);
    check("anchor ignores peer trim requests",
          station_freq_trim_total(&C) == 0.0 && C.stats.afc_trims == 1);
    d = station_freq_trim(&C, -4.0);
    check("anchor still accepts manual trim",
          d == -4.0 && station_freq_trim_total(&C) == -4.0);
}

/* ---------------- two-station session over the C fixed PHY -------------- */

static uint8_t g_rx_bits[2600];

static int phy_build(void *ctx, const uint8_t *bits, int n, int typ,
                     int rung, int16_t *out, int out_cap)
{
    fh(bits, n, typ, rung);
    (void)ctx;
    if (tx_frame_len(ladder_mode(rung), n, ladder_mod(rung),
                     ladder_spd(rung)) > out_cap)
        return -1;
    return tx_build_frame(ladder_mode(rung), bits, n, typ,
                          ladder_mod(rung), ladder_spd(rung), out);
}

static int phy_receive(void *ctx, const int16_t *s, int n, uint8_t *pkt_bits,
                       int *pkt_bits_n, double *snr_db, double *cfo_hz,
                       int *harq_combined, const int64_t *prev_llrs,
                       int prev_n, int64_t *llrs_out, int *llrs_n)
{
    int m;
    (void)ctx;
    (void)prev_llrs;
    (void)prev_n;
    (void)llrs_out;
    if (llrs_n)
        *llrs_n = 0;
    for (m = 0; m < 3; m++) { /* try modes in turn, as demod_frame_auto */
        rxd_t r;
        rxd_header_t h;
        int start;
        int64_t cfo;
        rxd_init(&r, (link_mode_t)m);
        if (rxd_receive(&r, s, n, &h, g_rx_bits, &start, &cfo) == 0) {
            int nb = PKT_BITS_FROM_HDR(h.typ, h.len);
            memcpy(pkt_bits, g_rx_bits, (size_t)nb);
            *pkt_bits_n = nb;
            *snr_db = r.last_snr_db;
            *cfo_hz = (double)cfo * 12000.0 / 4294967296.0;
            *harq_combined = 0;
            return 0;
        }
    }
    return -1;
}

static int phy_build_burst(void *ctx, const uint8_t *blocks, int pkt_n,
                           int n_blocks, int typ, int rung, int resync_every,
                           int16_t *out, int out_cap)
{
    fh(blocks, pkt_n * n_blocks, typ, rung);
    (void)ctx;
    if (tx_burst_len(ladder_mode(rung), pkt_n, ladder_mod(rung),
                     ladder_spd(rung), n_blocks, resync_every) > out_cap)
        return -1;
    return tx_build_burst(ladder_mode(rung), blocks, pkt_n, n_blocks, typ,
                          ladder_mod(rung), ladder_spd(rung), resync_every,
                          out);
}

static int phy_receive_burst(void *ctx, const int16_t *s, int n,
                             int max_blocks, int resync_every,
                             uint8_t *pkt_bits, int *pkt_bits_n, int *ok,
                             double *snr_db, double *cfo_hz)
{
    static uint8_t bits[BURST_STREAM_MAX * 2600];
    int m;
    (void)ctx;
    for (m = 0; m < 3; m++) {
        rxd_t r;
        rxd_header_t h;
        int start, nres, got, k, nb;
        int64_t cfo;
        rxd_init(&r, (link_mode_t)m);
        got = rxd_receive_burst(&r, s, n, max_blocks, resync_every, &h, bits,
                                ok, &start, &cfo, &nres);
        if (got < 0)
            continue;
        nb = PKT_BITS_FROM_HDR(h.typ, h.len);
        for (k = 0; k < max_blocks; k++)
            memcpy(pkt_bits + (size_t)k * 2600, bits + (size_t)k * nb,
                   (size_t)nb);
        *pkt_bits_n = nb;
        *snr_db = r.last_snr_db;
        *cfo_hz = (double)cfo * 12000.0 / 4294967296.0;
        return max_blocks;
    }
    return -1;
}

static int16_t g_air[600000], g_rxbuf[600000];
static uint32_t g_nlcg = 5555;

static int16_t nz(void)
{
    g_nlcg = g_nlcg * 1103515245u + 12345u;
    return (int16_t)((int)((g_nlcg >> 16) % 200u) - 100);
}

static void test_session(void)
{
    static station_t A, B;
    station_phy_t phy = { 0, phy_build, phy_receive, phy_build_burst, phy_receive_burst };
    static const uint8_t msg_cq[] = "CQ DE R9FEU";
    static uint8_t msg_bulk[96];
    static const uint8_t msg_reply[] = "R R TNX DE UB1ABC 73";
    station_t *owner = 0;
    double t = 0.0, tx_end = 0.0;
    int air_n = 0, k, b_submitted = 0, ok;

    for (k = 0; k < 96; k++)
        msg_bulk[k] = (uint8_t)(k * 7 + 1);

    station_init(&A, &phy, 111);
    station_init(&B, &phy, 222);
    station_submit(&A, msg_cq, (int)sizeof(msg_cq) - 1, QOS_CONTROL);
    station_submit(&A, msg_bulk, 96, QOS_BULK);

    while (t < 1200.0) {
        if (owner && t >= tx_end) {
            station_t *peer = owner == &A ? &B : &A;
            station_on_tx_end(owner, tx_end);
            /* deliver with lead-in/out noise, as a real channel would (the
             * Hilbert transient must not chew the preamble head) */
            for (k = 0; k < 700; k++)
                g_rxbuf[k] = nz();
            for (k = 0; k < air_n; k++)
                g_rxbuf[700 + k] = (int16_t)(g_air[k] + nz());
            for (k = 0; k < 700; k++)
                g_rxbuf[700 + air_n + k] = nz();
            station_rx_frame(peer, g_rxbuf, air_n + 1400, tx_end);
            owner = 0;
            if (!b_submitted && B.delivered_n >= 2) {
                station_submit(&B, msg_reply, (int)sizeof(msg_reply) - 1,
                               QOS_INTERACTIVE);
                b_submitted = 1;
            }
        }
        if (!owner) {
            station_t *st = ((int)(t * 10) & 1) ? &A : &B;
            station_t *other = st == &A ? &B : &A;
            int n = station_poll_tx(st, t, 0, g_air, 600000);
            if (!n)
                n = station_poll_tx(other, t, 0, g_air, 600000),
                st = other;
            if (n > 0) {
                owner = st;
                air_n = n;
                tx_end = t + (double)n / 12000.0;
            }
        }
        if (!owner && !station_has_traffic(&A) && !station_has_traffic(&B)
            && B.delivered_n >= 2 && A.delivered_n >= 1)
            break;
        t += 0.1;
    }

    ok = B.delivered_n == 2 && A.delivered_n == 1
         && B.delivered_len[0] == (int)sizeof(msg_cq) - 1
         && memcmp(station_delivered(&B, 0), msg_cq, sizeof(msg_cq) - 1) == 0
         && B.delivered_len[1] == 96
         && memcmp(station_delivered(&B, 1), msg_bulk, 96) == 0
         && A.delivered_len[0] == (int)sizeof(msg_reply) - 1
         && memcmp(station_delivered(&A, 0), msg_reply, sizeof(msg_reply) - 1) == 0;
    check("two-station session: all messages bit-exact", ok);
    check("rate ladder climbed off the EXTREME bootstrap",
          A.stats.last_rung > 0 && B.stats.last_rung > 0);
    printf("  session: %.1f virtual s, A tx %d rx %d (last rung %d), "
           "B tx %d rx %d (last rung %d)\n",
           t, A.stats.tx_frames, A.stats.rx_frames, A.stats.last_rung,
           B.stats.tx_frames, B.stats.rx_frames, B.stats.last_rung);
    if (!ok)
        printf("  delivered: B %d msgs, A %d msgs\n", B.delivered_n,
               A.delivered_n);

    /* phase 2: burst (selective-repeat) bulk transfer on the adapted link */
    {
        static uint8_t big[250];
        int tx0 = A.stats.tx_frames + B.stats.tx_frames;
        /* legacy = stop-and-wait with 25-byte fragments */
        int nleg = (250 + BURST_FRAG_SIZE - 1) / BURST_FRAG_SIZE;
        int deliv0 = B.delivered_n;
        double t0 = t;
        for (k = 0; k < 250; k++)
            big[k] = (uint8_t)(k * 31 + 5);
        A.burst_window = 8;
        B.burst_window = 8;
        station_submit(&A, big, 250, QOS_BULK);
        while (t < t0 + 900.0) {
            if (owner && t >= tx_end) {
                station_t *peer = owner == &A ? &B : &A;
                station_on_tx_end(owner, tx_end);
                for (k = 0; k < 700; k++)
                    g_rxbuf[k] = nz();
                for (k = 0; k < air_n; k++)
                    g_rxbuf[700 + k] = (int16_t)(g_air[k] + nz());
                for (k = 0; k < 700; k++)
                    g_rxbuf[700 + air_n + k] = nz();
                station_rx_frame(peer, g_rxbuf, air_n + 1400, tx_end);
                owner = 0;
            }
            if (!owner) {
                station_t *st = ((int)(t * 10) & 1) ? &A : &B;
                station_t *other = st == &A ? &B : &A;
                int n = station_poll_tx(st, t, 0, g_air, 600000);
                if (!n)
                    n = station_poll_tx(other, t, 0, g_air, 600000),
                    st = other;
                if (n > 0) {
                    owner = st;
                    air_n = n;
                    tx_end = t + (double)n / 12000.0;
                }
            }
            if (!owner && B.delivered_n > deliv0 && !station_has_traffic(&A))
                break;
            t += 0.1;
        }
        ok = B.delivered_n == deliv0 + 1
             && B.delivered_len[deliv0] == 250
             && memcmp(station_delivered(&B, deliv0), big, 250) == 0;
        check("burst transfer: 250 bytes bit-exact", ok);
        {
            int used = A.stats.tx_frames + B.stats.tx_frames - tx0;
            int fs = A.btx.frag_size;
            /* legacy stop-and-wait would need 2 frames per 25-byte chunk */
            check("burst efficiency: fewer frames than stop-and-wait",
                  ok && used < 2 * nleg - 4);
            printf("  burst: 250 B as %d-byte EXT fragments in %d frames "
                   "(legacy would be ~%d), %.1f virtual s\n", fs, used,
                   2 * nleg, t - t0);
        }
    }
}

/* ---------------- streamed bursts + the fallback path ------------------- */

/* run the two stations against each other until B has a new delivery or
 * the clock runs out; returns the frames put on air */
static station_t *g_eaves;  /* a third station that hears every frame */

static int pump(station_t *A, station_t *B, double *tp, double limit,
                int deliv0)
{
    station_t *owner = 0;
    double t = *tp, tx_end = 0.0;
    int air_n = 0, k, frames = 0;

    while (t < limit) {
        if (owner && t >= tx_end) {
            station_t *peer = owner == A ? B : A;
            station_on_tx_end(owner, tx_end);
            for (k = 0; k < 700; k++)
                g_rxbuf[k] = nz();
            for (k = 0; k < air_n; k++)
                g_rxbuf[700 + k] = (int16_t)(g_air[k] + nz());
            for (k = 0; k < 700; k++)
                g_rxbuf[700 + air_n + k] = nz();
            /* the receive address is a process-wide global (packets.c):
             * set it to the receiving station's id before each decode */
            packets_set_rx_addr(peer->my_id);
            station_rx_frame(peer, g_rxbuf, air_n + 1400, tx_end);
            if (g_eaves) {
                packets_set_rx_addr(g_eaves->my_id);
                station_rx_frame(g_eaves, g_rxbuf, air_n + 1400, tx_end);
            }
            owner = 0;
        }
        if (!owner) {
            station_t *st = ((int)(t * 10) & 1) ? A : B;
            station_t *other = st == A ? B : A;
            int n = station_poll_tx(st, t, 0, g_air, 600000);
            if (!n)
                n = station_poll_tx(other, t, 0, g_air, 600000), st = other;
            if (n > 0) {
                owner = st;
                air_n = n;
                tx_end = t + (double)n / 12000.0;
                frames++;
            }
        }
        if (!owner && B->delivered_n > deliv0 && !station_has_traffic(A))
            break;
        t += 0.1;
    }
    *tp = t;
    return frames;
}

/* one 250-byte transfer at a mid rung (25-byte fragments -> 10 of them,
 * all full size). peer_streams=0 gives the receiver no burst decoder,
 * which is the fallback case: the transfer must still complete. */
static void stream_case(const char *name, int peer_streams, int *frames_out,
                        int *stream_off_out)
{
    static station_t A, B;
    station_phy_t pa = { 0, phy_build, phy_receive, phy_build_burst,
                         phy_receive_burst };
    station_phy_t pb = { 0, phy_build, phy_receive, phy_build_burst,
                         phy_receive_burst };
    static uint8_t big[250];
    lc_word_t lc;
    double t = 100.0;
    int k, frames, ok;

    if (!peer_streams)
        pb.receive_burst = 0;
    for (k = 0; k < 250; k++)
        big[k] = (uint8_t)(k * 31 + 5);

    station_init(&A, &pa, 4242);
    station_init(&B, &pb, 2424);
    A.burst_window = 8;
    B.burst_window = 8;
    A.burst_stream = 1;
    B.burst_stream = 1;

    /* prime both controllers at a mid rung so fragments are 25 bytes */
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 5;
    lc.snr_db = -4.0;
    ctl_on_rx_frame(&A.ctl, -4.0, &lc, t);
    ctl_on_rx_frame(&B.ctl, -4.0, &lc, t);

    station_submit(&A, big, 250, QOS_BULK);
    frames = pump(&A, &B, &t, 3000.0, 0);

    ok = B.delivered_n >= 1 && B.delivered_len[0] == 250
         && memcmp(station_delivered(&B, 0), big, 250) == 0;
    check(name, ok);
    printf("  %s: %d frames on air, frag %d B, stream_ok=%d\n", name, frames,
           A.btx.frag_size, A.btx.stream_ok);
    if (frames_out)
        *frames_out = frames;
    if (stream_off_out)
        *stream_off_out = !A.btx.stream_ok;
}

static void test_burst_stream(void)
{
    int streamed = 0, fallback = 0, off_when_streaming = 0, off_on_fallback = 0;

    stream_case("streamed burst: 250 bytes bit-exact", 1, &streamed,
                &off_when_streaming);
    stream_case("fallback (the peer's walk fails after block 0): 250 "
                "bytes bit-exact", 0, &fallback, &off_on_fallback);

    check("streaming needs fewer transmissions than per-frame bursts",
          streamed < fallback);
    check("a stream the peer's walk cannot follow turns streaming off "
          "for the transfer", off_on_fallback);
    printf("  streamed %d transmissions vs %d after fallback\n", streamed,
           fallback);
}

/* ---------------- capability handshake ---------------- */

/* run one 250-byte bulk transfer A -> B with the given caps masks and
 * report what each side learned */
/* codecs for the next caps_case(); station_init() clears the station, so
 * a caller cannot set my_codecs before the call */
static int g_case_codecs_a, g_case_codecs_b;
static const char *g_case_call_a, *g_case_qth_a;   /* test_caps_ident */
/* A's timeouts in a caps_case run (charged to the ladder, and not) and
 * the streamed windows it sent */
static int g_case_to_charged, g_case_to_forgiven, g_case_streams;
static void case_diag(void *ctx, int ev, int a, int b, int c, int d,
                      double t)
{
    (void)ctx; (void)a; (void)b; (void)d; (void)t;
    if (ev == ST_EV_TIMEOUT && c == 0)
        g_case_to_charged++;
    else if (ev == ST_EV_TIMEOUT)
        g_case_to_forgiven++;
    else if (ev == ST_EV_BURST_STREAM)
        g_case_streams++;
}

static void caps_case(int a_caps, int b_caps, int b_answers,
                      station_t *A, station_t *B, int *frames_out)
{
    station_phy_t pa = { 0, phy_build, phy_receive, phy_build_burst,
                         phy_receive_burst };
    station_phy_t pb = pa;
    static uint8_t big[250];
    lc_word_t lc;
    double t = 100.0;
    int k;

    for (k = 0; k < 250; k++)
        big[k] = (uint8_t)(k * 31 + 5);
    station_init(A, &pa, 4242);
    station_init(B, &pb, 2424);
    A->burst_window = B->burst_window = 8;
    A->burst_stream = B->burst_stream = 1;
    A->my_caps = a_caps;
    B->my_caps = b_caps;
    /* station_init() zeroed the station, so these are set HERE and not
     * by the caller before the call */
    A->my_codecs = g_case_codecs_a;
    B->my_codecs = g_case_codecs_b;
    if (g_case_call_a)
        station_set_ident(A, g_case_call_a, g_case_qth_a);
    B->fw_ver = 0x0201;
    B->caps_disabled = !b_answers;    /* its record replies all lost */
    g_case_to_charged = g_case_to_forgiven = g_case_streams = 0;
    station_set_diag(A, case_diag, 0);

    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 5;
    lc.snr_db = -4.0;
    ctl_on_rx_frame(&A->ctl, -4.0, &lc, t);
    ctl_on_rx_frame(&B->ctl, -4.0, &lc, t);

    station_submit(A, big, 250, QOS_BULK);
    *frames_out = pump(A, B, &t, 3000.0, 0);
    check("caps: the transfer completes",
          B->delivered_n >= 1 && B->delivered_len[0] == 250
          && memcmp(station_delivered(B, 0), big, 250) == 0);
}

/* A capability kick that no probe will honour must not keep the
 * transmitter running. Found on the stand: 117 frames in 108 seconds
 * with nothing attached to either board -- an ack-only frame every air
 * time, forever, because the kick survived a caps_probe_wanted() that
 * declines on its first line for a peer already known. */
/* The burst state must not outlive the message it is sending.
 * msg_data() used to return pool[-1] for a released slot and the burst
 * paths memcpy'd it into a packet -- an out-of-bounds read that went on
 * the air (ASan-reproduced from ordinary traffic: a data frame, an ack,
 * a partial bitmap). */
static void test_burst_outlives_message(void)
{
    station_phy_t p = { 0, phy_build, phy_receive, phy_build_burst,
                        phy_receive_burst };
    static station_t S;
    static int16_t out[600000];
    static uint8_t msg[250];
    int i, n;
    double t = 100.0;

    for (i = 0; i < (int)sizeof(msg); i++)
        msg[i] = (uint8_t)i;

    /* abort while a burst is engaged: every field must go, not just
     * .active -- burst_stream_ready() does not test .active */
    station_init(&S, &p, 31337);
    S.caps_disabled = 1;          /* drive this station by hand: a
                                   * stranger peer would get a probe
                                   * before any burst */
    S.burst_window = 8;
    S.burst_stream = 1;
    S.ctl.peer_req = 10;
    S.ctl.peer_report_db = 20.0;
    S.ctl.peer_req_time = t;
    station_submit(&S, msg, (int)sizeof(msg), QOS_BULK);
    n = station_poll_tx(&S, t, 0, out, (int)(sizeof(out) / sizeof(out[0])));
    check("a burst engages", n > 0 && S.btx.active && S.btx.window_left >= 0);
    check("and the engaged window is recorded as a statistic",
          S.stats.last_burst_win > 0);
    station_abort_bulk(&S);
    check("abort drops the WHOLE burst state, not just the flag",
          !S.btx.active && S.btx.window_left == 0 && !S.btx.stream_ok);
    check("abort also drops the fragment pointing at the freed message",
          !S.pending.active);
    check("and the message's slot went back", S.cur_bulk.slot < 0
          && S.pool_used == 0);

    /* a released message under an engaged burst must produce silence,
     * not a read from pool[-1] */
    station_init(&S, &p, 31337);
    S.caps_disabled = 1;
    S.burst_window = 8;
    S.ctl.peer_req = 10;
    S.ctl.peer_report_db = 20.0;
    S.ctl.peer_req_time = t;
    station_submit(&S, msg, (int)sizeof(msg), QOS_BULK);
    station_poll_tx(&S, t, 0, out, (int)(sizeof(out) / sizeof(out[0])));
    msg_release_for_test(&S);          /* what the legacy ack path does */
    S.btx.window_left = S.btx.win;     /* what a partial bitmap does */
    n = station_poll_tx(&S, t + 1.0, 0, out,
                        (int)(sizeof(out) / sizeof(out[0])));
    check("a burst whose message was released transmits nothing", n == 0);
    check("and disengages rather than trying again", !S.btx.active);
}

/* Every frame carries an ack. The CAPS / BURST_ACK / BURST_DATA
 * branches used to return before the ARQ retire, so an ack riding on
 * one of them was discarded -- while the sender had already cleared its
 * own reply_due and believed it had answered. */
/* A completed message that cannot be stored must not be acknowledged
 * as delivered: the sender can never detect that failure. The burst
 * path gives the fragment back so the bitmap tells the truth. */
static void test_full_store_does_not_lie(void)
{
    static station_t A, B;
    static uint8_t msg[120];
    int i, frames;
    double t = 100.0;

    for (i = 0; i < (int)sizeof(msg); i++)
        msg[i] = (uint8_t)(i * 7 + 1);

    caps_case(CAP_STREAM | CAP_EXT | CAP_LDPC | CAP_BURST,
              CAP_STREAM | CAP_EXT | CAP_LDPC | CAP_BURST, 1, &A, &B,
              &frames);
    /* fill B's delivered log so the next completion cannot be stored */
    B.delivered_n = ST_DELIVERED_MAX;
    station_submit(&A, msg, (int)sizeof(msg), QOS_BULK);
    pump(&A, &B, &t, 600.0, 0);
    check("a completed transfer the receiver cannot store is NOT marked "
          "done", !B.brx.done);
    check("and the sender still holds the message rather than believing "
          "it arrived", A.cur_bulk.active || A.qcount[QOS_BULK] > 0);
}

static void test_ack_on_any_frame(void)
{
    station_phy_t p = { 0, phy_build, phy_receive, phy_build_burst,
                        phy_receive_burst };
    static station_t S;
    static int16_t out[600000];
    static uint8_t bits[2600];
    lc_word_t lc;
    double t = 100.0;
    int n, flags[] = { FLAG_CAPS, FLAG_BURST_ACK, FLAG_BURST_DATA, 0 };
    int k, ok = 1;

    for (k = 0; flags[k] != 0 || k == 3; k++) {
        station_init(&S, &p, 4242);
        S.caps_disabled = 1;
        S.ctl.peer_req = 10;
        S.ctl.peer_report_db = 20.0;
        S.ctl.peer_req_time = t;
        station_submit(&S, (const uint8_t *)"hello", 5, QOS_INTERACTIVE);
        n = station_poll_tx(&S, t, 0, out,
                            (int)(sizeof(out) / sizeof(out[0])));
        if (n <= 0 || !S.pending.active) {
            ok = 0;
            break;
        }
        /* a frame of this class, carrying an ack for what we just sent */
        memset(&lc, 0, sizeof(lc));
        lc.seq = 2;
        lc.ack = S.pending.seq;
        lc.snr_db = 10.0;
        lc.flags = flags[k];
        memset(bits, 0, sizeof(bits));
        {
            uint32_t v = lc_pack(&lc);
            int i;
            for (i = 0; i < 20; i++)
                bits[i] = (uint8_t)((v >> (19 - i)) & 1);
        }
        station_on_decoded(&S, bits, 36 + 8, 10.0, 0.0, 0, t + 1.0);
        if (S.pending.active)
            ok = 0;                 /* the ack was thrown away */
        if (flags[k] == 0)
            break;
    }
    check("an ack is honoured on CAPS, burst-ack, burst-data and plain "
          "frames alike", ok);
}

/* A burst owns cur_bulk: the legacy path must not send the same message
 * again behind its back (it did, into the same reassembly buffer, and
 * left btx.active set forever if it completed it). */
static void test_burst_owns_its_message(void)
{
    station_phy_t p = { 0, phy_build, phy_receive, phy_build_burst,
                        phy_receive_burst };
    static station_t S;
    static int16_t out[600000];
    static uint8_t msg[250];
    double t = 100.0;
    int i, n;

    for (i = 0; i < (int)sizeof(msg); i++)
        msg[i] = (uint8_t)i;
    station_init(&S, &p, 999);
    S.caps_disabled = 1;
    S.burst_window = 8;
    S.ctl.peer_req = 10;
    S.ctl.peer_report_db = 20.0;
    S.ctl.peer_req_time = t;
    station_submit(&S, msg, (int)sizeof(msg), QOS_BULK);
    station_poll_tx(&S, t, 0, out, (int)(sizeof(out) / sizeof(out[0])));
    check("a burst engages and owns the message",
          S.btx.active && S.cur_bulk.active);

    S.btx.window_left = 0;          /* the ack-requesting fragment is out */
    S.await_until = -1.0;           /* ... and any decoded frame cleared it */
    /* control traffic is still allowed through, ahead of the burst */
    station_submit(&S, (const uint8_t *)"ctl", 3, QOS_CONTROL);
    n = station_poll_tx(&S, t + 1.0, 0, out,
                        (int)(sizeof(out) / sizeof(out[0])));
    check("control traffic still gets out past an engaged burst",
          n > 0 && S.pending.active && S.pending.stream
          && S.btx.window_left == 0);
    S.pending.active = 0;           /* ... and is acknowledged */
    S.cur_prio.active = 0;

    /* The window was answered by a frame that was not its bitmap (that
     * is what cleared the timer): the peer never heard the ack request.
     * What goes out now must be the BURST's probe -- once this asserted
     * that nothing went out, which was the deadlock of 2026-11-29: the
     * timeout probe could no longer fire and the sender waited for ever. */
    {
        int tries0 = S.btx.tries;
        n = station_poll_tx(&S, t + 2.0, 0, out,
                            (int)(sizeof(out) / sizeof(out[0])));
        check("the legacy path does not re-send it: the burst probes its "
              "unanswered window instead",
              n > 0 && !S.pending.active && S.btx.tries == tries0 + 1
              && S.btx.window_left == 0);
    }
    check("and the burst is still engaged, waiting for its ack",
          S.btx.active && !S.pending.active);
}

static void test_caps_kick_orphan(void)
{
    station_phy_t p = { 0, phy_build, phy_receive, phy_build_burst,
                        phy_receive_burst };
    static station_t S;
    /* rung 0 is EXTREME: one frame is ~456 000 samples, and the build
     * stub refuses a buffer that cannot hold it */
    static int16_t out[600000];
    double t = 100.0;
    int n, i, frames = 0;

    station_init(&S, &p, 7777);
    S.peer.valid = 1;                 /* the handshake already happened */
    S.peer.t = t;
    S.caps_kick = 1;                  /* ... and a stale kick survived it */

    for (i = 0; i < 20; i++) {
        n = station_poll_tx(&S, t, 0, out,
                            (int)(sizeof(out) / sizeof(out[0])));
        if (n > 0)
            frames++;
        t += 1.0;
    }
    check("an orphaned caps kick transmits nothing", frames == 0);
    check("and is cleared rather than left to fire again", !S.caps_kick);

    /* the same station still answers a frame that carried data */
    S.last_rx_seq = 1;
    S.reply_due = 1;
    n = station_poll_tx(&S, t, 0, out,
                        (int)(sizeof(out) / sizeof(out[0])));
    check("but a genuinely owed acknowledgment still goes out", n > 0);
    n = station_poll_tx(&S, t + 1.0, 0, out,
                        (int)(sizeof(out) / sizeof(out[0])));
    check("and only once", n == 0);
}

static void test_caps(void)
{
    static station_t A, B;
    int frames, plain, all = CAP_STREAM | CAP_EXT | CAP_LDPC | CAP_BURST;

    /* both modern: three legs, both sides hold the other's record */
    caps_case(all, all, 1, &A, &B, &frames);
    check("caps: A holds B's record", A.peer.valid && A.peer.flags == all
          && A.peer.msg_max == ST_MSG_MAX && A.peer.win_max == BURST_STREAM_MAX
          && A.peer.fw_ver == 0x0201);
    check("caps: B holds A's record", B.peer.valid && B.peer.flags == all);
    check("caps: both sides confirmed (third leg)",
          A.caps_confirmed && B.caps_confirmed);
    check("caps: neither side marks the other unanswered",
          !A.peer.unanswered && !B.peer.unanswered);
    check("caps: a probe is not a loss for the ladder",
          A.ctl.consecutive_losses == 0);
    check("caps: a peer that declares streaming is streamed to",
          g_case_streams > 0);
    printf("  caps: %d frames on air, A tx %d, B tx %d\n", frames,
           A.stats.tx_frames, B.stats.tx_frames);
    plain = frames;

    /* CODEC declaration, and the compatibility contract around it.
     * The record GREW (10 -> 11 bytes) without moving CAPS_VER, so both
     * directions must still parse: a peer that predates the codec byte
     * must read as "never said" (0) rather than "supports none", and a
     * short record must not be refused outright. Getting this wrong is
     * silent -- the peer simply looks capability-less forever. */
    {
        static station_t A3, B3;
        g_case_codecs_a = CODEC_LSCODEC_25;
        g_case_codecs_b = CODEC_LSCODEC_25 | CODEC_CODEC2_700;
        caps_case(all, all, 1, &A3, &B3, &frames);
        g_case_codecs_a = g_case_codecs_b = 0;
        check("caps: codec bitmap crosses the link",
              A3.peer.codecs == (CODEC_LSCODEC_25 | CODEC_CODEC2_700)
              && B3.peer.codecs == CODEC_LSCODEC_25);
        check("caps: a codec the peer did not declare is visibly absent",
              !(A3.peer.codecs & CODEC_CODEC2_450));
    }
    {   /* a peer that never sets my_codecs declares 0 = "never said",
         * which callers must not read as "supports nothing" */
        static station_t A4, B4;
        caps_case(all, all, 1, &A4, &B4, &frames);
        check("caps: a silent peer reads as unspecified (0), not refused",
              A4.peer.valid && A4.peer.codecs == 0);
    }

    /* B declares no streaming: A must never try it, and never strike out */
    caps_case(all, all & ~CAP_STREAM, 1, &A, &B, &frames);
    check("caps: a peer that declares no streaming is never streamed to",
          A.peer.valid && !(A.peer.flags & CAP_STREAM)
          && g_case_streams == 0);
    printf("  caps (no-stream peer): %d frames\n", frames);

    /* B narrows itself by configuration: a 4-window and a rung-9
     * ceiling, both declared in its record. A must respect BOTH without
     * being told anything out of band. */
    {
        static station_t A2, B2;
        station_phy_t pa = { 0, phy_build, phy_receive, phy_build_burst,
                             phy_receive_burst };
        station_phy_t pb = pa;
        static uint8_t big[250];
        lc_word_t lc;
        double t = 100.0;
        int k, fr;
        for (k = 0; k < 250; k++)
            big[k] = (uint8_t)(k * 31 + 5);
        station_init(&A2, &pa, 555);
        station_init(&B2, &pb, 556);
        A2.burst_window = B2.burst_window = 8;
        A2.burst_stream = B2.burst_stream = 1;
        B2.my_win_max = 4;
        B2.my_max_rung = 9;
        memset(&lc, 0, sizeof(lc));
        lc.flags = FLAG_NO_DATA;
        lc.req_rung = 12;             /* the controller WANTS the top */
        lc.snr_db = 10.0;
        ctl_on_rx_frame(&A2.ctl, 10.0, &lc, t);
        ctl_on_rx_frame(&B2.ctl, 10.0, &lc, t);
        station_submit(&A2, big, 250, QOS_BULK);
        fr = pump(&A2, &B2, &t, 3000.0, 0);
        (void)fr;
        check("caps: declared knobs arrive (win 4, rung ceiling 9)",
              A2.peer.valid && A2.peer.win_max == 4
              && A2.peer.max_rung == 9);
        /* the engaged window, from the statistic: btx.win itself is
         * dropped when the burst disengages, and asserting on it after
         * the transfer only worked while that state leaked */
        check("caps: the window respects the peer's declared ceiling",
              B2.delivered_n >= 1 && A2.stats.last_burst_win > 0
              && A2.stats.last_burst_win <= 4);
        check("caps: the tx rung never exceeds the peer's rung ceiling",
              A2.stats.last_rung <= 9 && A2.stats.last_rung > 0);
    }

    /* B's record never arrives (it ignores CAPS: every reply lost). A
     * gives up after CAPS_TRIES and runs on the defaults -- the transfer
     * still completes -- and each unanswered probe is a timeout like
     * any other frame's, charged to the ladder: every station answers a
     * record, so its silence is the channel's. */
    caps_case(all, all, 0, &A, &B, &frames);
    check("caps: after CAPS_TRIES unanswered probes the peer is "
          "`unanswered` and the defaults apply",
          !A.peer.valid && A.peer.unanswered && A.caps_tries >= CAPS_TRIES
          && !B.caps_sent);
    check("caps: an unanswered probe is charged to the ladder",
          g_case_to_charged >= CAPS_TRIES && g_case_to_forgiven == 0);
    printf("  caps (records lost): %d frames vs %d with the handshake, "
           "%d probe timeouts charged\n", frames, plain, g_case_to_charged);
}

/* ---------------- adaptive reply timer ---------------- */

/* Drive exchanges whose peer always answers a known interval after the
 * reply's air time would have ended, and check the budget converges onto
 * that interval instead of sitting at the fixed bootstrap guess. */
static void test_rto(void)
{
    static station_t C;
    static int16_t air[2000];
    static uint8_t pkt[128];
    station_phy_t phy = { 0, stub_build, 0, 0, 0 };
    static uint8_t msg[40];
    lc_word_t lc;
    uint8_t one = 0;
    double t = 100.0, boot, tuned_budget, backed;
    int k, pkt_n, exchanges = 0;
    const double OVERHEAD = 0.4;

    station_init(&C, &phy, 9);
    C.caps_disabled = 1;              /* not what this test is about */
    /* the fixture's peer answers but never ACKS, to hand the timer a
     * stream of fresh exchanges -- exactly what the retransmission
     * limit exists to cut off after ST_MAX_TRIES sends */
    C.max_tries = 0;
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 11;
    lc.snr_db = 6.0;
    ctl_on_rx_frame(&C.ctl, 6.0, &lc, t);
    station_submit(&C, msg, (int)sizeof(msg), QOS_INTERACTIVE);

    /* the peer's reply: a plain no-data frame (it never acks, so the
     * station keeps giving us fresh exchanges to measure) */
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 11;
    lc.snr_db = 6.0;
    pkt_n = data_encode(lc_pack(&lc), &one, 1, pkt);

    boot = -1.0;
    for (k = 0; k < 200 && exchanges < 25; k++) {
        if (station_poll_tx(&C, t, 0, air, 2000) > 0) {
            t += 0.1;
            station_on_tx_end(&C, t);
            if (C.expects_reply) {
                double reply_at = C.tx_end_t + C.rto_air_est + OVERHEAD;
                if (boot < 0.0)
                    boot = C.await_until - C.tx_end_t - C.rto_air_est;
                station_on_decoded(&C, pkt, pkt_n, 6.0, 0.0, 0, reply_at);
                exchanges++;
                t = reply_at + 0.1;
            }
        } else {
            t += 0.5;
        }
    }

    check("rto: first budget is the bootstrap turnaround + margin",
          boot > 2.29 && boot < 2.31);
    check("rto: took round-trip samples",
          C.rto_have[MODE_NORMAL] && exchanges >= 10);
    check("rto: learned overhead matches what the peer actually took",
          C.rto_srtt[MODE_NORMAL] > OVERHEAD - 0.15
          && C.rto_srtt[MODE_NORMAL] < OVERHEAD + 0.15);
    tuned_budget = C.rto_srtt[MODE_NORMAL] + 4.0 * C.rto_rttvar[MODE_NORMAL];
    check("rto: tuned budget is tighter than the bootstrap guess",
          tuned_budget < boot);

    /* a timeout must widen the timer, and Karn must poison the sample
     * that follows it. Send one more frame and simply do not answer it. */
    for (k = 0; k < 200 && C.await_until < 0.0; k++) {
        if (station_poll_tx(&C, t, 0, air, 2000) > 0) {
            t += 0.1;
            station_on_tx_end(&C, t);
        } else {
            t += 0.5;
        }
    }
    check("rto: a fresh transmission arms the timer", C.await_until > 0.0);
    t = C.await_until + 0.1;
    station_poll_tx(&C, t, 0, air, 2000);
    backed = C.rto_backoff;
    check("rto: a timeout backs the timer off and arms Karn",
          backed >= 2.0 && C.rto_ambiguous == 1);
    printf("  rto: bootstrap %.2f s -> learned %.2f s "
           "(srtt %.2f, var %.2f, %d samples), backoff x%.0f\n",
           boot, tuned_budget, C.rto_srtt[MODE_NORMAL],
           C.rto_rttvar[MODE_NORMAL], exchanges, backed);
}

/* The overhead is learned PER MODE. An EXTREME exchange's overhead is
 * seconds of commit latency, a NORMAL one's a fraction of a second, and
 * one shared estimate left the radio stand's NORMAL timeouts at the
 * 30-s slack cap after an EXTREME session: retries 37 s apart for
 * replies that arrive in ~1 s. Learn EXTREME first, then NORMAL. */
static void test_rto_per_mode(void)
{
    static station_t C;
    static int16_t air[2000];
    static uint8_t pkt[2][128];
    station_phy_t phy = { 0, stub_build, 0, 0, 0 };
    static uint8_t msg[40];
    const double OVH[2] = { 6.0, 0.4 };       /* EXTREME, then NORMAL */
    const int REQ[2] = { 0, 11 };
    lc_word_t lc;
    uint8_t one = 0;
    double t = 100.0, first_nor = -1.0, last_nor = -1.0, ext_srtt = -1.0;
    int k, ph, pkt_n[2], n[2] = { 0, 0 }, modes_ok = 1;

    station_init(&C, &phy, 9);
    C.caps_disabled = 1;
    C.max_tries = 0;                /* the peer answers but never acks */
    for (ph = 0; ph < 2; ph++) {
        memset(&lc, 0, sizeof(lc));
        lc.flags = FLAG_NO_DATA;
        lc.req_rung = REQ[ph];
        lc.snr_db = 6.0;
        pkt_n[ph] = data_encode(lc_pack(&lc), &one, 1, pkt[ph]);
    }
    station_submit(&C, msg, (int)sizeof(msg), QOS_INTERACTIVE);
    for (ph = 0; ph < 2; ph++) {
        /* the peer's request moves before the phase, so every exchange
         * in it is wholly one mode */
        memset(&lc, 0, sizeof(lc));
        lc.flags = FLAG_NO_DATA;
        lc.req_rung = REQ[ph];
        lc.snr_db = 6.0;
        ctl_on_rx_frame(&C.ctl, 6.0, &lc, t);
        for (k = 0; k < 400 && n[ph] < 12; k++) {
            if (station_poll_tx(&C, t, 0, air, 2000) > 0) {
                t += 0.1;
                station_on_tx_end(&C, t);
                if (C.expects_reply) {
                    double b = C.await_until - C.tx_end_t - C.rto_air_est;
                    modes_ok &= C.rto_mode == (ph ? MODE_NORMAL
                                                  : MODE_EXTREME);
                    if (ph == 1) {
                        if (first_nor < 0.0)
                            first_nor = b;
                        last_nor = b;
                    }
                    t = C.tx_end_t + C.rto_air_est + OVH[ph];
                    station_on_decoded(&C, pkt[ph], pkt_n[ph], 6.0, 0.0, 0,
                                       t);
                    n[ph]++;
                    t += 0.1;
                }
            } else {
                t += 0.5;
            }
        }
        if (ph == 0)
            ext_srtt = C.rto_srtt[MODE_EXTREME];
    }
    check("rto per mode: an EXTREME exchange (our frame EXTREME, the ack "
          "NORMAL) counts as EXTREME, a NORMAL one as NORMAL",
          modes_ok && n[0] == 12 && n[1] == 12);
    check("rto per mode: EXTREME learned its own overhead",
          C.rto_have[MODE_EXTREME] && ext_srtt > 5.7 && ext_srtt < 6.3);
    check("rto per mode: the first NORMAL exchange after an EXTREME "
          "session budgets the bootstrap, not the EXTREME overhead",
          first_nor > 2.29 && first_nor < 2.31);
    check("rto per mode: NORMAL learned its own, EXTREME's is untouched",
          C.rto_srtt[MODE_NORMAL] > 0.25 && C.rto_srtt[MODE_NORMAL] < 0.55
          && C.rto_srtt[MODE_EXTREME] == ext_srtt && last_nor < first_nor);
    printf("  rto per mode: EXTREME srtt %.2f s; NORMAL budget %.2f s first, "
           "%.2f s learned (srtt %.2f)\n", ext_srtt, first_nor, last_nor,
           C.rto_srtt[MODE_NORMAL]);
}

/* ---------------- burst window sizing ---------------- */

/* The window is chosen once, at engage: cover the whole transfer if the
 * operator ceiling and the air-time cap allow it. Resizing it DURING a
 * transfer was implemented and then reverted -- on a fading channel,
 * halving the window on each timeout produced 196 transmissions and 72
 * timeouts where striking out of streaming produced 134 and 9. */
static void test_burst_window(void)
{
    static station_t C;
    static int16_t air[2000];
    static uint8_t bulk[250];
    station_phy_t phy = { 0, stub_build, 0, 0, 0 };
    lc_word_t lc;
    double t = 100.0;
    int k, small_win, big_win;

    /* a transfer shorter than the ceiling gets a window sized to it, so
     * it costs exactly one acknowledgment */
    station_init(&C, &phy, 77);
    C.caps_disabled = 1;              /* not what this test is about */
    C.burst_window = 8;
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 11;
    lc.snr_db = 6.0;
    ctl_on_rx_frame(&C.ctl, 6.0, &lc, t);
    station_submit(&C, bulk, (int)sizeof(bulk), QOS_BULK);
    for (k = 0; k < 20 && !C.btx.active; k++) {
        if (station_poll_tx(&C, t, 0, air, 2000) > 0)
            station_on_tx_end(&C, t += 0.1);
        else
            t += 0.5;
    }
    small_win = C.btx.win;
    check("window: a short transfer fits in one window",
          C.btx.active && small_win == C.btx.n && small_win <= C.burst_window);

    /* a transfer with more fragments than the ceiling is capped by it */
    station_init(&C, &phy, 78);
    C.caps_disabled = 1;
    C.burst_window = 4;
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 5; /* low rung -> 25-byte fragments -> 10 of them */
    lc.snr_db = -4.0;
    ctl_on_rx_frame(&C.ctl, -4.0, &lc, t);
    station_submit(&C, bulk, (int)sizeof(bulk), QOS_BULK);
    t = 100.0;
    for (k = 0; k < 40 && !C.btx.active; k++) {
        if (station_poll_tx(&C, t, 0, air, 2000) > 0)
            station_on_tx_end(&C, t += 0.1);
        else
            t += 0.5;
    }
    big_win = C.btx.win;
    check("window: a long transfer is capped by the operator ceiling",
          C.btx.active && C.btx.n > C.burst_window
          && big_win == C.burst_window);

    /* whatever is chosen, the burst must fit the air-time cap */
    check("window: the chosen window fits the air-time cap",
          stream_air_time_pub(C.last_tx_rung >= 0 ? C.last_tx_rung : 0,
                              C.btx.frag_size, big_win)
              <= BURST_WIN_MAX_AIR_S + 0.001);
    printf("  window: %d-fragment transfer -> %d, %d-fragment -> %d "
           "(ceilings 8 and 4)\n", 2, small_win, 10, big_win);
}

/* ------------- peer streaming capability is remembered ------------- */

/* engage a burst transfer and report the window the station chose */
static int engage_transfer(station_t *C, double *t, const uint8_t *msg,
                           int len)
{
    static int16_t air[2000];
    int k;
    station_abort_bulk(C); /* drop any transfer still in flight */
    station_submit(C, msg, len, QOS_BULK);
    for (k = 0; k < 40 && !C->btx.active; k++) {
        if (station_poll_tx(C, *t, 0, air, 2000) > 0)
            station_on_tx_end(C, *t += 0.1);
        else
            *t += 0.5;
    }
    return C->btx.active ? C->btx.stream_ok : -1;
}

static void prime_rung11(station_t *C, double t)
{
    lc_word_t lc;
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 11;
    lc.snr_db = 6.0;
    ctl_on_rx_frame(&C->ctl, 6.0, &lc, t);
}

static int stub_build_burst(void *ctx, const uint8_t *b, int pn, int nb,
                            int typ, int rung, int rs, int16_t *out,
                            int cap)
{
    fh(b, pn * nb, typ, rung);
    (void)ctx; (void)b; (void)pn; (void)nb; (void)typ; (void)rung;
    (void)rs; (void)out; (void)cap;
    return 5000;
}

static void test_peer_stream_memory(void)
{
    static station_t C;
    station_phy_t phy = { 0, stub_build, 0, stub_build_burst, 0 };
    static uint8_t bulk[250];
    double t = 100.0;
    int first, after_noack, after_timeout, declared;

    /* a NOACK is a walk that failed after its first block -- a fade
     * forges it as well as a receiver could -- so it holds for THIS
     * transfer only: the next one streams again */
    station_init(&C, &phy, 101);
    C.caps_disabled = 1;          /* driven by hand: no probe */
    C.burst_window = 8;
    C.burst_stream = 1;
    prime_rung11(&C, t);
    first = engage_transfer(&C, &t, bulk, (int)sizeof(bulk));
    check("peer stream: a fresh peer is assumed capable", first == 1);
    C.btx.stream_ok = 1;
    burst_stream_off_pub(&C, ST_SOFF_NOACK, t);
    check("peer stream: a NOACK stops streaming for this transfer",
          C.btx.stream_ok == 0);
    after_noack = engage_transfer(&C, &t, bulk, (int)sizeof(bulk));
    check("peer stream: the next transfer streams again after a NOACK",
          after_noack == 1);

    /* a TIMEOUT is the channel: the same */
    C.btx.stream_ok = 1;
    burst_stream_off_pub(&C, ST_SOFF_TIMEOUT, t);
    after_timeout = engage_transfer(&C, &t, bulk, (int)sizeof(bulk));
    check("peer stream: the next transfer streams again after a TIMEOUT",
          after_timeout == 1);

    /* what the peer DECLARES it cannot do is never tried */
    station_init(&C, &phy, 103);
    C.caps_disabled = 1;
    C.burst_window = 8;
    C.burst_stream = 1;
    prime_rung11(&C, t);
    C.peer.valid = 1;
    C.peer.t = t;
    C.peer.flags = CAP_EXT | CAP_LDPC | CAP_BURST;   /* no CAP_STREAM */
    C.peer.msg_max = ST_MSG_MAX;
    C.peer.win_max = BURST_STREAM_MAX;
    C.peer.max_rung = -1;
    declared = engage_transfer(&C, &t, bulk, (int)sizeof(bulk));
    check("peer stream: a peer whose record lacks CAP_STREAM is not "
          "streamed to", declared == 0);
    printf("  peer stream: per-transfer verdicts (%d %d %d), declared "
           "no-stream %d\n", first, after_noack, after_timeout, declared);
}

/* ---------------- retransmission limit, hold-off, sequence jump -------- */

/* Packet-level loopback: build() records the packet bits, and the test
 * decides who hears it -- so a dead peer, a lost ack or a one-way link
 * is a line of code, not a noise level. A frame lasts g_lb_len samples. */
static uint8_t g_lb_bits[2600];
static int g_lb_n, g_lb_len = 1200;
static int g_lb_dst, g_lb_rung;      /* header address / rung of the last */
static int g_ev_giveup, g_ev_discard;

static int lb_build(void *ctx, const uint8_t *bits, int n, int typ,
                    int rung, int16_t *out, int out_cap)
{
    fh(bits, n, typ, rung);
    (void)ctx; (void)typ; (void)rung; (void)out; (void)out_cap;
    memcpy(g_lb_bits, bits, (size_t)n);
    g_lb_n = n;
    g_lb_dst = packets_tx_addr();
    g_lb_rung = rung;
    return g_lb_len;
}

static void lb_diag(void *ctx, int ev, int a, int b, int c, int d, double t)
{
    (void)ctx; (void)a; (void)b; (void)c; (void)d; (void)t;
    if (ev == ST_EV_GIVEUP)
        g_ev_giveup++;
    if (ev == ST_EV_RX_DISCARD)
        g_ev_discard++;
}

static int lb_flags(void)            /* LC flags of the last frame built */
{
    lc_word_t lc;
    uint32_t v = 0;
    int i;
    for (i = 0; i < 20; i++)
        v = (v << 1) | (g_lb_bits[i] & 1);
    lc_unpack(v, &lc);
    return lc.flags;
}

static void lb_init(station_t *S, uint64_t seed, int rung, double t)
{
    station_phy_t p = { 0, lb_build, 0, 0, 0 };
    station_init(S, &p, seed);
    S->caps_disabled = 1;
    S->ctl.peer_req = rung;
    S->ctl.peer_report_db = 20.0;
    S->ctl.peer_req_time = t;
    station_set_diag(S, lb_diag, 0);
}

/* poll S once; on a frame, finish it and (if `to`) hand it over */
static int lb_step(station_t *S, station_t *to, double *t)
{
    static int16_t out[16];
    int n = station_poll_tx(S, *t, 0, out, 16);
    if (n > 0) {
        *t += (double)n / 12000.0;
        station_on_tx_end(S, *t);
        if (to)
            station_on_decoded(to, g_lb_bits, g_lb_n, 10.0, 0.0, 0, *t);
    }
    return n > 0;
}

/* a peer frame that acks nothing of ours (its ack field misses) */
static void lb_peer_noise(station_t *S, double t)
{
    static uint8_t pkt[128];
    lc_word_t lc;
    uint8_t one = 0;
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 11;
    lc.snr_db = 10.0;
    lc.seq = 0;
    lc.ack = S->pending.active ? (S->pending.seq + 2) & 3 : 0;
    station_on_decoded(S, pkt, data_encode(lc_pack(&lc), &one, 1, pkt),
                       10.0, 0.0, 0, t);
}

/* run S against nobody until it has no traffic (or `limit` frames) */
static int lb_drain_dead(station_t *S, double *t, int limit)
{
    int frames = 0, k;
    for (k = 0; k < 200000 && station_has_traffic(S) && frames < limit;
         k++) {
        if (lb_step(S, 0, t))
            frames++;
        else
            *t += 0.25;
    }
    return frames;
}

static void test_retry_limit(void)
{
    static station_t S;
    double t = 100.0;
    int frames, k;

    g_lb_len = 1200;
    g_ev_giveup = 0;
    lb_init(&S, 77, 11, t);
    station_submit(&S, (const uint8_t *)"hello", 5, QOS_INTERACTIVE);
    frames = lb_drain_dead(&S, &t, 1000);
    check("retry limit: a silent peer gets exactly max_tries copies",
          frames == ST_MAX_TRIES);
    check("retry limit: then the message is dropped, counted and freed",
          !station_has_traffic(&S) && S.stats.dropped == 1
          && g_ev_giveup == 1 && S.pool_used == 0);
    check("retry limit: and the peer is presumed gone", S.peer_lost);

    /* every later message to a peer presumed gone fails fast */
    for (k = 0; k < 3; k++)
        station_submit(&S, (const uint8_t *)"again", 5, QOS_INTERACTIVE);
    frames = lb_drain_dead(&S, &t, 1000);
    check("retry limit: queued messages to a lost peer get ST_LOST_TRIES",
          frames == 3 * ST_LOST_TRIES && S.stats.dropped == 4
          && S.pool_used == 0);

    /* any frame of the peer's brings the full budget back */
    lb_peer_noise(&S, t);
    check("retry limit: a frame from the peer clears peer_lost",
          !S.peer_lost);
    station_submit(&S, (const uint8_t *)"back", 4, QOS_INTERACTIVE);
    frames = lb_drain_dead(&S, &t, 1000);
    check("retry limit: and the next message gets max_tries again",
          frames == ST_MAX_TRIES);

    /* 0 = the old behaviour, unlimited */
    lb_init(&S, 78, 11, t);
    S.max_tries = 0;
    station_submit(&S, (const uint8_t *)"forever", 7, QOS_INTERACTIVE);
    frames = lb_drain_dead(&S, &t, 3 * ST_MAX_TRIES);
    check("retry limit: max_tries 0 keeps retrying",
          frames == 3 * ST_MAX_TRIES && station_has_traffic(&S)
          && S.stats.dropped == 0);
}

/* A peer that keeps talking but never acks clears our reply timer on
 * every frame, so the retransmissions never pass the timeout path. The
 * limit counts transmissions, so it holds here too. */
static void test_retry_limit_one_way(void)
{
    static station_t S;
    double t = 100.0;
    int frames = 0, k;

    g_lb_len = 1200;
    lb_init(&S, 79, 11, t);
    station_submit(&S, (const uint8_t *)"can you hear me", 15,
                   QOS_INTERACTIVE);
    for (k = 0; k < 10000 && station_has_traffic(&S); k++) {
        if (lb_step(&S, 0, &t)) {
            frames++;
            t += 0.5;
            lb_peer_noise(&S, t);     /* heard, never acked */
        } else {
            t += 0.25;
        }
    }
    check("retry limit: a one-way link (peer talks, never acks) is "
          "bounded too", frames == ST_MAX_TRIES && S.stats.dropped == 1
          && S.stats.timeouts == 0);
}

/* A burst window that is lost, followed by a peer frame that is not its
 * bitmap: the frame clears the reply timer, so the timeout probe that
 * would recover the window never fires. Before the unanswered-window
 * probe the sender then waited for ever (radio stand 2026-11-29). */
static void test_burst_unanswered_window(void)
{
    static station_t S, P;
    static uint8_t msg[250];               /* two 200-byte fragments */
    double t = 100.0;
    int k, sent = 0, frames = 0;

    g_lb_len = 1200;
    for (k = 0; k < (int)sizeof(msg); k++)
        msg[k] = (uint8_t)(k * 7);

    /* 1: the window is lost, then P sends S a message (S acks it) */
    lb_init(&S, 81, 11, t);
    lb_init(&P, 82, 11, t);
    S.burst_window = 8;
    station_submit(&S, msg, sizeof(msg), QOS_BULK);
    for (k = 0; k < 400 && !(S.btx.active && S.btx.window_left == 0
                             && sent > 0); k++) {
        if (lb_step(&S, 0, &t))
            sent++;
        else
            t += 0.25;
    }
    station_submit(&P, (const uint8_t *)"hi", 2, QOS_INTERACTIVE);
    for (k = 0; k < 400 && !lb_step(&P, &S, &t); k++)
        t += 0.25;
    for (k = 0; k < 20000 && (station_has_traffic(&S) || S.reply_due
                              || station_has_traffic(&P) || P.reply_due
                              || P.brx.ack_due); k++) {
        int any = lb_step(&S, &P, &t);
        any |= lb_step(&P, &S, &t);
        if (!any)
            t += 0.25;
    }
    check("burst: a lost window answered by a non-bitmap frame is "
          "re-probed, not waited on for ever",
          sent == 2 && P.delivered_n == 1 && P.delivered_len[0] == 250
          && memcmp(station_delivered(&P, 0), msg, 250) == 0
          && !station_has_traffic(&S) && S.stats.dropped == 0);

    /* 2: one way -- the peer talks after every frame, never a bitmap */
    lb_init(&S, 83, 11, t);
    S.burst_window = 8;
    station_submit(&S, msg, sizeof(msg), QOS_BULK);
    for (k = 0; k < 20000 && station_has_traffic(&S); k++) {
        if (lb_step(&S, 0, &t)) {
            frames++;
            t += 0.5;
            lb_peer_noise(&S, t);
        } else {
            t += 0.25;
        }
    }
    check("burst: a one-way link (peer talks, never sends a bitmap) is "
          "bounded by the retransmission limit",
          S.stats.dropped == 1 && frames == 1 + ST_MAX_TRIES
          && S.stats.timeouts == 0);
}

static void test_hold_off(void)
{
    static station_t S;
    double t = 100.0, d[6];
    int k, ok = 1;
    const double AIR = 10.0;          /* a 10-second frame */

    g_lb_len = (int)(AIR * 12000.0);
    lb_init(&S, 80, 11, t);
    station_submit(&S, (const uint8_t *)"hold", 4, QOS_INTERACTIVE);
    for (k = 0; k < 6; k++) {
        int guard;
        for (guard = 0; guard < 10000 && !lb_step(&S, 0, &t); guard++)
            t += 0.25;
        t = S.await_until + 0.01;
        station_poll_tx(&S, t, 0, 0, 0);     /* the timeout fires */
        d[k] = S.not_before - t;             /* backoff + hold-off */
    }
    /* collision backoff is 1..6 s on top of 0, 1, 2, 3, 3, 3 air times */
    for (k = 0; k < 6; k++) {
        double h = k == 0 ? 0.0 : k == 1 ? 1.0 : k == 2 ? 2.0 : 3.0;
        if (d[k] < h * AIR + 1.0 - 1e-6 || d[k] > h * AIR + 6.0 + 1e-6)
            ok = 0;
    }
    check("hold-off: 0, 1x, 2x, then 3x the frame's air time", ok);
    printf("  hold-off after timeouts 1..6: %.1f %.1f %.1f %.1f %.1f "
           "%.1f s (frame %.0f s)\n", d[0], d[1], d[2], d[3], d[4], d[5],
           AIR);
    /* an acknowledgment ends the streak */
    {
        static uint8_t pkt[128];
        lc_word_t lc;
        uint8_t one = 0;
        int guard;
        for (guard = 0; guard < 10000 && !lb_step(&S, 0, &t); guard++)
            t += 0.25;
        memset(&lc, 0, sizeof(lc));
        lc.flags = FLAG_NO_DATA;
        lc.req_rung = 11;
        lc.snr_db = 10.0;
        lc.ack = S.pending.seq;
        station_on_decoded(&S, pkt, data_encode(lc_pack(&lc), &one, 1,
                           pkt), 10.0, 0.0, 0, t + 1.0);
        check("hold-off: an ack resets the streak",
              S.streak == 0 && !S.pending.active);
    }
    g_lb_len = 1200;
}

/* A message dropped mid-way must not be glued onto the next one. */
static void seq_jump_case(int last_frag_heard)
{
    static station_t A, B;
    static uint8_t m1[60];
    double t = 100.0;
    int k, guard, ok;

    g_lb_len = 1200;
    g_ev_discard = 0;
    for (k = 0; k < 60; k++)
        m1[k] = (uint8_t)(k + 1);
    lb_init(&A, 81, 11, t);
    lb_init(&B, 82, 11, t);
    station_submit(&A, m1, 60, QOS_BULK);   /* 27 + 27 + 6 bytes */

    /* fragment 1 arrives and is acked */
    for (guard = 0; guard < 1000 && !lb_step(&A, &B, &t); guard++)
        t += 0.25;
    for (guard = 0; guard < 1000 && !lb_step(&B, &A, &t); guard++)
        t += 0.25;
    /* fragment 2: heard or not, its ack never comes back -- then the
     * link dies until A gives up */
    for (guard = 0; guard < 1000 && !lb_step(&A, last_frag_heard ? &B : 0,
                                             &t); guard++)
        t += 0.25;
    lb_drain_dead(&A, &t, 1000);
    check(last_frag_heard
              ? "seq jump: setup -- B holds 2 fragments of a dropped message"
              : "seq jump: setup -- B holds 1 fragment of a dropped message",
          A.stats.dropped == 1 && B.assembly_len[0]
              == (last_frag_heard ? 54 : 27) && B.delivered_n == 0);

    /* the link comes back and A sends something new */
    station_submit(&A, (const uint8_t *)"fresh", 5, QOS_BULK);
    for (guard = 0; guard < 1000 && !lb_step(&A, &B, &t); guard++)
        t += 0.25;
    ok = B.delivered_n == 1 && B.delivered_len[0] == 5
         && memcmp(station_delivered(&B, 0), "fresh", 5) == 0;
    check(last_frag_heard
              ? "seq jump (+2): the next message arrives alone, not glued on"
              : "seq jump (+3): the next message arrives alone, not glued on",
          ok && B.stats.rx_discards == 1 && g_ev_discard == 1);
}

/* The host goes away mid-message (RECEIVE STATE, usb_radio_main.c):
 * everything outbound is dropped and owed, nothing more is keyed, and
 * the next session's message arrives alone -- not glued onto the
 * dropped one. */
static void test_drop_traffic(void)
{
    static station_t A, B, S;
    static uint8_t m1[60], bulk[250];
    double t = 100.0;
    int k, guard, n, frames = 0, id;

    g_lb_len = 1200;
    g_ev_discard = 0;
    for (k = 0; k < 60; k++)
        m1[k] = (uint8_t)(k + 7);
    lb_init(&A, 91, 11, t);
    lb_init(&B, 92, 11, t);
    station_submit(&A, m1, 60, QOS_BULK);   /* 27 + 27 + 6 bytes */
    /* fragments 1 and 2 delivered */
    for (guard = 0; guard < 1000 && !lb_step(&A, &B, &t); guard++)
        t += 0.25;
    for (guard = 0; guard < 1000 && !lb_step(&B, &A, &t); guard++)
        t += 0.25;
    for (guard = 0; guard < 1000 && !lb_step(&A, &B, &t); guard++)
        t += 0.25;
    /* B answers with a message of its own: A now owes B an ack */
    station_submit(&B, (const uint8_t *)"hi", 2, QOS_INTERACTIVE);
    for (guard = 0; guard < 1000 && !lb_step(&B, &A, &t); guard++)
        t += 0.25;
    station_submit(&A, (const uint8_t *)"queued chat", 11, QOS_INTERACTIVE);
    station_submit(&A, (const uint8_t *)"queued bulk", 11, QOS_BULK);
    A.caps_disabled = 0;      /* and a capability exchange owed */
    A.peer.valid = 1;
    A.peer.t = t;
    A.caps_reply_due = 1;
    A.caps_kick = 1;
    check("drop traffic: setup -- a message part sent, two queued, an ack "
          "owed, B holding part of the first",
          A.cur_bulk.off == 54 && A.reply_due && A.last_rx_seq >= 0
          && A.delivered_n == 1 && B.assembly_len[0] == 54);

    n = station_drop_traffic(&A);
    for (k = 0; k < 400; k++) {             /* 100 s of polling */
        if (lb_step(&A, &B, &t))
            frames++;
        else
            t += 0.25;
    }
    check("drop traffic: all three messages dropped, storage returned, "
          "the peer not marked lost",
          n == 3 && A.stats.dropped == 3 && !station_has_traffic(&A)
          && A.pool_used == A.delivered_n && !A.peer_lost);
    check("drop traffic: nothing keyed afterwards -- no retransmission, "
          "no ack, no capability record", frames == 0);

    station_submit(&A, (const uint8_t *)"fresh", 5, QOS_BULK);
    for (guard = 0; guard < 1000 && !lb_step(&A, &B, &t); guard++)
        t += 0.25;
    check("drop traffic: the next session's message arrives alone",
          B.delivered_n == 1 && B.delivered_len[0] == 5
          && memcmp(station_delivered(&B, 0), "fresh", 5) == 0
          && B.stats.rx_discards == 1 && g_ev_discard == 1);

    /* a burst in flight: dropped whole, its id poisoned */
    lb_init(&S, 93, 11, t);
    S.burst_window = 8;
    station_submit(&S, bulk, 250, QOS_BULK);
    for (guard = 0; guard < 1000 && !lb_step(&S, 0, &t); guard++)
        t += 0.25;
    id = S.btx.id;
    k = S.btx.active;
    n = station_drop_traffic(&S);
    frames = 0;
    for (guard = 0; guard < 400; guard++) {
        if (lb_step(&S, 0, &t))
            frames++;
        else
            t += 0.25;
    }
    check("drop traffic: a burst in flight is dropped and its id poisoned",
          k && n == 1 && !S.btx.active && S.pool_used == 0
          && (S.btx_poison & (1 << id)) && frames == 0);
}

/* An ordinary exchange never looks like a jump: a CAPS frame takes a
 * sequence number, so one owed in the middle of a multi-fragment
 * message waits for its last fragment. */
static void test_caps_waits_for_message(void)
{
    static station_t A, B;
    static uint8_t m1[60];
    double t = 100.0;
    int k, guard, caps_mid = 0, caps_after = 0;

    g_lb_len = 1200;
    for (k = 0; k < 60; k++)
        m1[k] = (uint8_t)(k * 3 + 1);
    lb_init(&A, 83, 11, t);
    lb_init(&B, 84, 11, t);
    A.caps_disabled = 0;
    A.peer.valid = 1;                 /* known: no probe of our own */
    A.peer.t = t;
    station_submit(&A, m1, 60, QOS_INTERACTIVE);
    for (guard = 0; guard < 1000 && !lb_step(&A, &B, &t); guard++)
        t += 0.25;
    A.caps_reply_due = 1;             /* the peer probed us just now */
    /* the rest of the message, B acking each fragment */
    for (k = 0; k < 40 && B.delivered_n == 0; k++) {
        for (guard = 0; guard < 1000 && !lb_step(&B, &A, &t); guard++)
            t += 0.25;
        for (guard = 0; guard < 1000 && !lb_step(&A, &B, &t); guard++)
            t += 0.25;
        if (lb_flags() == FLAG_CAPS && B.delivered_n == 0)
            caps_mid++;
    }
    for (guard = 0; guard < 1000 && !lb_step(&B, &A, &t); guard++)
        t += 0.25;
    for (k = 0; k < 4 && !caps_after; k++) {
        for (guard = 0; guard < 1000 && !lb_step(&A, &B, &t); guard++)
            t += 0.25;
        if (lb_flags() == FLAG_CAPS)
            caps_after = 1;
    }
    check("caps: an owed reply does not interrupt a multi-fragment "
          "message", caps_mid == 0 && B.delivered_n == 1
          && B.delivered_len[0] == 60
          && memcmp(station_delivered(&B, 0), m1, 60) == 0
          && B.stats.rx_discards == 0);
    check("caps: ... and goes out once the message is done", caps_after);
}

static void test_burst_giveup(void)
{
    static station_t S;
    static uint8_t bulk[250];
    double t = 100.0;
    int frames, id;

    g_lb_len = 1200;
    lb_init(&S, 85, 11, t);
    S.burst_window = 8;
    /* three asks: low enough that the ladder is still at a burst rung
     * when they run out (at the default the losses walk it to rung 0
     * first, REFRAG hands the message to the legacy path, and that is
     * where it is dropped -- covered by the default-limit case below) */
    S.max_tries = 3;
    station_submit(&S, bulk, 250, QOS_BULK);
    frames = lb_drain_dead(&S, &t, 1000);
    id = S.btx.id;
    check("burst: an unanswered transfer is dropped at the limit",
          S.stats.dropped == 1 && !S.btx.active && !S.cur_bulk.active
          && S.pool_used == 0 && frames == 2 + 2);
    check("burst: and its id is not reused while the peer may hold it",
          S.btx_poison == (1 << id));
    /* force the wrap: the next id is suspect too */
    S.btx_poison |= 1 << ((id + 1) & 3);
    S.peer_lost = 0;
    station_submit(&S, bulk, 250, QOS_BULK);
    {
        int guard;
        for (guard = 0; guard < 1000 && !lb_step(&S, 0, &t); guard++)
            t += 0.25;
    }
    check("burst: engage skips every suspect id",
          S.btx.active && S.btx.id == ((id + 2) & 3));

    /* at the default limit the ladder collapses first: REFRAG, legacy */
    lb_init(&S, 88, 11, t);
    S.burst_window = 8;
    station_submit(&S, bulk, 250, QOS_BULK);
    id = -1;
    frames = 0;
    {
        int k;
        for (k = 0; k < 200000 && station_has_traffic(&S); k++) {
            if (S.btx.active)
                id = S.btx.id;
            if (lb_step(&S, 0, &t))
                frames++;
            else
                t += 0.25;
        }
    }
    check("burst: at the default limit it is dropped all the same, and "
          "the abandoned id is poisoned", S.stats.dropped == 1
          && S.pool_used == 0 && id >= 0 && (S.btx_poison & (1 << id)));
    printf("  burst to a silent peer: %d frames before the drop\n", frames);
}

/* The ladder climbs mid-message and a burst takes over what the legacy
 * path started: the receiver must end up with the message once, whole. */
static void test_burst_takeover(void)
{
    static station_t A, B;
    static uint8_t m[250];
    double t = 100.0;
    int k, guard, seq0;

    g_lb_len = 1200;
    for (k = 0; k < 250; k++)
        m[k] = (uint8_t)(k * 13 + 7);
    lb_init(&A, 86, 2, t);            /* below BURST_MIN_RUNG */
    lb_init(&B, 87, 11, t);
    A.burst_window = B.burst_window = 8;
    station_submit(&A, m, 250, QOS_BULK);
    for (guard = 0; guard < 1000 && !lb_step(&A, &B, &t); guard++)
        t += 0.25;
    for (guard = 0; guard < 1000 && !lb_step(&B, &A, &t); guard++)
        t += 0.25;
    check("takeover: setup -- legacy fragment 1 delivered and acked",
          A.cur_bulk.off > 0 && B.assembly_len[0] > 0 && !A.btx.active);
    seq0 = A.seq;
    A.ctl.peer_req = 11;              /* the ladder climbs */
    A.ctl.peer_req_time = t;
    for (guard = 0; guard < 1000 && !lb_step(&A, &B, &t); guard++)
        t += 0.25;
    check("takeover: the burst restarts the message and takes the jump",
          A.btx.active && A.cur_bulk.off == 0 && A.seq == ((seq0 + 1) & 3));
    check("takeover: the receiver drops its legacy part on the first block",
          B.assembly_len[0] == 0 && B.stats.rx_discards == 1);
    for (k = 0; k < 200 && B.delivered_n == 0; k++) {
        if (!lb_step(&A, &B, &t))
            t += 0.25;
        if (!lb_step(&B, &A, &t))
            t += 0.25;
    }
    check("takeover: the message arrives once, whole",
          B.delivered_n == 1 && B.delivered_len[0] == 250
          && memcmp(station_delivered(&B, 0), m, 250) == 0);
}

/* Bulk delivery as a host sees it (status frame bulk_acked / bulk_dropped
 * and tx/rx progress): the queue depth drops when a message STARTS, so
 * these are the only word that it ARRIVED. Counted once, when the peer
 * holds all of it, on both paths; progress moves in between. */
static void delivery_case(station_t *A, station_t *B, const uint8_t *m,
                          int len, double *t, int *tx_mid, int *rx_mid,
                          int *rx_len_first, int *early)
{
    int k, d, l;
    *tx_mid = *rx_mid = *early = 0;
    *rx_len_first = -1;
    station_submit(A, m, len, QOS_BULK);
    for (k = 0; k < 2000 && (B->delivered_n < 1 || station_has_traffic(A));
         k++) {
        if (!lb_step(A, B, t))
            *t += 0.25;
        station_tx_progress(A, &d, &l);
        if (d > 0 && d < l)
            (*tx_mid)++;
        station_rx_progress(B, &d, &l);
        if (d > 0) {
            (*rx_mid)++;
            if (*rx_len_first < 0)
                *rx_len_first = l;
        }
        if (A->stats.msgs_acked[QOS_BULK] && B->delivered_n == 0)
            (*early)++;
        if (!lb_step(B, A, t))
            *t += 0.25;
    }
}

static void test_delivery_progress(void)
{
    static station_t A, B, C;
    static uint8_t m[256];
    double t = 100.0;
    int k, d, l, tx_mid, rx_mid, rx_len, early;

    g_lb_len = 1200;
    for (k = 0; k < 256; k++)
        m[k] = (uint8_t)(k * 7 + 3);

    /* stop-and-wait: rung 2 is below BURST_MIN_RUNG */
    lb_init(&A, 91, 2, t);
    lb_init(&B, 92, 2, t);
    delivery_case(&A, &B, m, 100, &t, &tx_mid, &rx_mid, &rx_len, &early);
    check("delivery: stop-and-wait progress moves by acknowledged "
          "fragments", tx_mid > 0);
    check("delivery: a stop-and-wait receiver holds bytes, length unknown",
          rx_mid > 0 && rx_len == 0);
    station_tx_progress(&A, &d, &l);
    check("delivery: stop-and-wait counts the message once, when all of "
          "it is acknowledged", A.stats.msgs_acked[QOS_BULK] == 1
          && early == 0 && B.delivered_n == 1 && B.delivered_len[0] == 100
          && d == 0 && l == 0);

    /* burst: rung 8 = 100-byte fragments, window 2 -> 100+100 | 56 */
    lb_init(&A, 93, 8, t);
    lb_init(&B, 94, 8, t);
    A.burst_window = B.burst_window = 2;
    delivery_case(&A, &B, m, 256, &t, &tx_mid, &rx_mid, &rx_len, &early);
    check("delivery: burst progress moves window by window", tx_mid > 0);
    check("delivery: a burst receiver's length is n * fragment until the "
          "last fragment", rx_mid > 0 && rx_len == 300);
    station_rx_progress(&B, &d, &l);
    check("delivery: burst counts the message once, whole, and the "
          "receiver's progress clears", A.stats.msgs_acked[QOS_BULK] == 1
          && early == 0 && B.delivered_n == 1 && B.delivered_len[0] == 256
          && memcmp(station_delivered(&B, 0), m, 256) == 0
          && d == 0 && l == 0);

    /* a give-up is DROPPED, never acknowledged */
    lb_init(&C, 95, 11, t);
    C.burst_window = 8;
    C.max_tries = 3;
    station_submit(&C, m, 250, QOS_BULK);
    lb_drain_dead(&C, &t, 1000);
    station_tx_progress(&C, &d, &l);
    check("delivery: a message given up on counts as dropped",
          C.stats.msgs_dropped[QOS_BULK] == 1
          && C.stats.msgs_acked[QOS_BULK] == 0 && d == 0 && l == 0);
}

/* ---------------- every link frame on the spreading interleaver -------- */

/* The firmware and the demo app build EVERY link frame with TX_FEC_CC2
 * (header ver 3, the spreading interleaver), capability records
 * included: every station is the same build, so there is nothing to
 * negotiate. These PHY stubs do the same through the real builder, and
 * the real receiver must take the whole exchange -- probe, record,
 * bursts -- at ver 3. */
static int g_v3_caps;

static int lc_flags_of(const uint8_t *bits)
{
    return (bits[17] << 2) | (bits[18] << 1) | bits[19];
}

static int phy_build_v3(void *ctx, const uint8_t *bits, int n, int typ,
                        int rung, int16_t *out, int out_cap)
{
    (void)ctx;
    fh(bits, n, typ, rung);
    fh_byte((uint32_t)TX_FEC_CC2);
    if (lc_flags_of(bits) == FLAG_CAPS)
        g_v3_caps++;
    if (tx_frame_len_ex(ladder_mode(rung), n, ladder_mod(rung),
                        ladder_spd(rung), TX_FEC_CC2) > out_cap)
        return -1;
    return tx_build_frame_ex(ladder_mode(rung), bits, n, typ,
                             ladder_mod(rung), ladder_spd(rung), TX_FEC_CC2,
                             out);
}

static int phy_build_burst_v3(void *ctx, const uint8_t *blocks, int pkt_n,
                              int n_blocks, int typ, int rung,
                              int resync_every, int16_t *out, int out_cap)
{
    (void)ctx;
    fh(blocks, pkt_n * n_blocks, typ, rung);
    fh_byte((uint32_t)TX_FEC_CC2);
    if (tx_burst_len(ladder_mode(rung), pkt_n, ladder_mod(rung),
                     ladder_spd(rung), n_blocks, resync_every) > out_cap)
        return -1;
    return tx_build_burst_ex(ladder_mode(rung), blocks, pkt_n, n_blocks, typ,
                             ladder_mod(rung), ladder_spd(rung), resync_every,
                             TX_FEC_CC2, out);
}

static void test_v3_link(void)
{
    static station_t A, B;
    station_phy_t pa = { &A, phy_build_v3, phy_receive, phy_build_burst_v3,
                         phy_receive_burst };
    station_phy_t pb = { &B, phy_build_v3, phy_receive, phy_build_burst_v3,
                         phy_receive_burst };
    static uint8_t big[250];
    lc_word_t lc;
    double t = 100.0;
    int k;

    for (k = 0; k < 250; k++)
        big[k] = (uint8_t)(k * 29 + 3);
    station_init(&A, &pa, 5151);
    station_init(&B, &pb, 1515);
    A.burst_window = B.burst_window = 8;
    A.burst_stream = B.burst_stream = 1;
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 5;
    lc.snr_db = -4.0;
    ctl_on_rx_frame(&A.ctl, -4.0, &lc, t);
    ctl_on_rx_frame(&B.ctl, -4.0, &lc, t);
    g_v3_caps = 0;
    station_submit(&A, big, 250, QOS_BULK);
    pump(&A, &B, &t, 3000.0, 0);
    check("ver 3 link: the transfer completes, every frame on the "
          "spreading interleaver",
          B.delivered_n >= 1 && B.delivered_len[0] == 250
          && memcmp(station_delivered(&B, 0), big, 250) == 0);
    check("ver 3 link: the capability exchange went at ver 3 and both "
          "records arrived",
          g_v3_caps >= 2 && A.peer.valid && B.peer.valid);
    printf("  ver 3 link: %d capability frames at ver 3\n", g_v3_caps);
}

/* ---------------- ack rung cap (ST_ACK_RUNG_MAX) ------------------------ */

/* Per-station histogram of what was built: rung x {data, no-data ack,
 * bitmap ack, CAPS}. ctx is the station. */
enum { AK_DATA, AK_NODATA, AK_BITMAP, AK_CAPS, AK_N };
static int g_ak_hist[2][AK_N][LADDER_N];
static const station_t *g_ak_who[2];

static int ak_kind(int flags)
{
    if (flags == FLAG_NO_DATA)
        return AK_NODATA;
    if (flags == FLAG_BURST_ACK)
        return AK_BITMAP;
    if (flags == FLAG_CAPS)
        return AK_CAPS;
    return AK_DATA;
}

static void ak_note(const void *ctx, int flags, int rung)
{
    int w;
    for (w = 0; w < 2; w++)
        if (ctx == g_ak_who[w])
            g_ak_hist[w][ak_kind(flags)][rung]++;
}

static int ak_build(void *ctx, const uint8_t *bits, int n, int typ,
                    int rung, int16_t *out, int out_cap)
{
    fh(bits, n, typ, rung);
    ak_note(ctx, lc_flags_of(bits), rung);
    return phy_build(ctx, bits, n, typ, rung, out, out_cap);
}

static int ak_build_burst(void *ctx, const uint8_t *blocks, int pkt_n,
                          int n_blocks, int typ, int rung, int resync_every,
                          int16_t *out, int out_cap)
{
    fh(blocks, pkt_n * n_blocks, typ, rung);
    ak_note(ctx, 0, rung);            /* a streamed window: always data */
    return phy_build_burst(ctx, blocks, pkt_n, n_blocks, typ, rung,
                           resync_every, out, out_cap);
}

/* highest rung station w built a frame of `kind` at, -1 for none */
static int ak_max(int w, int kind)
{
    int r, m = -1;
    for (r = 0; r < LADDER_N; r++)
        if (g_ak_hist[w][kind][r])
            m = r;
    return m;
}

static int ak_count(int w, int kind)
{
    int r, c = 0;
    for (r = 0; r < LADDER_N; r++)
        c += g_ak_hist[w][kind][r];
    return c;
}

/* one station owes an ack for a peer data frame; the rung it answers at */
static int ack_rung_at(int peer_req)
{
    static station_t S;
    static uint8_t bits[2600];
    static int16_t out[600000];
    station_phy_t p = { &S, ak_build, 0, 0, 0 };
    lc_word_t lc;
    uint8_t x = 'x';
    double t = 100.0;
    int n;

    station_init(&S, &p, 777);
    S.caps_disabled = 1;
    memset(g_ak_hist, 0, sizeof(g_ak_hist));
    g_ak_who[0] = &S;
    g_ak_who[1] = 0;
    memset(&lc, 0, sizeof(lc));
    lc.seq = 1;
    lc.ack = 0;
    lc.req_rung = peer_req;
    lc.snr_db = 6.0;                  /* the wire's top code: rung 12 legal */
    lc.flags = FLAG_LAST_FRAGMENT;
    station_on_decoded(&S, bits, data_encode(lc_pack(&lc), &x, 1, bits),
                       20.0, 0.0, 0, t);
    n = station_poll_tx(&S, t + 0.5, 0, out,
                        (int)(sizeof(out) / sizeof(out[0])));
    if (n <= 0 || ak_count(0, AK_NODATA) != 1)
        return -100;
    return ak_max(0, AK_NODATA);
}

static void test_ack_rung_cap(void)
{
    static station_t A, B;
    station_phy_t pa = { &A, ak_build, phy_receive, ak_build_burst,
                         phy_receive_burst };
    station_phy_t pb = { &B, ak_build, phy_receive, ak_build_burst,
                         phy_receive_burst };
    static uint8_t big[250], chat[20];  /* chat: ONE stop-and-wait frame
                                          * (a longer one bursts) */
    lc_word_t lc;
    double t = 100.0;
    int k, ok_bulk, ok_chat, r12, r10, r5, r0;

    /* unit: the cap is a min() with the controller's control rung */
    r12 = ack_rung_at(12);
    r10 = ack_rung_at(10);
    r5 = ack_rung_at(5);
    r0 = ack_rung_at(0);
    check("ack cap: a no-data ack at a rung-12/10 request goes at "
          "ST_ACK_RUNG_MAX", r12 == ST_ACK_RUNG_MAX && r10 == ST_ACK_RUNG_MAX);
    check("ack cap: a ladder below the cap is untouched (request 5 -> "
          "control rung 4, request 0 -> EXTREME)", r5 == 4 && r0 == 0);
    printf("  ack rung at request 12/10/5/0: %d/%d/%d/%d\n", r12, r10, r5, r0);

    /* system: a capability exchange, a burst transfer A->B, then a
     * stop-and-wait chat B->A, both ladders at the top. The chat fits one
     * frame: since long interactive messages burst, only a short one
     * still makes A answer with a no-data ack */
    for (k = 0; k < (int)sizeof(big); k++)
        big[k] = (uint8_t)(k * 37 + 11);
    for (k = 0; k < (int)sizeof(chat); k++)
        chat[k] = (uint8_t)('a' + k % 26);
    station_init(&A, &pa, 9191);
    station_init(&B, &pb, 1919);
    A.burst_window = B.burst_window = 8;
    A.burst_stream = B.burst_stream = 1;
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 12;
    lc.snr_db = 6.0;
    ctl_on_rx_frame(&A.ctl, 20.0, &lc, t);
    ctl_on_rx_frame(&B.ctl, 20.0, &lc, t);
    memset(g_ak_hist, 0, sizeof(g_ak_hist));
    g_ak_who[0] = &A;
    g_ak_who[1] = &B;
    station_submit(&A, big, (int)sizeof(big), QOS_BULK);
    pump(&A, &B, &t, 3000.0, 0);
    ok_bulk = B.delivered_n >= 1 && B.delivered_len[0] == (int)sizeof(big)
              && memcmp(station_delivered(&B, 0), big, sizeof(big)) == 0;
    station_submit(&B, chat, (int)sizeof(chat), QOS_INTERACTIVE);
    pump(&B, &A, &t, 6000.0, A.delivered_n);
    ok_chat = A.delivered_n >= 1
              && A.delivered_len[A.delivered_n - 1] == (int)sizeof(chat)
              && memcmp(station_delivered(&A, A.delivered_n - 1), chat,
                        sizeof(chat)) == 0;
    check("ack cap: the bulk transfer and the chat both complete",
          ok_bulk && ok_chat);
    check("ack cap: every bitmap ack, no-data ack and CAPS record of "
          "either station went at or below ST_ACK_RUNG_MAX",
          ak_max(0, AK_NODATA) <= ST_ACK_RUNG_MAX
          && ak_max(1, AK_NODATA) <= ST_ACK_RUNG_MAX
          && ak_max(0, AK_BITMAP) <= ST_ACK_RUNG_MAX
          && ak_max(1, AK_BITMAP) <= ST_ACK_RUNG_MAX
          && ak_max(0, AK_CAPS) <= ST_ACK_RUNG_MAX
          && ak_max(1, AK_CAPS) <= ST_ACK_RUNG_MAX);
    check("ack cap: the session exercised all three (bitmap ack from B, "
          "no-data ack from A, CAPS both ways)",
          ak_count(1, AK_BITMAP) > 0 && ak_count(0, AK_NODATA) > 0
          && ak_count(0, AK_CAPS) > 0 && ak_count(1, AK_CAPS) > 0);
    check("ack cap: data frames are not capped (both senders above it)",
          ak_max(0, AK_DATA) > ST_ACK_RUNG_MAX
          && ak_max(1, AK_DATA) > ST_ACK_RUNG_MAX);
    printf("  ack cap session: data max A %d / B %d; acks max no-data %d/%d, "
           "bitmap %d/%d, caps %d/%d (counts %d/%d, %d/%d, %d/%d)\n",
           ak_max(0, AK_DATA), ak_max(1, AK_DATA), ak_max(0, AK_NODATA),
           ak_max(1, AK_NODATA), ak_max(0, AK_BITMAP), ak_max(1, AK_BITMAP),
           ak_max(0, AK_CAPS), ak_max(1, AK_CAPS), ak_count(0, AK_NODATA),
           ak_count(1, AK_NODATA), ak_count(0, AK_BITMAP),
           ak_count(1, AK_BITMAP), ak_count(0, AK_CAPS), ak_count(1, AK_CAPS));
}

/* ---------------- long interactive messages ride the burst engine ------ */

/* pump(), plus one injection: `inj_msg` is submitted to A as soon as A
 * has a BULK burst engaged with its window out (an interactive message
 * arriving while a file part is on the air). Breaks once B holds
 * `want` delivered messages and A has nothing left. */
static int ib_pump(station_t *A, station_t *B, double *tp, double limit,
                   int want, const uint8_t *inj_msg, int inj_len)
{
    station_t *owner = 0;
    double t = *tp, tx_end = 0.0;
    int air_n = 0, k, frames = 0, injected = inj_msg == 0;

    while (t < limit) {
        if (owner && t >= tx_end) {
            station_t *peer = owner == A ? B : A;
            station_on_tx_end(owner, tx_end);
            for (k = 0; k < 700; k++)
                g_rxbuf[k] = nz();
            for (k = 0; k < air_n; k++)
                g_rxbuf[700 + k] = (int16_t)(g_air[k] + nz());
            for (k = 0; k < 700; k++)
                g_rxbuf[700 + air_n + k] = nz();
            packets_set_rx_addr(peer->my_id);
            station_rx_frame(peer, g_rxbuf, air_n + 1400, tx_end);
            owner = 0;
        }
        if (!injected && A->btx.active && !A->btx.prio
            && A->btx.window_left == 0) {
            station_submit(A, inj_msg, inj_len, QOS_INTERACTIVE);
            injected = 1;
        }
        if (!owner) {
            station_t *st = ((int)(t * 10) & 1) ? A : B;
            station_t *other = st == A ? B : A;
            int n = station_poll_tx(st, t, 0, g_air, 600000);
            if (!n)
                n = station_poll_tx(other, t, 0, g_air, 600000), st = other;
            if (n > 0) {
                owner = st;
                air_n = n;
                tx_end = t + (double)n / 12000.0;
                frames++;
            }
        }
        if (!owner && B->delivered_n >= want && !station_has_traffic(A))
            break;
        t += 0.1;
    }
    *tp = t;
    return frames;
}

/* two stations at the top of the ladder, counting what each builds */
static void ib_pair(station_t *A, station_t *B, station_phy_t *pa,
                    station_phy_t *pb, int a_sees_req, double t)
{
    lc_word_t lc;
    station_init(A, pa, 4242);
    station_init(B, pb, 2424);
    A->burst_window = B->burst_window = 8;
    A->burst_stream = B->burst_stream = 1;
    A->caps_disabled = B->caps_disabled = 1;
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.snr_db = 6.0;
    lc.req_rung = a_sees_req;          /* the rung A sends at */
    ctl_on_rx_frame(&A->ctl, 20.0, &lc, t);
    lc.req_rung = 12;
    ctl_on_rx_frame(&B->ctl, 20.0, &lc, t);
    memset(g_ak_hist, 0, sizeof(g_ak_hist));
    g_ak_who[0] = A;
    g_ak_who[1] = B;
}

static int ib_got(const station_t *B, int i, const uint8_t *m, int len)
{
    return i < B->delivered_n && B->delivered_len[i] == len
           && memcmp(station_delivered(B, i), m, (size_t)len) == 0;
}

/* Measured on the radio stand: a 1000-byte chat line took 38 data frames
 * and 38 acks (stop-and-wait, 27 B a frame), the same bytes as bulk one
 * streamed window and one bitmap. A long interactive message is now
 * burst when the engine is free; a short one, or one that meets a bulk
 * burst on the air, keeps the stop-and-wait path. */
static void test_interactive_burst(void)
{
    static station_t A, B;
    station_phy_t pa = { &A, ak_build, phy_receive, ak_build_burst,
                         phy_receive_burst };
    station_phy_t pb = { &B, ak_build, phy_receive, ak_build_burst,
                         phy_receive_burst };
    /* sized for the default ST_MSG_MAX (256): 250 B is 10 stop-and-wait
     * frames, or a 200 + 50 B burst */
    static uint8_t chat[250], bulk[230], small[20], after[18];
    double t = 100.0;
    int k, ok;

    for (k = 0; k < (int)sizeof(chat); k++)
        chat[k] = (uint8_t)('a' + k % 26);
    for (k = 0; k < (int)sizeof(bulk); k++)
        bulk[k] = (uint8_t)(k * 29 + 3);
    memcpy(small, "a short chat line!!!", sizeof(small));
    memcpy(after, "and then the next", sizeof(after));

    /* 1. a 250-byte chat line: one window (200 + 50 B), one bitmap */
    ib_pair(&A, &B, &pa, &pb, 12, t);
    station_submit(&A, chat, (int)sizeof(chat), QOS_INTERACTIVE);
    ib_pump(&A, &B, &t, t + 600.0, 1, 0, 0);
    ok = B.delivered_n == 1 && ib_got(&B, 0, chat, (int)sizeof(chat));
    check("interactive burst: a 250-byte chat line arrives whole, once",
          ok);
    check("interactive burst: ... as one window (2 fragments) and one "
          "bitmap, no stop-and-wait acks",
          ak_count(0, AK_DATA) == 2 && ak_count(1, AK_BITMAP) == 1
          && ak_count(1, AK_NODATA) == 0);
    check("interactive burst: counted as an INTERACTIVE delivery",
          A.stats.msgs_acked[QOS_INTERACTIVE] == 1
          && A.stats.msgs_acked[QOS_BULK] == 0 && !A.btx.active
          && !A.cur_prio.active);
    printf("  interactive burst 250 B: A data %d, B bitmap %d, "
           "B no-data acks %d\n", ak_count(0, AK_DATA),
           ak_count(1, AK_BITMAP), ak_count(1, AK_NODATA));

    /* 2. one frame's worth stays stop-and-wait */
    ib_pair(&A, &B, &pa, &pb, 12, t);
    station_submit(&A, small, (int)sizeof(small), QOS_INTERACTIVE);
    ib_pump(&A, &B, &t, t + 300.0, 1, 0, 0);
    check("interactive burst: a one-frame chat line stays stop-and-wait "
          "(one no-data ack, no bitmap)",
          ib_got(&B, 0, small, (int)sizeof(small))
          && ak_count(1, AK_NODATA) == 1 && ak_count(1, AK_BITMAP) == 0);

    /* 3. strict priority: queued after bulk, the chat still goes first */
    ib_pair(&A, &B, &pa, &pb, 12, t);
    station_submit(&A, bulk, (int)sizeof(bulk), QOS_BULK);
    station_submit(&A, chat, (int)sizeof(chat), QOS_INTERACTIVE);
    ib_pump(&A, &B, &t, t + 900.0, 2, 0, 0);
    check("interactive burst: goes ahead of the bulk message queued "
          "before it, and both arrive",
          B.delivered_n == 2 && ib_got(&B, 0, chat, (int)sizeof(chat))
          && ib_got(&B, 1, bulk, (int)sizeof(bulk))
          && A.stats.msgs_acked[QOS_INTERACTIVE] == 1
          && A.stats.msgs_acked[QOS_BULK] == 1);

    /* 4. a BULK burst already on the air is not interrupted (its next
     * window follows each bitmap -- unchanged by this): the chat waits
     * for that message, then goes, as a burst, AHEAD of the next bulk
     * message queued before it. Rung 5 (25-byte fragments) and a window
     * of 4 make each bulk message several windows long */
    ib_pair(&A, &B, &pa, &pb, 5, t);
    A.burst_window = 4;
    station_submit(&A, bulk, (int)sizeof(bulk), QOS_BULK);
    station_submit(&A, small, (int)sizeof(small) - 1, QOS_BULK);
    ib_pump(&A, &B, &t, t + 1500.0, 3, chat, 200);
    check("interactive burst: a chat during a bulk burst waits for that "
          "message, then goes ahead of the next bulk one; all intact",
          B.delivered_n == 3 && ib_got(&B, 0, bulk, (int)sizeof(bulk))
          && ib_got(&B, 1, chat, 200)
          && ib_got(&B, 2, small, (int)sizeof(small) - 1)
          && A.stats.msgs_acked[QOS_INTERACTIVE] == 1
          && A.stats.msgs_acked[QOS_BULK] == 2);

    /* 5. TAKEOVER: started stop-and-wait below BURST_MIN_RUNG (the
     * EXTREME/ROBUST bootstrap), burst once the ladder climbs. The
     * burst resends from byte 0 behind a sequence jump; the peer must
     * deliver it whole, once, and the next message alone -- not glued
     * onto the abandoned stop-and-wait head it still holds */
    ib_pair(&A, &B, &pa, &pb, 2, t);
    station_submit(&A, chat, (int)sizeof(chat), QOS_INTERACTIVE);
    ib_pump(&A, &B, &t, t + 1200.0, 1, 0, 0);
    ok = B.delivered_n == 1 && ib_got(&B, 0, chat, (int)sizeof(chat));
    station_submit(&A, after, (int)sizeof(after), QOS_INTERACTIVE);
    ib_pump(&A, &B, &t, t + 300.0, 2, 0, 0);
    check("interactive burst: taken over from stop-and-wait when the "
          "ladder climbs, delivered whole and once; the next message "
          "arrives alone",
          ok && B.delivered_n == 2
          && ib_got(&B, 1, after, (int)sizeof(after))
          && ak_count(1, AK_BITMAP) >= 1 && ak_count(1, AK_NODATA) >= 1);
}

/* Nobody answers: the burst is dropped at the retransmission limit like
 * any message, counted under ITS class, and the station is free. */
static void test_interactive_burst_giveup(void)
{
    static station_t C;
    static int16_t air[600000];
    static uint8_t chat[250];
    station_phy_t phy = { 0, stub_build, 0, stub_build_burst, 0 };
    lc_word_t lc;
    double t = 100.0;
    int k, bursts = 0;

    station_init(&C, &phy, 31);
    C.caps_disabled = 1;
    C.burst_window = 8;
    C.burst_stream = 1;
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 12;
    lc.snr_db = 6.0;
    ctl_on_rx_frame(&C.ctl, 20.0, &lc, t);
    for (k = 0; k < (int)sizeof(chat); k++)
        chat[k] = (uint8_t)k;
    station_submit(&C, chat, (int)sizeof(chat), QOS_INTERACTIVE);
    for (k = 0; k < 20000 && C.stats.msgs_dropped[QOS_INTERACTIVE] == 0;
         k++) {
        int n = station_poll_tx(&C, t, 0, air, 600000);
        if (n > 0) {
            bursts += C.btx.active && C.btx.prio;
            t += (double)n / 12000.0;
            station_on_tx_end(&C, t);
        }
        t += 0.5;
    }
    check("interactive burst: unanswered, dropped at the limit as an "
          "INTERACTIVE message, and the station is left idle",
          bursts > 0 && C.stats.msgs_dropped[QOS_INTERACTIVE] == 1
          && C.stats.msgs_dropped[QOS_BULK] == 0 && !C.btx.active
          && !C.cur_prio.active && !station_has_traffic(&C));
}

/* ---------------- station addressing ----------------
 * A PHY-less harness for three stations on one channel: a frame goes to
 * the station its header names (packets.c fails it at every other
 * receiver, which test_tx pins), so delivery here is by the tx address
 * the station set for the build. */
#define AD_MAX 3
typedef struct { int rx, src, len; uint32_t h; } ad_rec_t;
static ad_rec_t g_ad_rec[64];
static int g_ad_n, g_ad_mute[AD_MAX], g_ad_nodata[AD_MAX];
static int g_ad_to_other[AD_MAX];          /* frames to a non-watched dst */
static int g_ad_watch = -1;                /* count frames not to this id */
static uint8_t g_ad_saved[2600];
static int g_ad_saved_n;
static station_t g_SA, g_SB, g_SC;

static uint32_t ad_hash(const uint8_t *p, int n)
{
    uint32_t h = 2166136261u;
    int i;
    for (i = 0; i < n; i++)
        h = (h ^ p[i]) * 16777619u;
    return h;
}

static int ad_idx(const station_t *S, int id)
{
    int i;
    for (i = 0; i < ST_PEERS; i++)
        if (S->peers[i].id == id)
            return i;
    return 0;
}

static void ad_init(station_t *S, uint64_t seed, int id, double t)
{
    lb_init(S, seed, 0, t);
    station_set_id(S, id);
}

/* make `id` S's active peer and give that link a climbed ladder */
static void ad_link(station_t *S, int id, int rung, double t)
{
    station_select(S, id, t);
    S->ctl.peer_req = rung;
    S->ctl.peer_report_db = 20.0;
    S->ctl.peer_req_time = t;
}

static void ad_collect(station_t *S)
{
    int i;
    for (i = 0; i < S->delivered_n; i++)
        if (g_ad_n < 64) {
            ad_rec_t *r = &g_ad_rec[g_ad_n++];
            r->rx = S->my_id;
            r->src = station_delivered_src(S, i);
            r->len = S->delivered_len[i];
            r->h = ad_hash(station_delivered(S, i), r->len);
        }
    station_delivered_reset(S);
}

static int ad_count(int rx, int src, int len, uint32_t h)
{
    int i, c = 0;
    for (i = 0; i < g_ad_n; i++)
        if (g_ad_rec[i].rx == rx && g_ad_rec[i].src == src
            && g_ad_rec[i].len == len && g_ad_rec[i].h == h)
            c++;
    return c;
}

static int ad_count_from(int rx, int src)
{
    int i, c = 0;
    for (i = 0; i < g_ad_n; i++)
        if (g_ad_rec[i].rx == rx && g_ad_rec[i].src == src)
            c++;
    return c;
}

static void ad_deliver(station_t **all, int n, int from, double t)
{
    int j;
    for (j = 0; j < n; j++)
        if (j != from && !g_ad_mute[j] && all[j]->my_id == g_lb_dst) {
            station_on_decoded(all[j], g_lb_bits, g_lb_n, 10.0, 0.0, 0, t);
            ad_collect(all[j]);
        }
}

/* every station polls once; a frame reaches the station its header names */
static int ad_round(station_t **all, int n, double *t)
{
    static int16_t out[16];
    int i, any = 0;
    for (i = 0; i < n; i++) {
        int k;
        if (g_ad_mute[i])
            continue;
        k = station_poll_tx(all[i], *t, 0, out, 16);
        if (k <= 0)
            continue;
        any = 1;
        *t += (double)k / 12000.0;
        station_on_tx_end(all[i], *t);
        if (lb_flags() == FLAG_NO_DATA)
            g_ad_nodata[i]++;
        if (g_ad_watch >= 0 && g_lb_dst != g_ad_watch)
            g_ad_to_other[i]++;
        if (lb_flags() == FLAG_BURST_DATA) {
            memcpy(g_ad_saved, g_lb_bits, (size_t)g_lb_n);
            g_ad_saved_n = g_lb_n;
        }
        ad_deliver(all, n, i, *t);
    }
    if (!any)
        *t += 0.25;
    return any;
}

static int ad_busy(station_t **all, int n)
{
    int i;
    for (i = 0; i < n; i++)
        if (!g_ad_mute[i]
            && (station_wants_tx(all[i]) || all[i]->await_until >= 0.0))
            return 1;
    return 0;
}

static void ad_run(station_t **all, int n, double *t, int limit)
{
    int k, quiet = 0;
    for (k = 0; k < limit && quiet < 40; k++) {
        ad_round(all, n, t);
        quiet = ad_busy(all, n) ? 0 : quiet + 1;
    }
}

static void ad_reset(void)
{
    g_ad_n = 0;
    g_ad_saved_n = 0;
    g_ad_watch = -1;
    memset(g_ad_mute, 0, sizeof(g_ad_mute));
    memset(g_ad_nodata, 0, sizeof(g_ad_nodata));
    memset(g_ad_to_other, 0, sizeof(g_ad_to_other));
    g_lb_len = 1200;
}

static void test_addr_pair(void)
{
    station_t *all[2];
    static uint8_t big[250];
    double t = 100.0;
    int k;
    all[0] = &g_SA;
    all[1] = &g_SB;
    ad_reset();
    for (k = 0; k < 250; k++)
        big[k] = (uint8_t)(k * 7 + 3);
    ad_init(&g_SA, 201, 1, t);
    ad_init(&g_SB, 202, 2, t);
    g_SA.burst_window = 8;
    check("addressing: a message with no destination is refused",
          station_submit(&g_SA, (const uint8_t *)"x", 1, QOS_INTERACTIVE)
              == -1
          && station_submit_to(&g_SA, 1, (const uint8_t *)"x", 1,
                               QOS_INTERACTIVE) == -1);
    station_set_dst(&g_SA, 2);
    station_set_dst(&g_SB, 1);
    ad_link(&g_SA, 2, 11, t);
    ad_link(&g_SB, 1, 11, t);
    station_submit(&g_SA, (const uint8_t *)"hello B", 7, QOS_INTERACTIVE);
    check("addressing: (test) the bulk message fits ST_MSG_MAX",
          station_submit(&g_SA, big, 250, QOS_BULK) == 0);
    station_submit(&g_SB, (const uint8_t *)"hello A", 7, QOS_INTERACTIVE);
    ad_run(all, 2, &t, 4000);
    check("addressing: ids 1/2 deliver chat and a burst both ways, source "
          "named",
          ad_count(2, 1, 7, ad_hash((const uint8_t *)"hello B", 7)) == 1
          && ad_count(2, 1, 250, ad_hash(big, 250)) == 1
          && ad_count(1, 2, 7, ad_hash((const uint8_t *)"hello A", 7)) == 1
          && g_ad_n == 3 && g_SA.stats.last_burst_win > 0);
    check("addressing: nothing refused, dropped or busy between two",
          g_SA.stats.rx_refused + g_SB.stats.rx_refused == 0
          && g_SA.stats.rx_busy_drops + g_SB.stats.rx_busy_drops == 0
          && g_SA.stats.dropped + g_SB.stats.dropped == 0
          && g_SA.pool_used + g_SB.pool_used == 0);
}

/* C calls B while A's bulk is mid-transfer to B: dropped, then served;
 * no duplicate, nothing lost; B's link memory for A survives the switch
 * and a re-sent block of A's finished transfer is not delivered twice */
static void test_addr_third(void)
{
    station_t *all[3];
    static uint8_t big[250];
    double t = 100.0;
    int k, from_a;
    all[0] = &g_SA;
    all[1] = &g_SB;
    all[2] = &g_SC;
    ad_reset();
    for (k = 0; k < 250; k++)
        big[k] = (uint8_t)(k * 13 + 1);
    ad_init(&g_SA, 211, 1, t);
    ad_init(&g_SB, 212, 2, t);
    ad_init(&g_SC, 213, 3, t);
    g_SA.burst_window = 8;
    ad_link(&g_SA, 2, 11, t);
    ad_link(&g_SB, 1, 11, t);
    ad_link(&g_SC, 2, 11, t);
    station_submit_to(&g_SA, 2, big, 250, QOS_BULK);
    station_submit_to(&g_SC, 2, (const uint8_t *)"C here", 6,
                      QOS_INTERACTIVE);
    ad_run(all, 3, &t, 6000);
    check("addressing: a third station is dropped mid-transfer, then served",
          g_SB.stats.rx_busy_drops > 0
          && ad_count(2, 1, 250, ad_hash(big, 250)) == 1
          && ad_count(2, 3, 6, ad_hash((const uint8_t *)"C here", 6)) == 1
          && g_ad_n == 2 && g_SC.stats.dropped == 0
          && g_SA.stats.dropped == 0);

    /* A's last streamed/per-frame block again, after B talked to C */
    from_a = ad_count_from(2, 1);
    if (g_ad_saved_n > 0) {
        g_lb_dst = 2;
        memcpy(g_lb_bits, g_ad_saved, (size_t)g_ad_saved_n);
        g_lb_n = g_ad_saved_n;
        ad_deliver(all, 3, 0, t);
    }
    check("addressing: a finished transfer's block re-sent after a switch "
          "is not delivered twice",
          g_ad_saved_n > 0 && ad_count_from(2, 1) == from_a
          && g_SB.peer_id == 1);
}

/* going back to a peer resumes its ladder instead of re-bootstrapping */
static void test_addr_memory(void)
{
    station_t *all[3];
    double t = 100.0;
    int r_b, back_rung = -1, k;
    all[0] = &g_SA;
    all[1] = &g_SB;
    all[2] = &g_SC;
    ad_reset();
    ad_init(&g_SA, 221, 1, t);
    ad_init(&g_SB, 222, 2, t);
    ad_init(&g_SC, 223, 3, t);
    ad_link(&g_SA, 2, 11, t);
    station_submit_to(&g_SA, 2, (const uint8_t *)"one", 3, QOS_INTERACTIVE);
    ad_run(all, 3, &t, 2000);
    r_b = station_tx_rung(&g_SA, t);
    station_submit_to(&g_SA, 3, (const uint8_t *)"two", 3, QOS_INTERACTIVE);
    ad_run(all, 3, &t, 2000);
    station_submit_to(&g_SA, 2, (const uint8_t *)"three", 5,
                      QOS_INTERACTIVE);
    for (k = 0; k < 400 && back_rung < 0; k++) {
        static int16_t out[16];
        int n = station_poll_tx(&g_SA, t, 0, out, 16);
        if (n > 0 && g_lb_dst == 2 && lb_flags() != FLAG_NO_DATA)
            back_rung = g_lb_rung;
        if (n > 0) {
            t += (double)n / 12000.0;
            station_on_tx_end(&g_SA, t);
            ad_deliver(all, 3, 0, t);
        } else {
            ad_round(all + 1, 2, &t);
        }
    }
    check("addressing: the ladder for a peer survives talking to another",
          r_b >= 10 && back_rung >= r_b - 1
          && ad_count(3, 1, 3, ad_hash((const uint8_t *)"two", 3)) == 1);
}

/* B has half of A's stop-and-wait message when A goes silent; C's call
 * expires it; A's continuation is refused until A gives up and jumps;
 * A's next message then arrives whole and nothing headless ever does */
static void test_addr_stale_partial(void)
{
    station_t *all[3];
    static uint8_t msg[100];
    double t = 100.0;
    int k;
    all[0] = &g_SA;
    all[1] = &g_SB;
    all[2] = &g_SC;
    ad_reset();
    for (k = 0; k < 100; k++)
        msg[k] = (uint8_t)(200 - k);
    ad_init(&g_SA, 231, 1, t);
    ad_init(&g_SB, 232, 2, t);
    ad_init(&g_SC, 233, 3, t);
    station_submit_to(&g_SA, 2, msg, 100, QOS_BULK);
    for (k = 0; k < 2000 && g_SB.assembly_len[0] < 40; k++)
        ad_round(all, 3, &t);
    g_ad_mute[0] = 1;                       /* A goes silent */
    t += 400.0;
    station_submit_to(&g_SC, 2, (const uint8_t *)"C calls", 7,
                      QOS_INTERACTIVE);
    ad_run(all, 3, &t, 3000);
    check("addressing: a silent peer's partial is expired for a caller",
          ad_count(2, 3, 7, ad_hash((const uint8_t *)"C calls", 7)) == 1
          && g_SB.stats.rx_discards >= 1
          && g_SB.peers[ad_idx(&g_SB, 1)].rx_poison);
    g_ad_mute[0] = 0;                       /* A is back, mid-message */
    ad_run(all, 3, &t, 20000);
    station_submit_to(&g_SA, 2, (const uint8_t *)"after", 5,
                      QOS_INTERACTIVE);
    ad_run(all, 3, &t, 5000);
    check("addressing: its continuation is refused until it gives up, "
          "then the next message is whole",
          g_SA.stats.dropped == 1
          && ad_count_from(2, 1) == 1
          && ad_count(2, 1, 5, ad_hash((const uint8_t *)"after", 5)) == 1);
}

/* each QUIET term alone keeps the station from switching */
static void test_addr_quiet(void)
{
    station_t *all[2];
    static station_t base;
    double t = 100.0;
    int k, ok = 1;
    all[0] = &g_SA;
    all[1] = &g_SB;
    ad_reset();
    ad_init(&g_SA, 241, 1, t);
    ad_init(&g_SB, 242, 2, t);
    station_submit_to(&g_SB, 1, (const uint8_t *)"hi", 2, QOS_INTERACTIVE);
    ad_run(all, 2, &t, 2000);
    base = g_SA;                            /* A: active peer 2, quiet */
    for (k = 0; k < 14; k++) {
        g_SA = base;
        switch (k) {
        case 0: g_SA.pending.active = 1; break;
        case 1: g_SA.cur_prio.active = 1; break;
        case 2: g_SA.cur_bulk.active = 1; break;
        case 3: g_SA.btx.active = 1; break;
        case 4: g_SA.brx.active = 1; g_SA.brx.done = 0; break;
        case 5: g_SA.brx.ack_due = 1; break;
        case 6: g_SA.reply_due = 1; break;
        case 7: g_SA.caps_reply_due = 1; break;
        case 8: g_SA.caps_inflight = 1; break;
        case 9: g_SA.caps_kick = 1; break;
        case 10: g_SA.await_until = t + 5.0; break;
        case 11: g_SA.assembly_len[0] = 5; break;
        case 12: g_SA.assembly_len[1] = 5; break;
        default: break;                     /* 13: nothing set */
        }
        if ((station_select(&g_SA, 3, t + 1.0) == 1) != (k == 13))
            ok = 0;
        if (k < 13 && g_SA.peer_id != 2)
            ok = 0;
    }
    g_SA = base;
    check("addressing: every quiet term alone blocks a switch", ok);
}

/* a message queued for C neither blocks A's burst to B nor makes A emit
 * no-data frames; it goes once B's transfer is done */
static void test_addr_queue(void)
{
    station_t *all[3];
    static uint8_t big[240];
    double t = 100.0;
    int k;
    all[0] = &g_SA;
    all[1] = &g_SB;
    all[2] = &g_SC;
    ad_reset();
    for (k = 0; k < 240; k++)
        big[k] = (uint8_t)k;
    ad_init(&g_SA, 251, 1, t);
    ad_init(&g_SB, 252, 2, t);
    ad_init(&g_SC, 253, 3, t);
    g_SA.burst_window = 8;
    ad_link(&g_SA, 2, 11, t);
    station_submit_to(&g_SA, 2, big, 240, QOS_BULK);
    station_submit_to(&g_SA, 3, (const uint8_t *)"later", 5,
                      QOS_INTERACTIVE);
    g_ad_watch = 2;
    for (k = 0; k < 4000 && !ad_count_from(2, 1); k++)
        ad_round(all, 3, &t);
    check("addressing: a message for C does not stall the burst to B",
          ad_count(2, 1, 240, ad_hash(big, 240)) == 1
          && g_ad_to_other[0] == 0 && g_SA.stats.last_burst_win > 0);
    g_ad_watch = -1;
    ad_run(all, 3, &t, 4000);
    check("addressing: ... then goes, and A never sent a no-data frame",
          ad_count(3, 1, 5, ad_hash((const uint8_t *)"later", 5)) == 1
          && g_ad_nodata[0] == 0);
}

static void test_addr_drop_and_table(void)
{
    station_t *all[2];
    double t = 100.0;
    int k, ok = 1;
    all[0] = &g_SB;
    all[1] = &g_SC;
    ad_reset();
    ad_init(&g_SA, 261, 1, t);
    station_submit_to(&g_SA, 2, (const uint8_t *)"b", 1, QOS_BULK);
    station_submit_to(&g_SA, 3, (const uint8_t *)"c", 1, QOS_INTERACTIVE);
    station_select(&g_SA, 4, t);
    station_select(&g_SA, 5, t);            /* 4 saved, 5 active */
    g_SA.peers[ad_idx(&g_SA, 4)].caps_kick = 1;    /* kicked, inactive */
    ok &= station_wants_tx(&g_SA);
    station_drop_traffic(&g_SA);
    check("addressing: dropping traffic clears every peer",
          !station_wants_tx(&g_SA) && g_SA.pool_used == 0);

    /* B's table: 8 callers fill it, a 9th is refused while they are
     * fresh, and taken once they have been idle past the forget time */
    ad_init(&g_SB, 262, 2, t);
    for (k = 0; k < ST_PEERS; k++) {
        ad_init(&g_SC, 263 + k, 10 + k, t);
        station_submit_to(&g_SC, 2, (const uint8_t *)"x", 1,
                          QOS_INTERACTIVE);
        ad_run(all, 2, &t, 2000);
        if (ad_count_from(2, 10 + k) != 1)
            ok = 0;
    }
    ad_init(&g_SC, 280, 30, t);
    station_submit_to(&g_SC, 2, (const uint8_t *)"y", 1, QOS_INTERACTIVE);
    ad_run(all, 2, &t, 4000);
    check("addressing: a full table of fresh peers refuses a new one",
          ok && ad_count_from(2, 30) == 0 && g_SB.stats.rx_refused > 0
          && g_SC.stats.dropped == 1);
    t += ST_PEER_FORGET_S + 10.0;
    station_submit_to(&g_SC, 2, (const uint8_t *)"z", 1, QOS_INTERACTIVE);
    g_SC.peer_lost = 0;
    ad_run(all, 2, &t, 4000);
    check("addressing: ... and takes it once the others are forgotten",
          ad_count(2, 30, 1, ad_hash((const uint8_t *)"z", 1)) == 1);
}

static int g_ad_trims;
static void ad_trim(void *ctx, double hz) { (void)ctx; (void)hz; g_ad_trims++; }

static void test_addr_misc(void)
{
    station_t *all[2];
    static station_t U;
    uint8_t pl[8], bits[200];
    int n, ack = 0, ok = 1, anchor;
    double t = 100.0;
    all[0] = &g_SA;
    all[1] = &g_SB;
    ad_reset();

    /* a source id >= 128 must not read as the streamed marker */
    ad_init(&g_SB, 271, 2, t);
    lb_init(&U, 272, 0, t);
    {
        lc_word_t lc;
        memset(&lc, 0, sizeof(lc));
        lc.flags = FLAG_BURST_DATA;
        pl[0] = 200;                   /* src */
        pl[1] = 5;                     /* idx 5, not streamed */
        pl[2] = 0x80 | 10;             /* ack request, 10 fragments */
        pl[3] = 4;
        pl[4] = pl[5] = pl[6] = pl[7] = 0;
        n = data_encode(lc_pack(&lc), pl, 8, bits);
        ok &= station_frame_streamed(&g_SB, bits, n, &ack) == 0 && ack == 1;
        ok &= station_frame_streamed(&U, bits, n, 0) == 1; /* the hazard */
        pl[1] = 5 | BURST_SUB_STREAMED;
        n = data_encode(lc_pack(&lc), pl, 8, bits);
        ok &= station_frame_streamed(&g_SB, bits, n, 0) == 1;
        ok &= station_frame_src(&g_SB, bits, n) == 200;
    }
    check("addressing: a source id >= 128 does not read as 'streamed'", ok);

    /* AFC: addressed, only the anchor asks for corrections */
    for (anchor = 0; anchor < 2; anchor++) {
        lc_word_t lc;
        uint32_t v = 0;
        int i;
        static int16_t out[16];
        ad_init(&g_SA, 273, 1, t);
        station_set_freq_trim(&g_SA, ad_trim, 0, 150.0, anchor);
        ad_link(&g_SA, 2, 11, t);
        g_SA.has_cfo = 1;
        g_SA.last_cfo_hz = 50.0;
        station_submit_to(&g_SA, 2, (const uint8_t *)"f", 1,
                          QOS_INTERACTIVE);
        station_poll_tx(&g_SA, t, 0, out, 16);
        for (i = 0; i < 20; i++)
            v = (v << 1) | (g_lb_bits[i] & 1);
        lc_unpack(v, &lc);
        if ((lc.freq_corr_hz != 0.0) != anchor)
            ok = 0;
    }
    check("addressing: only the AFC anchor asks for corrections", ok);

    /* a timeout while other stations held the channel is forgiven */
    {
        int busy, losses[2];
        static int16_t out[16];
        for (busy = 0; busy < 2; busy++) {
            int k;
            ad_init(&g_SA, 274, 1, t);
            ad_link(&g_SA, 2, 11, t);
            station_submit_to(&g_SA, 2, (const uint8_t *)"q", 1,
                              QOS_INTERACTIVE);
            double au, tt;
            n = station_poll_tx(&g_SA, t, 0, out, 16);
            station_on_tx_end(&g_SA, t + (double)n / 12000.0);
            au = g_SA.await_until;        /* nobody answers */
            for (k = 0, tt = t; busy && tt < au + 5.0; tt += 0.25, k++)
                station_poll_tx(&g_SA, tt, 1, out, 16);
            station_poll_tx(&g_SA, au + 5.0, 0, out, 16);
            losses[busy] = g_SA.ctl.consecutive_losses;
        }
        check("addressing: a timeout behind other stations' traffic is "
              "not charged to the ladder",
              losses[0] == 1 && losses[1] == 0);
    }

    /* the capability handshake runs with the source byte in front */
    ad_init(&g_SA, 275, 1, t);
    ad_init(&g_SB, 276, 2, t);
    g_SA.caps_disabled = 0;
    g_SB.caps_disabled = 0;
    ad_link(&g_SA, 2, 11, t);
    station_submit_to(&g_SA, 2, (const uint8_t *)"bulk", 4, QOS_BULK);
    ad_run(all, 2, &t, 3000);
    check("addressing: the capability records cross with the source byte",
          g_SA.peer.valid && g_SA.peer.msg_max == ST_MSG_MAX
          && g_SB.peer.valid && g_SB.peer.msg_max == ST_MSG_MAX
          && ad_count(2, 1, 4, ad_hash((const uint8_t *)"bulk", 4)) == 1);
    packets_set_tx_addr(0);
    packets_set_rx_addr(0);
}

/* addressing over the real fixed PHY: the destination in the header
 * seed, the source byte in front of a STREAMED burst, and a third
 * station on the channel that hears every frame and decodes none */
static int g_ad_streams;
static void ad_diag(void *ctx, int ev, int a, int b, int c, int d, double t)
{
    (void)ctx; (void)a; (void)b; (void)c; (void)d; (void)t;
    if (ev == ST_EV_BURST_STREAM)
        g_ad_streams++;
}

static void test_addr_phy(void)
{
    static station_t A, B, E;
    station_phy_t p = { 0, phy_build, phy_receive, phy_build_burst,
                        phy_receive_burst };
    static uint8_t big[250];
    lc_word_t lc;
    double t = 100.0;
    int k;

    for (k = 0; k < 250; k++)
        big[k] = (uint8_t)(k * 29 + 11);
    station_init(&A, &p, 4343);
    station_init(&B, &p, 3434);
    station_init(&E, &p, 5353);
    A.burst_window = B.burst_window = 8;
    A.burst_stream = B.burst_stream = 1;
    station_set_id(&A, 1);
    station_set_id(&B, 2);
    station_set_id(&E, 3);
    station_set_dst(&A, 2);
    station_select(&A, 2, t);
    station_select(&B, 1, t);
    memset(&lc, 0, sizeof(lc));
    lc.flags = FLAG_NO_DATA;
    lc.req_rung = 5;
    lc.snr_db = -4.0;
    ctl_on_rx_frame(&A.ctl, -4.0, &lc, t);
    ctl_on_rx_frame(&B.ctl, -4.0, &lc, t);
    g_ad_streams = 0;
    station_set_diag(&A, ad_diag, 0);
    station_submit(&A, big, 250, QOS_BULK);
    g_eaves = &E;
    pump(&A, &B, &t, 3000.0, 0);
    g_eaves = 0;
    check("addressing over the PHY: a streamed burst from id 1 reaches id 2 "
          "whole",
          B.delivered_n >= 1 && B.delivered_len[0] == 250
          && memcmp(station_delivered(&B, 0), big, 250) == 0
          && station_delivered_src(&B, 0) == 1 && g_ad_streams > 0);
    check("addressing over the PHY: a third station decodes none of it",
          E.stats.rx_frames == 0 && E.delivered_n == 0);
    packets_set_rx_addr(0);
    packets_set_tx_addr(0);
}

/* addressing over the host protocol (usb_modem.c): the config keys,
 * SUBMIT_TO, the source event riding with its message, PEERS, and the
 * status bytes */
#define UF_MAX 16
static struct { uint8_t type; int len; uint8_t d[400]; } g_uf[UF_MAX];
static int g_uf_n;

static void uf_sink(void *ctx, uint8_t type, const uint8_t *p, int len)
{
    (void)ctx;
    if (g_uf_n >= UF_MAX)
        return;
    g_uf[g_uf_n].type = type;
    g_uf[g_uf_n].len = len;
    memcpy(g_uf[g_uf_n].d, p, (size_t)(len < 400 ? len : 400));
    g_uf_n++;
}

static void uf_cmd(usb_modem_t *M, uint8_t type, const uint8_t *p, int n)
{
    uint8_t f[UP_FRAME_LEN(300)];
    int k = up_encode(type, p, n, f, (int)sizeof(f));
    usb_modem_rx(M, f, k);
}

static void uf_cfg(usb_modem_t *M, int key, int v)
{
    uint8_t p[5];
    p[0] = (uint8_t)key;
    p[1] = (uint8_t)v; p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v >> 16); p[4] = (uint8_t)(v >> 24);
    uf_cmd(M, UP_CMD_CONFIG, p, 5);
}

static void uf_drain(usb_modem_t *M)
{
    static uint8_t out[UM_TXQ];
    static up_parser_t par;
    int n = usb_modem_poll(M, out, (int)sizeof(out));
    g_uf_n = 0;
    up_parser_init(&par);
    up_parser_push(&par, out, n, uf_sink, 0);
}

static int uf_find(uint8_t type)
{
    int i;
    for (i = 0; i < g_uf_n; i++)
        if (g_uf[i].type == type)
            return i;
    return -1;
}

/* T (id 7) and g_SA (id 5) talk until g_SA has delivered something;
 * the host has not drained it yet */
static void uf_exchange(station_t *T, double *t)
{
    static int16_t out[16];
    int k, w;
    for (k = 0; k < 400 && g_SA.delivered_n == 0; k++) {
        int any = 0;
        for (w = 0; w < 2; w++) {
            station_t *S = w ? &g_SA : T, *R = w ? T : &g_SA;
            int n = station_poll_tx(S, *t, 0, out, 16);
            if (n <= 0)
                continue;
            any = 1;
            *t += (double)n / 12000.0;
            station_on_tx_end(S, *t);
            if (g_lb_dst == R->my_id)
                station_on_decoded(R, g_lb_bits, g_lb_n, 10.0, 0.0, 0, *t);
        }
        if (!any)
            *t += 0.25;
    }
}

static void test_addr_usb(void)
{
    static usb_modem_t M;
    static station_t T;
    uint8_t uid[12], p[8];
    up_info_t info;
    up_status_t s;
    double t = 100.0;
    int i, ok;

    memset(uid, 0, sizeof(uid));
    lb_init(&g_SA, 301, 0, t);
    usb_modem_init(&M, &g_SA, uid, 0x0102, 0);
    uf_cmd(&M, UP_CMD_INFO, 0, 0);
    uf_drain(&M);
    i = uf_find(UP_RSP_INFO);
    check("addressing over USB: INFO decodes, msg_max is ST_MSG_MAX",
          i >= 0 && up_decode_info(g_uf[i].d, g_uf[i].len, &info) == 0
          && info.msg_max == ST_MSG_MAX && !(info.caps & (1u << 5)));

    /* off: SUBMIT_TO is refused with a reason, SUBMIT works as ever */
    p[0] = 7; p[1] = 1; p[2] = 'x';
    uf_cmd(&M, UP_CMD_SUBMIT_TO, p, 3);
    uf_drain(&M);
    check("addressing over USB: SUBMIT_TO is refused while addressing is "
          "off", uf_find(UP_EVT_LOG) >= 0 && g_SA.qcount[1] == 0);

    uf_cfg(&M, UP_CFG_STATION_ID, 5);
    p[0] = 1; p[1] = 'a';
    uf_cmd(&M, UP_CMD_SUBMIT, p, 2);
    uf_drain(&M);
    check("addressing over USB: a plain SUBMIT with no peer set is refused",
          g_SA.my_id == 5 && uf_find(UP_EVT_LOG) >= 0
          && g_SA.qcount[1] == 0);
    uf_cfg(&M, UP_CFG_PEER, 7);
    uf_cmd(&M, UP_CMD_SUBMIT, p, 2);
    p[0] = 9; p[1] = 1; p[2] = 'b';
    uf_cmd(&M, UP_CMD_SUBMIT_TO, p, 3);
    p[0] = 5;                                   /* our own id */
    uf_cmd(&M, UP_CMD_SUBMIT_TO, p, 3);
    uf_drain(&M);
    check("addressing over USB: SUBMIT goes to the peer, SUBMIT_TO to its "
          "dst, our own id is refused",
          g_SA.qcount[1] == 2 && g_SA.qdst[1][g_SA.qhead[1]] == 7
          && g_SA.qdst[1][(g_SA.qhead[1] + 1) % ST_MAX_MSGS] == 9
          && uf_find(UP_EVT_LOG) >= 0);
    station_drop_traffic(&g_SA);

    /* a message from station 7 reaches the host behind its source */
    lb_init(&T, 302, 0, t);
    station_set_id(&T, 7);
    station_submit_to(&T, 5, (const uint8_t *)"from seven", 10,
                      QOS_INTERACTIVE);
    uf_exchange(&T, &t);
    M.now = t;
    usb_modem_tick(&M, t, 1);
    uf_drain(&M);
    i = uf_find(UP_EVT_MSG_FROM);
    ok = i >= 0 && i + 1 < g_uf_n && g_uf[i].len == UP_MSG_FROM_LEN
         && g_uf[i].d[0] == 7
         && memcmp(g_uf[i].d + 1, "                ", 16) == 0
         && g_uf[i + 1].type == UP_EVT_MESSAGE && g_uf[i + 1].len == 11
         && memcmp(g_uf[i + 1].d + 1, "from seven", 10) == 0;
    check("addressing over USB: MSG_FROM (id, no callsign declared: "
          "blank) rides immediately before its message", ok);
    i = uf_find(UP_EVT_STATUS);
    check("addressing over USB: status carries station_id, dst and the "
          "active peer",
          i >= 0 && g_uf[i].len == UP_STATUS_LEN
          && up_decode_status(g_uf[i].d, g_uf[i].len, &s) == 0
          && s.station_id == 5 && s.dst == 7 && s.active == 7);

    uf_cmd(&M, UP_CMD_PEERS, 0, 0);
    uf_drain(&M);
    i = uf_find(UP_EVT_PEERS);
    check("addressing over USB: PEERS lists station 7, active, heard",
          i >= 0 && g_uf[i].d[0] == 1
          && g_uf[i].len == 1 + UP_PEER_ENTRY_LEN && g_uf[i].d[1] == 7
          && (g_uf[i].d[2] & 1) && g_uf[i].d[7] == 0 && g_uf[i].d[9] >= 1);

    /* no room for the pair: neither half goes, the loss is counted */
    station_submit_to(&T, 5, (const uint8_t *)"again", 5, QOS_INTERACTIVE);
    uf_exchange(&T, &t);
    {
        uint32_t d0 = M.dropped;
        M.txq_len = UM_TXQ - 8;          /* nearly full ring */
        usb_modem_tick(&M, t, 0);
        check("addressing over USB: a source event never goes out without "
              "its message", M.txq_len == UM_TXQ - 8 && M.dropped == d0 + 1
              && g_SA.delivered_n == 0);
        M.txq_len = 0;
    }
    packets_set_rx_addr(0);
    packets_set_tx_addr(0);
}

/* CALLSIGN BEACON over the host protocol (usb_modem.c): SET, the
 * refusals, SEND reaching the firmware hook, keys 28-30, the query line,
 * and the heard event; plus the link-turn test the firmware's beacon
 * gate rests on (station_owes_or_awaits) */
static int g_bcn_cb_n, g_bcn_cb_rung;
static void bcn_cb(void *ctx, int rung)
{
    (void)ctx;
    g_bcn_cb_n++;
    g_bcn_cb_rung = rung;
}

static int uf_log_has(const char *needle)
{
    int i, k, n = (int)strlen(needle);
    for (i = 0; i < g_uf_n; i++) {
        int len = g_uf[i].len < 400 ? g_uf[i].len : 400;
        if (g_uf[i].type != UP_EVT_LOG)
            continue;
        for (k = 0; k + n <= len; k++)
            if (memcmp(g_uf[i].d + k, needle, (size_t)n) == 0)
                return 1;
    }
    return 0;
}

static void test_beacon_usb(void)
{
    static usb_modem_t M;
    static station_t T;
    uint8_t uid[12], p[UP_BEACON_SET_LEN];
    up_beacon_evt_t e;
    double t = 100.0;
    int i, ok;
    static int16_t out[16];

    memset(uid, 0, sizeof(uid));
    lb_init(&g_SA, 311, 0, t);
    usb_modem_init(&M, &g_SA, uid, 0x0102, 0);
    check("beacon over USB: defaults off, rung 0, every 600 s, no callsign",
          M.ident.auto_mode == IDENT_OFF && M.ident.rung == 0
          && M.ident.every_s == 600 && !M.ident.set);

    p[0] = UP_BEACON_SEND; p[1] = 0xFF;
    uf_cmd(&M, UP_CMD_BEACON, p, 2);
    uf_drain(&M);
    ok = uf_log_has("no callsign set");
    memcpy(p, "\0r9feu     lo88ca", UP_BEACON_SET_LEN);
    p[0] = UP_BEACON_SET;
    uf_cmd(&M, UP_CMD_BEACON, p, UP_BEACON_SET_LEN);
    uf_drain(&M);
    ok &= uf_log_has("callsign R9FEU qth LO88CA") && M.ident.set;
    check("beacon over USB: SEND before SET is refused; SET upper-cases and "
          "confirms", ok);

    memcpy(p + 1, "R9_FEU    LO88CA", 16);
    uf_cmd(&M, UP_CMD_BEACON, p, UP_BEACON_SET_LEN);
    uf_cmd(&M, UP_CMD_BEACON, p, UP_BEACON_SET_LEN - 1);   /* short */
    uf_drain(&M);
    {
        char call[BEACON_CALL_MAX + 1], qth[7];
        ok = uf_log_has("callsign refused") && g_uf_n == 1
             && ident_text(&M.ident, call, qth) == 0
             && strcmp(call, "R9FEU") == 0;
    }
    check("beacon over USB: a bad callsign is refused, the old one kept; a "
          "short SET is ignored", ok);

    p[0] = UP_BEACON_SEND; p[1] = 0xFF;
    uf_cmd(&M, UP_CMD_BEACON, p, 2);
    uf_drain(&M);
    ok = uf_log_has("no transmitter") && g_bcn_cb_n == 0;
    M.beacon_cb = bcn_cb;
    p[1] = 4;
    uf_cmd(&M, UP_CMD_BEACON, p, 2);
    ok &= g_bcn_cb_n == 1 && g_bcn_cb_rung == 4;
    check("beacon over USB: SEND reaches the transmitter hook with its rung "
          "(refused without one)", ok);

    uf_cfg(&M, UP_CFG_BEACON_AUTO, 2);
    uf_cfg(&M, UP_CFG_BEACON_EVERY, 10);
    uf_cfg(&M, UP_CFG_BEACON_RUNG, 40);
    uf_cmd(&M, UP_CMD_CONFIG, 0, 0);
    uf_drain(&M);
    check("beacon over USB: keys 28-30 set the timer, clamped; the query "
          "line reports them",
          M.ident.auto_mode == IDENT_INTERVAL && M.ident.every_s == 60
          && M.ident.rung == ladder_n() - 1
          && uf_log_has("callsign R9FEU  qth LO88CA  beacon_auto 2  "
                        "beacon_every 60  beacon_rung 12"));

    memset(p, ' ', sizeof(p));
    p[0] = UP_BEACON_SET;
    uf_cmd(&M, UP_CMD_BEACON, p, UP_BEACON_SET_LEN);
    uf_cmd(&M, UP_CMD_CONFIG, 0, 0);
    uf_drain(&M);
    check("beacon over USB: an all-blank SET clears the callsign",
          !M.ident.set && uf_log_has("callsign cleared")
          && uf_log_has("callsign -"));

    usb_modem_beacon_heard(&M, 0, 12 * 256 + 77, BEACON_MODE, "UB1ABC",
                           "KP50AA");
    uf_drain(&M);
    i = uf_find(UP_EVT_BEACON);
    check("beacon over USB: a heard beacon reaches the host as EVT_BEACON",
          i >= 0 && g_uf[i].len == UP_BEACON_EVT_LEN
          && up_decode_beacon_evt(g_uf[i].d, g_uf[i].len, &e) == 0
          && e.rung == 0 && e.snr_q8 == 12 * 256 + 77
          && strcmp(e.call, "UB1ABC") == 0 && strcmp(e.qth, "KP50AA") == 0);

    /* the link turn: idle -> 0; awaiting the peer's reply -> 1; owing
     * an ack -> 1; after the exchange -> 0 */
    lb_init(&g_SA, 312, 0, t);
    lb_init(&T, 313, 0, t);
    ok = station_owes_or_awaits(&g_SA) == 0;
    station_submit(&g_SA, (const uint8_t *)"hi", 2, QOS_INTERACTIVE);
    i = station_poll_tx(&g_SA, t, 0, out, 16);
    t += (double)i / 12000.0;
    station_on_tx_end(&g_SA, t);
    ok &= i > 0 && station_owes_or_awaits(&g_SA) == 1;      /* awaits */
    station_on_decoded(&T, g_lb_bits, g_lb_n, 10.0, 0.0, 0, t);
    ok &= station_owes_or_awaits(&T) == 1;                  /* owes */
    t += 0.5;
    i = station_poll_tx(&T, t, 0, out, 16);
    t += (double)i / 12000.0;
    station_on_tx_end(&T, t);
    ok &= i > 0 && station_owes_or_awaits(&T) == 0;
    station_on_decoded(&g_SA, g_lb_bits, g_lb_n, 10.0, 0.0, 0, t);
    ok &= station_owes_or_awaits(&g_SA) == 0;
    check("link turn: a frame awaiting its reply and an owed ack hold it; "
          "a finished exchange frees it", ok);
}

/* THE REQUEST AS SENT (link.h req_sent). A decode re-evaluates the
 * request (link.c ctl_on_rx_frame) so the measurement counts even when the
 * station has nothing to send back; the silence decay is still charged at
 * build. Measured on the radio stand (2026-12-09): A sent after a 64.6-s
 * pause, its request decayed 12 -> 11, B's ack read +22.9 dB, and with
 * the request evaluated only at build every later pause would have cost
 * another rung. The firmware listens on what it SENT (follow_rung), so
 * the decode must move my_req and leave req_sent alone. */
static int lb_req(void)              /* request of the last frame built */
{
    lc_word_t lc;
    uint32_t v = 0;
    int i;
    for (i = 0; i < 20; i++)
        v = (v << 1) | (g_lb_bits[i] & 1);
    lc_unpack(v, &lc);
    return lc.req_rung;
}

/* A sends B one short message and B acks it; returns the request A's
 * data frame carried, -1 if none went out */
static int rs_exchange(station_t *A, station_t *B, double *t)
{
    int k, req = -1;
    station_submit(A, (const uint8_t *)"hi", 2, QOS_INTERACTIVE);
    for (k = 0; k < 4000 && (station_has_traffic(A) || B->reply_due); k++) {
        if (lb_step(A, B, t)) {
            if (req < 0)
                req = lb_req();
        } else if (!lb_step(B, A, t)) {
            *t += 0.05;
        }
    }
    return req;
}

static void test_req_sent(void)
{
    static station_t A, B;
    double t = 100.0;
    int r2, r3, r4, held, ok_sent = 1, my3, sent3;

    g_lb_len = 1200;
    lb_init(&A, 31, 12, t);
    lb_init(&B, 32, 12, t);
    (void)rs_exchange(&A, &B, &t);        /* bootstrap: A asks 0, hears +10 */
    ok_sent &= B.ctl.peer_req == A.ctl.req_sent;
    r2 = rs_exchange(&A, &B, &t);         /* at once: 12 */
    ok_sent &= r2 == A.ctl.req_sent && B.ctl.peer_req == A.ctl.req_sent;
    t += 60.0;                            /* a pause, then one-sided again */
    r3 = rs_exchange(&A, &B, &t);
    ok_sent &= r3 == A.ctl.req_sent && B.ctl.peer_req == A.ctl.req_sent;
    my3 = A.ctl.my_req;                   /* after B's ack was decoded */
    sent3 = A.ctl.req_sent;
    held = B.ctl.peer_req;
    t += 60.0;
    r4 = rs_exchange(&A, &B, &t);
    ok_sent &= r4 == A.ctl.req_sent && B.ctl.peer_req == A.ctl.req_sent;
    check("request as sent: every frame carries ctl.req_sent, and the peer "
          "holds exactly it", ok_sent && r2 >= 0 && r3 >= 0 && r4 >= 0);
    check("request as sent: a pause costs one rung (12 -> 11)",
          r2 == 12 && r3 == 11 && held == 11);
    check("request as sent: the ack's decode moves my_req back to 12 and "
          "leaves req_sent at what the peer was told", my3 == 12
          && sent3 == 11);
    check("request as sent: a second pause costs one rung again, not two "
          "(one-sided exchange)", r4 == 11);
    printf("  request as sent: %d, %d after a pause (my_req %d, sent %d), "
           "%d after another\n", r2, r3, my3, sent3, r4);
}

/* THE CALLSIGN IN THE CAPABILITY RECORD (station.h CAPS_ID_LEN). A beacon
 * names no station, so on a channel with several the console could not
 * say who sent a message (measured: three stations, every label "peer").
 * The record carries the callsign only while one is set -- the pre-pin
 * suites never set one, and the frame hash above is the proof that a
 * record without it is unchanged. */
static void test_caps_ident(void)
{
    static station_t A, B;
    int frames, ok, all = CAP_STREAM | CAP_EXT | CAP_LDPC | CAP_BURST;
    char call[BEACON_CALL_MAX + 1], qth[7];
    uint8_t v[CALL_QTH_BYTES];
    double t;

    ok = call_qth_pack("r9feu", "lo88ca", v) == 0
         && call_qth_unpack(v, call, qth) == 0
         && !strcmp(call, "R9FEU") && !strcmp(qth, "LO88CA")
         && call_qth_pack("R9-FEU", "LO88CA", v) != 0
         && call_qth_pack("R9FEU", "LO88", v) != 0
         && call_qth_pack("ABCDEFGHIJK", "LO88CA", v) != 0;
    v[CALL_QTH_BYTES - 1] |= 1;               /* a pad bit set */
    ok &= call_qth_unpack(v, call, qth) != 0;
    check("ident: the 10-byte form round-trips, refuses what a beacon "
          "refuses and a nonzero pad", ok);

    /* unaddressed: A declares a callsign, B none */
    g_case_call_a = "R9FEU";
    g_case_qth_a = "LO88CA";
    caps_case(all, all, 1, &A, &B, &frames);
    g_case_call_a = 0;
    check("ident: the peer learns a station's callsign from its record",
          station_peer_ident(&B, 0, call, qth) == 0
          && !strcmp(call, "R9FEU") && !strcmp(qth, "LO88CA"));
    check("ident: a station with none declares none",
          A.peer.valid && !A.peer.has_ident
          && station_peer_ident(&A, 0, call, qth) != 0);

    /* setting one while the peer is known pushes the record */
    t = 3500.0;
    ok = station_set_ident(&B, "UB1ABC", "KP50AA") == 0 && B.caps_reply_due;
    ok &= station_set_ident(&B, "UB1-ABC", "KP50AA") != 0;  /* kept */
    pump(&A, &B, &t, t + 300.0, B.delivered_n);
    ok &= station_peer_ident(&A, 0, call, qth) == 0
          && !strcmp(call, "UB1ABC") && !strcmp(qth, "KP50AA");
    /* ...and clearing it does too: the peer forgets it */
    ok &= station_set_ident(&A, 0, 0) == 0 && A.caps_reply_due;
    pump(&A, &B, &t, t + 300.0, B.delivered_n);
    ok &= station_peer_ident(&B, 0, call, qth) != 0 && B.peer.valid;
    check("ident: a callsign set or cleared while the peer is known "
          "reaches it (a refused one changes nothing)", ok);

    {   /* addressed: two senders' callsigns at one receiver, kept per id
         * -- the active peer's and the remembered one's */
        station_t *st3[3];
        static uint8_t big[60];
        double ta = 100.0;
        st3[0] = &g_SA;
        st3[1] = &g_SB;
        st3[2] = &g_SC;
        ad_reset();
        memset(big, 0x5A, sizeof(big));
        ad_init(&g_SA, 401, 1, ta);
        ad_init(&g_SB, 402, 2, ta);
        ad_init(&g_SC, 403, 3, ta);
        g_SA.caps_disabled = g_SB.caps_disabled = g_SC.caps_disabled = 0;
        station_set_ident(&g_SB, "R9FEU", "LO88CA");
        station_set_ident(&g_SC, "UB1ABC", "KP50AA");
        ad_link(&g_SB, 1, 11, ta);
        ad_link(&g_SC, 1, 11, ta);
        /* one after the other: this harness never reports a busy
         * channel, so contention is the next case's subject */
        station_submit_to(&g_SB, 1, big, 60, QOS_BULK);
        ad_run(st3, 3, &ta, 6000);
        station_submit_to(&g_SC, 1, big, 60, QOS_BULK);
        ad_run(st3, 3, &ta, 6000);
        ok = ad_count_from(1, 2) == 1 && ad_count_from(1, 3) == 1;
        ok &= station_peer_ident(&g_SA, 2, call, qth) == 0
              && !strcmp(call, "R9FEU");
        ok &= station_peer_ident(&g_SA, 3, call, qth) == 0
              && !strcmp(call, "UB1ABC") && !strcmp(qth, "KP50AA");
        ok &= station_peer_ident(&g_SA, 9, call, qth) != 0
              && station_peer_ident(&g_SA, 0, call, qth) != 0;
        check("ident: addressed, each sender's callsign is kept under its "
              "own id", ok);
        packets_set_tx_addr(0);
        packets_set_rx_addr(0);
    }

    {   /* A probe unanswered while OTHER stations held the channel is not
         * a try: the peer could not have answered. Counting it marked a
         * stranger busy with a third station legacy for CAPS_RETRY_S --
         * no capabilities and no callsign from it for five minutes. */
        static int16_t out[16];
        int busy, tries[2];
        double ta = 200.0;
        for (busy = 0; busy < 2; busy++) {
            double au, tt;
            ad_init(&g_SA, 411, 1, ta);
            g_SA.caps_disabled = 0;
            ad_link(&g_SA, 2, 11, ta);
            station_submit_to(&g_SA, 2, (const uint8_t *)"bulk", 4,
                              QOS_BULK);
            station_on_tx_end(&g_SA, ta + (double)station_poll_tx(
                                  &g_SA, ta, 0, out, 16) / 12000.0);
            au = g_SA.await_until;        /* the probe; nobody answers */
            for (tt = ta; busy && tt < au + 5.0; tt += 0.25)
                station_poll_tx(&g_SA, tt, 1, out, 16);
            station_poll_tx(&g_SA, au + 5.0, 0, out, 16);
            tries[busy] = g_SA.caps_tries;
            station_drop_traffic(&g_SA);
        }
        check("ident: a probe unanswered behind other stations' traffic "
              "does not count toward \"legacy\"",
              tries[0] == 1 && tries[1] == 0);
        packets_set_tx_addr(0);
        packets_set_rx_addr(0);
    }
}

/* ...and over the host protocol: SET declares it, and a delivered
 * message's UP_EVT_MSG_FROM carries the sender's -- unaddressed too */
static void test_ident_usb(void)
{
    static usb_modem_t M;
    static station_t T;
    uint8_t uid[12], p[UP_BEACON_SET_LEN], v[CALL_QTH_BYTES];
    char call[BEACON_CALL_MAX + 1], qth[7];
    double t = 100.0;
    int i, ok;

    memset(uid, 0, sizeof(uid));
    lb_init(&g_SA, 321, 0, t);
    g_SA.caps_disabled = 0;
    usb_modem_init(&M, &g_SA, uid, 0x0102, 0);
    memcpy(p, "\0UB1ABC    KP50AA", UP_BEACON_SET_LEN);
    p[0] = UP_BEACON_SET;
    uf_cmd(&M, UP_CMD_BEACON, p, UP_BEACON_SET_LEN);
    uf_drain(&M);
    check("ident over USB: SET declares the callsign in the record too",
          g_SA.my_ident_set && call_qth_pack("UB1ABC", "KP50AA", v) == 0
          && memcmp(v, g_SA.my_ident, CALL_QTH_BYTES) == 0);

    lb_init(&T, 322, 0, t);
    T.caps_disabled = 0;
    station_set_ident(&T, "R9FEU", "LO88CA");
    station_submit(&T, (const uint8_t *)"hello", 5, QOS_BULK);
    uf_exchange(&T, &t);
    M.now = t;
    usb_modem_tick(&M, t, 0);
    uf_drain(&M);
    i = uf_find(UP_EVT_MSG_FROM);
    ok = i >= 0 && i + 1 < g_uf_n && g_uf[i].len == UP_MSG_FROM_LEN
         && g_uf[i].d[0] == 0
         && memcmp(g_uf[i].d + 1, "R9FEU     LO88CA", 16) == 0
         && g_uf[i + 1].type == UP_EVT_MESSAGE && g_uf[i + 1].len == 6;
    check("ident over USB: an unaddressed message comes with its sender's "
          "declared callsign", ok);
    check("ident over USB: the record went the other way as well",
          station_peer_ident(&T, 0, call, qth) == 0
          && !strcmp(call, "UB1ABC"));
    station_drop_traffic(&g_SA);
}

int main(void)
{
    test_lc();
    test_ctl();
    test_freq_trim();
    test_burst_forgiveness();
    test_ext_frame();
    test_session();
    test_burst_stream();
    test_caps();
    test_caps_kick_orphan();
    test_burst_outlives_message();
    test_full_store_does_not_lie();
    test_ack_on_any_frame();
    test_burst_owns_its_message();
    test_rto();
    test_burst_window();
    test_peer_stream_memory();
    test_retry_limit();
    test_retry_limit_one_way();
    test_hold_off();
    seq_jump_case(0);
    seq_jump_case(1);
    test_drop_traffic();
    test_caps_waits_for_message();
    test_burst_giveup();
    test_burst_takeover();
    test_v3_link();
    test_ack_rung_cap();
    /* the pin: every frame the unaddressed suites build (a refactor of
     * the station must leave it unchanged) */
    printf("  frame hash %08lx over %ld frames (unaddressed suites)\n",
           (unsigned long)g_fhash, g_fcount);
    test_burst_unanswered_window();   /* after the pin: new frames */
    test_rto_per_mode();
    test_interactive_burst();
    test_interactive_burst_giveup();
    test_delivery_progress();
    test_addr_pair();
    test_addr_third();
    test_addr_memory();
    test_addr_stale_partial();
    test_addr_quiet();
    test_addr_queue();
    test_addr_drop_and_table();
    test_addr_misc();
    test_addr_phy();
    test_addr_usb();
    test_beacon_usb();
    test_caps_ident();
    test_ident_usb();
    test_req_sent();
    check("message store: no allocation refused, no slot double-freed",
          station_pool_refused() == 0 && station_pool_double_free() == 0);
    printf("  message store peak %d of %d slots\n",
           station_pool_peak(), ST_POOL_SLOTS);

    printf("  frame hash %08lx over %ld frames\n", (unsigned long)g_fhash,
           g_fcount);

    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
