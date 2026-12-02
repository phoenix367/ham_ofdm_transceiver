/* Streaming-architecture validation: the same captures as the
 * frame-at-once receiver, fed in arbitrary chunks through the ring-buffer
 * state machine. The tone stage is causal (windowed alignment/median,
 * peak-commit), so start/bits must match the reference exactly and the
 * CFO word within a small tolerance (the tone residual sees a slightly
 * different window); everything downstream is the same arithmetic. */
#include <stdio.h>
#include <string.h>

#include "../src/packets.h"
#include "../src/rom_modes.h"
#include "../src/tx.h"
#include "../src/rx_stream.h"
#include "../src/rom_tables.h"
#include "../src/broadcast.h"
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

static int16_t g_samples[600000];

/* feed in chunks: pattern 0 = fixed 160; pattern 1 = LCG 1..1500 */
static int run_stream(link_mode_t mode, const int16_t *s, int n, int pattern,
                      rxs_event_t *ev)
{
    rxs_t *r = rxs_open(mode, 0);
    uint32_t lcg = 12345;
    int pos = 0, got = 0;
    while (pos < n) {
        int c;
        if (pattern == 0) {
            c = 160;
        } else {
            lcg = lcg * 1103515245u + 12345u;
            c = 1 + (int)((lcg >> 16) % 1500u);
        }
        if (c > n - pos)
            c = n - pos;
        got = rxs_push(r, s + pos, c, ev);
        pos += c;
        if (got && ev->type == 1)
            break; /* negative events are acquisition retries */
    }
    if (!(got && ev->type == 1))
        got = rxs_flush(r, ev);
    printf("  ring hwm %s: %lld samples\n",
           mode == 0 ? "NORMAL" : (mode == 1 ? "ROBUST" : "EXTREME"),
           (long long)rxs_ring_hwm(r));
    if (rxs_ring_hwm(r) > RXS_RAW_RING_LEN) {
        printf("  RING OVERRUN: hwm %lld > capacity %d\n",
               (long long)rxs_ring_hwm(r), RXS_RAW_RING_LEN);
        return 0; /* fail the case: reads wrapped into overwritten data */
    }
    return got;
}

static void report_cfo(const char *tag, int64_t got, int64_t want)
{
    if (got != want)
        printf("  %s: cfo %lld want %lld (delta %lld words)\n", tag,
               (long long)got, (long long)want, (long long)(got - want));
}

#define CFO_TOL ((int64_t)1 << 21) /* ~5.9 Hz -- tracker absorbs far more */

#define STREAM_CASE(TAG)                                                    \
    do {                                                                    \
        rxs_event_t ev;                                                     \
        int pkt_n = (int)sizeof(TX_##TAG##_PKT);                            \
        int n = tx_build_frame((link_mode_t)TX_##TAG##_MODE,                \
                               TX_##TAG##_PKT, pkt_n, PKT_TYP_DATA,         \
                               (mod_type_t)TX_##TAG##_MOD,                  \
                               (cc_rate_t)TX_##TAG##_SPD, g_samples + 700); \
        int p, ok_all = 1;                                                  \
        memset(g_samples, 0, 700 * sizeof(int16_t));                        \
        for (p = 0; p < 2; p++) {                                           \
            int got = run_stream((link_mode_t)TX_##TAG##_MODE, g_samples,   \
                                 700 + n, p, &ev);                          \
            int64_t dc = ev.cfo_word - RX_##TAG##_CFO_WORD;                 \
            int ok = got == 1 && ev.type == 1 &&                            \
                     ev.start_abs == RX_##TAG##_START &&                    \
                     (dc < 0 ? -dc : dc) <= CFO_TOL &&                      \
                     memcmp(ev.bits, TX_##TAG##_PKT, (size_t)pkt_n) == 0;   \
            if (!ok) {                                                      \
                printf("  " #TAG " p%d: got=%d type=%d start=%d want %d\n", \
                       p, got, ev.type, ev.start_abs,                       \
                       (int)RX_##TAG##_START);                              \
                report_cfo(#TAG, ev.cfo_word, RX_##TAG##_CFO_WORD);         \
                ok_all = 0;                                                 \
            }                                                               \
        }                                                                   \
        check("stream " #TAG " (2 chunk patterns)", ok_all);                \
    } while (0)

/* DEAD SUBCARRIERS (interleaver.py, bits.h SPREAD_MULT). A QAM16 R1/2
 * EXT frame of 57 bytes -- what a 54-byte message rides in -- through a
 * sub-audio high-pass that kills the band's two lowest carriers
 * (gen_vectors DEADCAR_SOS: the measured edge of the two-Baofeng stand,
 * moved up with the band so it still bites). The article's transpose
 * interleaver turns the two dead carriers into a 128-bit hole at this
 * length and the frame fails CRC whatever the SNR; the spreading
 * interleaver (ver 3) must decode it. Noise-free: the failure is
 * structural, not marginal. And through the radios' REAL edge
 * (RADIO_HP_SOS, 315 Hz) the system band (bins 7..29, modes.py) loses
 * nothing: ver 1 decodes -- the reason the band moved. */
static void hp_filter(const double *sos, int nsos, int total)
{
    double z[16][2];
    int i, s;
    memset(z, 0, sizeof(z));
    for (i = 0; i < total; i++) {      /* scipy sosfilt, DF-II transposed */
        double x = g_samples[i];
        for (s = 0; s < nsos; s++) {
            const double *c = sos + 6 * s;
            double y = c[0] * x + z[s][0];
            z[s][0] = c[1] * x - c[4] * y + z[s][1];
            z[s][1] = c[2] * x - c[5] * y;
            x = y;
        }
        x = x > 32767.0 ? 32767.0 : x < -32768.0 ? -32768.0 : x;
        g_samples[i] = (int16_t)(x < 0 ? x - 0.5 : x + 0.5);
    }
}

static void test_dead_carriers(void)
{
    static uint8_t pkt[36 + 8 * 57];
    int ver, i;
    uint8_t pay[57];
    for (i = 0; i < 57; i++)
        pay[i] = (uint8_t)(i * 37 + 11);
    for (ver = 1; ver <= 4; ver++) {
        /* 1, 3: the dead-carrier filter; 4 = ver 1 through the REAL edge */
        int fec = ver == 3 ? TX_FEC_CC2 : TX_FEC_CC;
        int n_pkt = data_encode(0xA07A, pay, 57, pkt);
        int n, got, total;
        rxs_event_t ev;
        if (ver == 2)
            continue;
        n = tx_build_frame_ex(MODE_NORMAL, pkt, n_pkt, PKT_TYP_EXT_DATA,
                              MOD_QAM16, CC_R12, fec, g_samples + 2000);
        total = n + 4000;
        memset(g_samples, 0, 2000 * sizeof(int16_t));
        memset(g_samples + 2000 + n, 0, 2000 * sizeof(int16_t));
        if (ver == 4)
            hp_filter(RADIO_HP_SOS, RADIO_HP_NSOS, total);
        else
            hp_filter(DEADCAR_SOS, DEADCAR_NSOS, total);
        got = run_stream(MODE_NORMAL, g_samples, total, 0, &ev);
        if (ver == 1)
            check("dead carriers: the article interleaver fails this length "
                  "(control)", !(got && ev.type == 1));
        else if (ver == 3)
            check("dead carriers: the spreading interleaver (ver 3) decodes it",
                  got && ev.type == 1 && ev.hdr.ver == 3
                  && memcmp(ev.bits, pkt, (size_t)n_pkt) == 0);
        else
            check("dead carriers: through the radios' real 315 Hz edge the "
                  "system band loses no carrier (ver 1 decodes)",
                  got && ev.type == 1 && ev.hdr.ver == 1
                  && memcmp(ev.bits, pkt, (size_t)n_pkt) == 0);
    }
}

/* COLOURED-NOISE MODE (rx_stream.c). An open-squelch FM radio's hiss is
 * steeply coloured, and the shipped tone metric -- comb bins against the
 * whole 0-6 kHz band -- read "contrast" in it at every shift: on the
 * stand's recorded hiss ~1 NORMAL commit a second, and in noise coloured
 * to that hiss it decoded 0 of 200 frames at any SNR. This filter is a
 * stand-in for that hiss (1-pole 300 Hz for the de-emphasis slope, a
 * 2nd-order 280 Hz high-pass for the sub-audio filter, a 4th-order 2.8 kHz
 * low-pass for the audio cutoff: PSD 47.5 / 40.9 / 34.3 / 18.1 dB over
 * 0.3-1 / 1-2 / 2-3 / 3-5 kHz), and in this stream the shipped receiver
 * (-DRXS_WHITEN=0) makes 41 failed header attempts after the first 10 s
 * of a minute -- each one a stretch of deafness; it catches this one
 * frame only because none was in progress at 45 s (in the paired sweep
 * it decoded 0-3 of 200). The mode must engage, stay quiet
 * after its learning, and decode a 0 dB frame; in WHITE noise it must
 * never engage (there it is the shipped detector, bit for bit). Noise is
 * generated and pushed in chunks: 60 s does not fit g_samples, nor the
 * QEMU target. */
static void test_coloured_noise(void)
{
    static const double HISS_SOS[4][6] = {
        { 0.0729596572683, 0.0729596572683, 0, 1, -0.854080685463, 0 },
        { 0.901513189503, -1.80302637901, 0.901513189503, 1,
          -1.79330309158, 0.812749666427 },
        { 0.0756738630715, 0.151347726143, 0.0756738630715, 1,
          -0.108950864733, 0.0423081075465 },
        { 1, 2, 1, 1, -0.151426109755, 0.448659102231 } };
    static uint8_t pkt[36 + 8 * 27];
    uint8_t pay[27];
    int coloured, i;
    for (i = 0; i < 27; i++)
        pay[i] = (uint8_t)(i * 7 + 3);
    for (coloured = 1; coloured >= 0; coloured--) {
        int n_pkt = data_encode(123, pay, 27, pkt), nf, pos, k, s;
        int f0 = 45 * 12000, total = 60 * 12000, fa_late = 0, ok = 0;
        uint32_t lcg = coloured ? 4242u : 2424u;
        double z[4][2], frms = 0.0, nrms = 0.0, gain = 1.0;
        int16_t chunk[256];
        rxs_t *r;
        rxs_event_t ev;
        int32_t tilt = 0;
        nf = tx_build_frame(MODE_NORMAL, pkt, n_pkt, PKT_TYP_DATA, MOD_BPSK,
                            CC_R12, g_samples);
        for (k = 0; k < nf; k++)
            frms += (double)g_samples[k] * g_samples[k];
        frms = frms / nf;
        memset(z, 0, sizeof(z));
        r = rxs_open(MODE_NORMAL, 0);
        for (pos = 0; pos < total; pos += 256) {
            for (k = 0; k < 256; k++) {
                double x = -6.0;
                int u;
                for (u = 0; u < 12; u++) {      /* ~Gaussian, unit var */
                    lcg = lcg * 1103515245u + 12345u;
                    x += (double)(lcg >> 8) / 16777216.0;
                }
                for (s = 0; coloured && s < 4; s++) {  /* DF-II transposed */
                    const double *c = HISS_SOS[s];
                    double y = c[0] * x + z[s][0];
                    z[s][0] = c[1] * x - c[4] * y + z[s][1];
                    z[s][1] = c[2] * x - c[5] * y;
                    x = y;
                }
                if (pos == 0)
                    nrms += x * x;        /* first chunk sets the level */
                if (pos == 0 && k == 255) {   /* 0 dB re the frame */
                    double q = frms / (nrms / 256.0);
                    int it;
                    gain = q > 1.0 ? q : 1.0;  /* Newton: no libm here */
                    for (it = 0; it < 40; it++)
                        gain = 0.5 * (gain + q / gain);
                }
                x = pos == 0 ? 0.0 : x * gain;
                if (pos + k >= f0 && pos + k < f0 + nf)
                    x += g_samples[pos + k - f0];
                x = x > 32767.0 ? 32767.0 : x < -32768.0 ? -32768.0 : x;
                chunk[k] = (int16_t)x;
            }
            if (!rxs_push(r, chunk, 256, &ev))
                continue;
            if (ev.type == 1 && memcmp(ev.bits, pkt, (size_t)n_pkt) == 0)
                ok = 1;
            else if (ev.start_abs > 10 * 12000)
                fa_late++;
        }
        if (coloured) {
            check("coloured noise (FM-hiss stand-in): the mode engages",
                  rxs_coloured(r, &tilt) == 1);
            check("coloured noise: no failed header attempts after the first "
                  "10 s of a minute (the shipped receiver: 41)", fa_late == 0);
            check("coloured noise: a 0 dB frame at 45 s decodes", ok);
        } else {
            check("white noise: the mode never engages (bit-identical "
                  "detector)", rxs_coloured(r, &tilt) == 0);
            check("white noise: no failed header attempts, the frame decodes",
                  fa_late == 0 && ok);
        }
        printf("  %s noise: tilt %.2f octave, %d late failed attempt(s), "
               "frame %s\n", coloured ? "coloured" : "white",
               tilt / 65536.0, fa_late, ok ? "decoded" : "LOST");
    }
}

/* RECEIVE GATE: one NORMAL frame at 5 s in 8 s of white noise (+10 dB
 * in band: a strong preamble), pushed with a carrier flag schedule
 * [car_from, car_to) in samples (car_from < 0: never). Returns 1 if the
 * frame decoded; *gated gets the refused commits. */
static int gate_run(int gate, int car_from, int car_to, int64_t *gated)
{
    static int16_t frame[60000], s[8 * 12000];
    static uint8_t pkt[36 + 8 * 27];
    static int nf, n_pkt;
    int pos, ok = 0;
    rxs_t *r;
    rxs_event_t ev;
    if (!nf) {
        uint8_t pay[27];
        uint32_t lcg = 777u;
        double frms = 0.0, g;
        int k, it;
        for (k = 0; k < 27; k++)
            pay[k] = (uint8_t)(k * 11 + 5);
        n_pkt = data_encode(77, pay, 27, pkt);
        nf = tx_build_frame(MODE_NORMAL, pkt, n_pkt, PKT_TYP_DATA, MOD_BPSK,
                            CC_R12, frame);
        for (k = 0; k < nf; k++)
            frms += (double)frame[k] * frame[k];
        frms /= nf;
        g = frms / 10.0;                    /* noise power, -10 dB */
        {   /* Newton square root: no libm here */
            double q = g;
            for (it = 0; it < 60; it++)
                g = 0.5 * (g + q / g);
        }
        for (k = 0; k < 8 * 12000; k++) {
            double x = -6.0;
            int u;
            for (u = 0; u < 12; u++) {
                lcg = lcg * 1103515245u + 12345u;
                x += (double)(lcg >> 8) / 16777216.0;
            }
            x *= g;
            if (k >= 5 * 12000 && k < 5 * 12000 + nf)
                x += frame[k - 5 * 12000];
            s[k] = (int16_t)(x > 32767 ? 32767 : x < -32768 ? -32768 : x);
        }
    }
    r = rxs_open(MODE_NORMAL, 0);
    rxs_set_gate(r, gate);
    for (pos = 0; pos < 8 * 12000; pos += 128) {
        rxs_carrier(r, car_from >= 0 && pos + 127 >= car_from && pos < car_to);
        if (rxs_push(r, s + pos, 128, &ev) && ev.type == 1
            && memcmp(ev.bits, pkt, (size_t)n_pkt) == 0)
            ok = 1;
    }
    *gated = rxs_gated(r);
    return ok;
}

static void test_receive_gate(void)
{
    const int F = 5 * 12000, END = 5 * 12000 + 30000;
    int64_t g0, g1, g2, g3, g4, g5;
    int off = gate_run(0, -1, 0, &g0);
    int strict_none = gate_run(2, -1, 0, &g1);
    int strict_lead = gate_run(2, F - 4800, END, &g2);      /* 0.4-s lead */
    int strict_late = gate_run(2, F + 1200, END, &g3);      /* +0.1 s */
    int strict_old = gate_run(2, 12000, 24000, &g4);        /* long gone */
    int on_none = gate_run(1, -1, 0, &g5);
    check("receive gate off: the frame decodes, nothing refused",
          off && g0 == 0);
    check("receive gate (strict): no carrier flag -> the frame is refused",
          !strict_none && g1 >= 1);
    check("receive gate (strict): flag up from a 0.4-s PTT lead -> decodes",
          strict_lead && g2 == 0);
    check("receive gate (strict): flag rising 0.1 s into the tone field "
          "(noise-squelch delay, no lead) -> decodes", strict_late && g3 == 0);
    check("receive gate (strict): a carrier that ended 3 s earlier does not "
          "open it", !strict_old && g4 >= 1);
    check("receive gate (on): a strong preamble passes without the flag "
          "(carrier sense may misjudge the input)", on_none && g5 == 0);
}

/* THE CARRIER FINDER MUST NOT NOTCH OUR OWN PREAMBLE (rx_stream.c,
 * block_summary: a preamble block teaches the finder nothing). Board A's
 * idle input carries noise humped around 1-2.5 kHz (~2x the band mean),
 * so the comb-A bins at 1875/2250 Hz read ON in 44-55 % of idle blocks;
 * idle + an EXTREME tone field (those bins ON throughout field A) crossed
 * the finder's 85 % stationarity bar, it notched 1875/2250 Hz -- our own
 * comb -- and the notch reset the still-weak search region mid tone
 * field: 27 of 60 rung-0 callsign beacons lost at +16 dB on the stand
 * (header CRC, commits seconds late), alignment-dependent. This noise is
 * a stand-in for that input (white floor + a 4th-order 1200-2400 Hz
 * band-pass, scipy butter; P(ON) 0.72 / 0.69 at 1875 / 2250 Hz), under
 * a strong EXTREME frame at eight alignments. The receiver before the
 * fix decodes 5 of these 8 (3 left a notch on the comb) -- this case
 * fails against it -- and 8 of 24 in the interf_rx prototype; with
 * preamble blocks kept out every one decodes. */
static void test_comb_not_a_carrier(void)
{
    static const double BP_SOS[4][6] = {
        { 0.004824343358, 0.009648686715, 0.004824343358, 1,
          -0.757357483446, 0.508814625422 },
        { 1, 2, 1, 1, -1.126780672835, 0.582020136147 },
        { 1, -2, 1, 1, -0.582357019924, 0.755623731335 },
        { 1, -2, 1, 1, -1.470080354019, 0.837372843978 } };
    int lead_k, decoded = 0, notched = 0;
    int nf = tx_build_frame(MODE_EXTREME, BCN_BITS_WANT, BEACON_BITS,
                            PKT_TYP_BEACON, MOD_BPSK, CC_R13, g_samples);
    for (lead_k = 0; lead_k < 8; lead_k++) {
        int f0 = 6 * 12000 + lead_k * 37, total = f0 + nf + 3 * 12000;
        int pos, k, s, ok = 0;
        uint32_t lcg = 9001u + 77u * (uint32_t)lead_k;
        double z[4][2];
        int16_t chunk[256];
        rxs_t *r = rxs_open(MODE_EXTREME, 0);
        rxs_event_t ev;
        memset(z, 0, sizeof(z));
        for (pos = 0; pos < total; pos += 256) {
            for (k = 0; k < 256; k++) {
                double w = -6.0, x = -6.0;
                int u;
                for (u = 0; u < 12; u++) {      /* two ~Gaussian draws */
                    lcg = lcg * 1103515245u + 12345u;
                    w += (double)(lcg >> 8) / 16777216.0;
                    lcg = lcg * 1103515245u + 12345u;
                    x += (double)(lcg >> 8) / 16777216.0;
                }
                for (s = 0; s < 4; s++) {       /* DF-II transposed */
                    const double *c = BP_SOS[s];
                    double y = c[0] * x + z[s][0];
                    z[s][0] = c[1] * x - c[4] * y + z[s][1];
                    z[s][1] = c[2] * x - c[5] * y;
                    x = y;
                }
                x = 10.0 * w + 60.0 * x;        /* idle rms ~29 */
                if (pos + k >= f0 && pos + k < f0 + nf)
                    x += g_samples[pos + k - f0];
                x = x > 32767.0 ? 32767.0 : x < -32768.0 ? -32768.0 : x;
                chunk[k] = (int16_t)(x < 0 ? x - 0.5 : x + 0.5);
            }
            if (rxs_push(r, chunk, 256, &ev) && ev.type == 1
                && ev.hdr.typ == PKT_TYP_BEACON
                && memcmp(ev.bits, BCN_BITS_WANT, BEACON_BITS) == 0)
                ok = 1;
        }
        decoded += ok;
        notched += rxs_notches() > 0;
    }
    printf("  comb on humped idle noise: %d of 8 alignments decoded, %d left "
           "a notch\n", decoded, notched);
    check("carrier finder: a strong EXTREME preamble over idle noise humped "
          "on its comb is never notched out (8 alignments)", decoded == 8);
}

/* ...AND NOT AFTER THE PEER'S PREVIOUS FRAME, THROUGH TILTED RADIOS. A
 * station keys a queued message turnaround/2 = 0.15 s after its own ack;
 * with the radios' tails and the 0.4-s PTT lead the receiver hears 0.58 s
 * between the two EXTREME frames. The first frame's data keeps comb bin
 * 48 (1125 Hz) ON through the finder's whole 5-s history, so the second
 * preamble must stay out of it -- and over the two FM radios the tones
 * arrive tilted (0.36/0.29/0.20/0.15 of the comb, stand 2026-12-02), one
 * holds 0.35 of the band, and the earlier "no bin holds 1/3" test counted
 * every preamble block: 2 s into the preamble the finder notched
 * 1125-2250 Hz and the header failed (the message went through on the
 * retransmission). A one-pole 1-kHz low-pass gives the same shares
 * (0.38/0.27/0.20/0.15); white noise ~15 dB under the frame; an EXTREME
 * instance alone (the firmware listens on nothing else before its first
 * decode). The receiver with the one-bin test decodes the first frame
 * and loses the second at every lead. */
static void test_back_to_back_tilted(void)
{
    static const char *const PAY[2] = { "A", "hello!" };
    uint8_t pkt[2][512];
    int pn[2], nf[2], lead_k, ok_all = 1, max_notch = 0;
    pn[0] = data_encode(0x0B2B1, (const uint8_t *)PAY[0], 1, pkt[0]);
    pn[1] = data_encode(0x0B2B2, (const uint8_t *)PAY[1], 6, pkt[1]);
    nf[0] = tx_build_frame(MODE_EXTREME, pkt[0], pn[0], PKT_TYP_DATA,
                           MOD_BPSK, CC_R13, g_samples);
    nf[1] = tx_build_frame(MODE_EXTREME, pkt[1], pn[1], PKT_TYP_DATA,
                           MOD_BPSK, CC_R13, g_samples + nf[0]);
    for (lead_k = 0; lead_k < 3; lead_k++) {
        int f0 = 2 * 12000 + lead_k * 101, gap = 6960;
        int f1 = f0 + nf[0] + gap, total = f1 + nf[1] + 2 * 12000;
        int pos, k, u, got[2] = { 0, 0 };
        uint32_t lcg = 5150u + 31u * (uint32_t)lead_k;
        double y = 0.0;
        const double a = 0.40759;              /* 1 - exp(-2 pi 1000/12000) */
        int16_t chunk[256];
        rxs_t *r = rxs_open(MODE_EXTREME, 0);
        rxs_event_t ev;
        for (pos = 0; pos < total; pos += 256) {
            int c = total - pos < 256 ? total - pos : 256;
            for (k = 0; k < c; k++) {
                int t = pos + k;
                double x = 0.0, w = -6.0;
                if (t >= f0 && t < f0 + nf[0])
                    x = g_samples[t - f0];
                else if (t >= f1 && t < f1 + nf[1])
                    x = g_samples[nf[0] + t - f1];
                y += a * (x - y);
                for (u = 0; u < 12; u++) {      /* ~Gaussian */
                    lcg = lcg * 1103515245u + 12345u;
                    w += (double)(lcg >> 8) / 16777216.0;
                }
                x = 0.5 * y + 600.0 * w;
                x = x > 32767.0 ? 32767.0 : x < -32768.0 ? -32768.0 : x;
                chunk[k] = (int16_t)(x < 0 ? x - 0.5 : x + 0.5);
            }
            if (rxs_push(r, chunk, c, &ev) && ev.type == 1)
                for (u = 0; u < 2; u++)
                    if (ev.pkt_bits_n == pn[u]
                        && memcmp(ev.bits, pkt[u], (size_t)pn[u]) == 0)
                        got[u] = 1;
            if (rxs_notches() > max_notch)
                max_notch = rxs_notches();
        }
        printf("  back to back, lead %d: first %s, second %s (frames %d + %d "
               "samples, gap %d)\n", f0, got[0] ? "decoded" : "LOST",
               got[1] ? "decoded" : "LOST", nf[0], nf[1], gap);
        ok_all &= got[0] && got[1];
    }
    printf("  back to back: max notches %d\n", max_notch);
    check("carrier finder: an EXTREME frame 0.58 s after the peer's previous "
          "one, tones tilted as over the radios, is not notched out "
          "(3 leads)", ok_all && max_notch == 0);
}

int main(void)
{
    test_dead_carriers();
    test_coloured_noise();
    test_comb_not_a_carrier();
    test_back_to_back_tilted();
    test_receive_gate();
    STREAM_CASE(NORM_BPSK);
    STREAM_CASE(NORM_QAM16);
    STREAM_CASE(ROBUST_BPSK);
    STREAM_CASE(EXTREME_BPSK);

    {
        rxs_event_t ev;
        int n = (int)(sizeof(RX_NOISY_SAMPLES) / sizeof(int16_t));
        int got = run_stream(MODE_NORMAL, RX_NOISY_SAMPLES, n, 1, &ev);
        int64_t dc = ev.cfo_word - RX_NOISY_CFO_WORD;
        /* +-1 sample: the frame-at-once model and the streaming receiver
         * pick adjacent samples of a near-tied ZC peak on this -5 dB
         * multipath capture (measured 5114 vs 5115 after the band moved
         * to bins 7..29; bit-exact decode either way, inside the 32-sample
         * cyclic prefix). The clean cases still land on the exact sample. */
        int64_t ds = ev.start_abs - RX_NOISY_START;
        check("stream noisy (-5 dB, CFO, multipath)",
              got == 1 && ev.type == 1 && ds >= -1 && ds <= 1 &&
              (dc < 0 ? -dc : dc) <= CFO_TOL &&
              memcmp(ev.bits, RX_NOISY_PKT, sizeof(RX_NOISY_PKT)) == 0);
        report_cfo("noisy", ev.cfo_word, RX_NOISY_CFO_WORD);
        printf("  noisy: got %d type %d start %d (want %d), bits %s\n", got,
               ev.type, (int)ev.start_abs, RX_NOISY_START,
               got && ev.type == 1
                   && memcmp(ev.bits, RX_NOISY_PKT, sizeof(RX_NOISY_PKT)) == 0
                   ? "match" : "differ");
    }

    {
        rxs_event_t ev;
        int pkt_n = (int)sizeof(TX_LDPC_PKT);
        int n = tx_build_frame_ex(MODE_NORMAL, TX_LDPC_PKT, pkt_n,
                                  PKT_TYP_DATA, MOD_BPSK, CC_R13, 1,
                                  g_samples + 700);
        int got;
        memset(g_samples, 0, 700 * sizeof(int16_t));
        got = run_stream(MODE_NORMAL, g_samples, 700 + n, 0, &ev);
        check("stream LDPC (ver=2)",
              got == 1 && ev.type == 1 && ev.hdr.ver == 2 &&
              ev.start_abs == RX_LDPC_START &&
              memcmp(ev.bits, TX_LDPC_PKT, (size_t)pkt_n) == 0);
        report_cfo("ldpc", ev.cfo_word, RX_LDPC_CFO_WORD);
    }

    /* callsign beacon through the streaming receiver: typ 0 checked by
     * its CRC-8 (the CRC-16 every other type carries would refuse it) */
    {
        rxs_event_t ev;
        int n = tx_build_frame(MODE_NORMAL, BCN_BITS_WANT, BEACON_BITS,
                               PKT_TYP_BEACON, MOD_BPSK, CC_R13,
                               g_samples + 700);
        int got;
        memset(g_samples, 0, 700 * sizeof(int16_t));
        got = run_stream(MODE_NORMAL, g_samples, 700 + n, 0, &ev);
        check("stream callsign beacon (typ 0, CRC-8)",
              got == 1 && ev.type == 1 && ev.hdr.typ == PKT_TYP_BEACON &&
              ev.pkt_bits_n == BEACON_BITS &&
              ev.start_abs == RX_BCN_START &&
              memcmp(ev.bits, BCN_BITS_WANT, BEACON_BITS) == 0);
        report_cfo("beacon", ev.cfo_word, RX_BCN_CFO_WORD);
    }

    /* streamed burst through the streaming receiver: one preamble, then
     * rxs_continue_burst() walks the remaining blocks */
    {
        rxs_t *r;
        rxs_event_t ev;
        int n = tx_build_burst((link_mode_t)TX_BURST_MODE, TX_BURST_BITS,
                               TX_BURST_PKT_BITS, TX_BURST_N, PKT_TYP_DATA,
                               (mod_type_t)TX_BURST_MOD,
                               (cc_rate_t)TX_BURST_SPD, TX_BURST_RESYNC,
                               g_samples + 700);
        int pos = 0, blocks = 0, exact = 1, total = 700 + n + 700;
        memset(g_samples, 0, 700 * sizeof(int16_t));
        memset(g_samples + 700 + n, 0, 700 * sizeof(int16_t));
        r = rxs_open((link_mode_t)TX_BURST_MODE, 0);
        while (pos < total && blocks < TX_BURST_N) {
            int c = 160;
            if (c > total - pos)
                c = total - pos;
            if (rxs_push(r, g_samples + pos, c, &ev)) {
                if (ev.type == 1) {
                    if (memcmp(ev.bits,
                               TX_BURST_BITS
                                   + (size_t)blocks * TX_BURST_PKT_BITS,
                               TX_BURST_PKT_BITS) != 0)
                        exact = 0;
                    blocks++;
                    /* the link layer would read its streamed marker here */
                    if (blocks < TX_BURST_N)
                        rxs_continue_burst(r, TX_BURST_RESYNC);
                }
            }
            pos += c;
        }
        check("stream burst: all blocks decoded in order",
              blocks == TX_BURST_N);
        check("stream burst: payload bits bit-exact", exact);
        printf("  burst: %d/%d blocks, %d samples\n", blocks, TX_BURST_N, n);
    }

    /* A frame whose tone field starts EXACTLY on a detection-block
     * boundary. No golden vector: the payload is known, so this is a
     * self-consistency check -- and it is the case the corpus never had.
     * Leads of 0 and 512 (multiples of NORMAL's 256-sample block) made
     * the coarse mask-shift search miss by one bin, the lag-N residual
     * wrapped, and every modulation failed at -94.07 Hz; lead 700 was
     * fine. The frame-at-once detector resolves this with a second,
     * lag-N/2 correlation; the streaming commit never had it until the
     * analog loopback stand found the gap. */
    {
        static int16_t sig[24000];
        uint8_t pay[27], pkt[280];
        rxs_event_t ev;
        int pkt_n, total = 0, got, pos, i, leads[2] = { 512, 0 }, li;
        for (i = 0; i < 27; i++)
            pay[i] = (uint8_t)(0x41 + (i % 26));
        pkt_n = data_encode(7, pay, 27, pkt);
        for (li = 0; li < 2; li++) {
            txs_t *t;
            rxs_t *r;
            int lead = leads[li], n;
            char name[80];
            memset(sig, 0, sizeof(sig));
            t = txs_open(MODE_NORMAL, pkt, pkt_n, 1, PKT_TYP_DATA, MOD_QPSK,
                         CC_R12, 0, 0, &total);
            pos = lead;
            while (t && (got = txs_pull(t, sig + pos, 24000 - pos)) > 0)
                pos += got;
            n = pos + 1536;
            r = rxs_open(MODE_NORMAL, 0);
            got = 0;
            for (pos = 0; pos < n && !got; pos += 512) {
                int c = n - pos < 512 ? n - pos : 512;
                got = rxs_push(r, sig + pos, c, &ev);
            }
            if (!got)
                got = rxs_flush(r, &ev);
            snprintf(name, sizeof(name),
                     "stream NORMAL QPSK, tone field block-aligned (lead %d)",
                     lead);
            check(name, got && ev.type == 1 && ev.pkt_bits_n == pkt_n
                        && memcmp(ev.bits, pkt, (size_t)pkt_n) == 0
                        && ev.start_abs == lead + PREAMBLE_LEN_NORMAL + 30);
            if (got)
                printf("  lead %d: start %d cfo %+.2f Hz\n", lead, ev.start_abs,
                       (double)ev.cfo_word * 12000.0 / 4294967296.0);
        }
    }

    /* A stream of small broadcast groups must not lose one to its own
     * commit rule. This is bench/bc_soak.c's failing seed, verbatim: ten
     * 2-frame BCAST groups at rung 12 (QAM16 3/4), LCG-derived payloads,
     * chunk sizes and inter-group gaps, which places group 9's tone
     * field in the ~8-sample alignment window (mod 256) where the field
     * ENTERING the detection window scores one isolated above-threshold
     * evaluation (~10x thr^2 against ~1e5x aligned). Committing that
     * spike anchors two blocks early, and the failed ZC/header attempts
     * then consume the true peak, losing the group whole -- 0.76% of
     * all groups of the live voice campaign, byte-located in the
     * rx_*.bin dumps. WEAK_COMMIT_X gates the region-end commit so the
     * weak argmax waits instead, and the true peak displaces it; a
     * build with -DWEAK_COMMIT_X=1 (gate off) loses frames 18 and 19
     * here. The multi-group preamble history is load-bearing: the same
     * geometry as an isolated pair decodes fine, so do not "simplify"
     * this to two groups. */
    {
        rxs_event_t ev;
        uint32_t st = 20264;
        int g2, seq = 0, frames = 0, left = 0, pos, i, n, lead;
        #define SOAK_RND() ((st = st * 1664525u + 1013904223u) >> 8)
        lead = 300 + (int)(SOAK_RND() % 512u);
        memset(g_samples, 0, sizeof(g_samples));
        pos = lead;
        for (g2 = 0; g2 < 10; g2++) {
            uint8_t payload[26], blocks[2 * (36 + 8 * 26)];
            int chunk = 30 + (int)(SOAK_RND() % 2u) * 5, pkt_n = 0, nf;
            txs_t *t;
            int total = 0, got2;
            for (nf = 0; nf < 2; nf++) {
                int first = (nf == 0), take = first ? 23 : chunk - 23;
                int flags = first ? BC_SYNC : 0;
                if (!first && g2 == 9)
                    flags |= BC_EOS;
                memset(payload, 0, sizeof(payload));
                payload[0] = (uint8_t)(flags | ((seq + nf) & BC_SEQ_MASK));
                payload[1] = (uint8_t)take;
                if (first)
                    payload[2] = (uint8_t)((1 << 4) | 0x0F);
                for (i = 0; i < take; i++)
                    payload[(first ? 3 : 2) + i] =
                        (uint8_t)(SOAK_RND() & 0xFFu);
                pkt_n = data_encode(0, payload, 26,
                                    blocks + (size_t)nf * (36 + 8 * 26));
            }
            memmove(blocks + (size_t)pkt_n, blocks + (36 + 8 * 26),
                    (size_t)pkt_n);
            t = txs_open(MODE_NORMAL, blocks, pkt_n, 2, PKT_TYP_BCAST,
                         MOD_QAM16, CC_R34, 4, 0, &total);
            n = 0;
            while (t && (got2 = txs_pull(t, g_samples + pos + n,
                                         (int)(sizeof(g_samples) / 2)
                                             - pos - n - 20000)) > 0)
                n += got2;
            seq += 2;
            pos += n + 1000 + (int)(SOAK_RND() % 15000u);
        }
        n = pos + 2000;
        {
            rxs_t *r = rxs_open(MODE_NORMAL, 0);
            for (pos = 0; pos + 256 <= n; pos += 256) {
                if (!rxs_push(r, g_samples + pos, 256, &ev))
                    continue;
                if (ev.type == 1 && ev.hdr.typ == PKT_TYP_BCAST) {
                    int fl = 0;
                    for (i = 0; i < 8; i++)
                        fl = (fl << 1) | (ev.bits[20 + i] & 1);
                    frames++;
                    left = (fl & BC_SYNC) ? 1 : (left > 0 ? left - 1 : 0);
                    if (fl & BC_EOS)
                        left = 0;
                    if (left > 0 && !rxs_continue_burst(r, 4))
                        left = 0;
                }
            }
        }
        check("stream BCAST groups: weak-spike alignment loses nothing "
              "(soak seed 20264)", frames == 20);
        printf("  %d of 20 frames decoded\n", frames);
        #undef SOAK_RND
    }

    /* PREEMPTION (rx_stream.c): a weak stranger's frame whose header
     * decodes used to own the receiver for its whole data block, and a
     * stronger frame starting inside that block was lost -- its preamble
     * consumed by the decode in progress and never revisited. The
     * challenger tracker now abandons the decode for a later peak at
     * RXS_PREEMPT_LOG2_Q4 (3 dB) more tone-bin energy than the locked
     * one. Two NORMAL frames 20 dB apart under noise ~26 dB below the
     * strong one, so the weak one sits at ~+6 dB SNR -- above the 64x
     * strong-commit gate (a 0 dB NORMAL preamble scores ~1.6e8 against
     * the 1.7e8 gate and only commits by stability, too late to capture
     * anything) and with a header that decodes -- the second starting
     * 8000 samples into the first's data block:
     *   (a) stranger first: the strong frame must decode, 1 preempt;
     *   (b) strong first: the frame in hand must NOT be abandoned for a
     *       stranger 20 dB down -- 0 preempts, the strong frame decodes.
     * Noise is what makes the metrics differ: on a noise-free wire both
     * tone contrasts saturate at the regularizer and no ratio exists. */
    {
        static int16_t weak[60000], strong[60000];
        uint8_t pw[512], ps[512];   /* 27-byte packets: 252 bit-bytes */
        int nw, ns, pw_n, ps_n, k, which;
        uint32_t lcg = 987654321u;
        pw_n = data_encode(11, (const uint8_t *)"STRANGER 27-BYTE PAYLOAD XX",
                           27, pw);
        ps_n = data_encode(22, (const uint8_t *)"WANTED   27-BYTE PAYLOAD YY",
                           27, ps);
        nw = tx_build_frame(MODE_NORMAL, pw, pw_n, PKT_TYP_DATA, MOD_BPSK,
                            CC_R12, weak);
        ns = tx_build_frame(MODE_NORMAL, ps, ps_n, PKT_TYP_DATA, MOD_BPSK,
                            CC_R12, strong);
        for (which = 0; which < 2; which++) {
            int lead = 700, off2 = lead + 8000;
            int n = off2 + (which == 0 ? ns : nw) + 1536;
            int decoded = 0, other = 0, pos, got;
            rxs_event_t ev;
            rxs_t *r;
            for (k = 0; k < n; k++) {   /* uniform noise, rms ~700 */
                lcg = lcg * 1103515245u + 12345u;
                g_samples[k] = (int16_t)((int)((lcg >> 16) % 2400u) - 1200);
            }
            for (k = 0; k < (which == 0 ? nw : ns); k++)
                g_samples[lead + k] += which == 0 ? (int16_t)(weak[k] / 10)
                                                  : strong[k];
            for (k = 0; k < (which == 0 ? ns : nw); k++)
                g_samples[off2 + k] += which == 0 ? strong[k]
                                                  : (int16_t)(weak[k] / 10);
            r = rxs_open(MODE_NORMAL, 0);
            for (pos = 0; pos < n; pos += 256) {
                int c = n - pos < 256 ? n - pos : 256;
                got = rxs_push(r, g_samples + pos, c, &ev);
                if (got && ev.type == 1) {
                    if (ev.pkt_bits_n == ps_n
                        && memcmp(ev.bits, ps, (size_t)ps_n) == 0)
                        decoded++;
                    else
                        other++;
                }
            }
            if (rxs_flush(r, &ev) && ev.type == 1) {
                if (ev.pkt_bits_n == ps_n
                    && memcmp(ev.bits, ps, (size_t)ps_n) == 0)
                    decoded++;
                else
                    other++;
            }
            printf("  preempt case %d: strong %d other %d preempts %ld\n",
                   which, decoded, other, (long)rxs_preempts(r));
            if (which == 0)
                check("preempt: strong frame inside a weak stranger's data "
                      "block decodes (1 preempt)",
                      decoded == 1 && rxs_preempts(r) == 1);
            else
                check("preempt: a weak stranger inside our data block does "
                      "not preempt (0 preempts)",
                      decoded == 1 && rxs_preempts(r) == 0);
        }
    }

    /* STATIONARY-CARRIER EXCISION (rx_stream.c carrier_track + the global
     * notch bank): a CW carrier from the NCO ROM, amplitude 12000 (~-4 dB
     * against the frame), keyed 1.5 s before a NORMAL frame and through
     * it, then 2 s of silence. The rolling finder needs one EXTREME tone
     * field (61440 samples, 5.1 s) of history whatever the mode, so the
     * carrier is notched before the frame arrives; the frame must decode,
     * the bank must hold the notch while the carrier is on and release it
     * in the silence. */
    {
        uint8_t pkt[512];
        int pkt_n = data_encode(33, (const uint8_t *)"CARRIER  27-BYTE PAYLOAD ZZ",
                                27, pkt);
        int lead = 72000, n_fr, n, k, pos, got, decoded = 0, held = 0;
        uint32_t ph = 0, word = 537944654u, lcg = 4242u;   /* ~1503 Hz */
        rxs_event_t ev;
        rxs_t *r;
        n_fr = tx_build_frame(MODE_NORMAL, pkt, pkt_n, PKT_TYP_DATA, MOD_BPSK,
                              CC_R12, g_samples + lead);
        n = lead + n_fr + 24000;
        memset(g_samples, 0, (size_t)lead * sizeof(int16_t));
        memset(g_samples + lead + n_fr, 0, 24000 * sizeof(int16_t));
        for (k = 0; k < n; k++) {   /* a small noise floor (rms ~37): the
                                     * ROM tone's phase-truncation spurs at
                                     * +-288 Hz are -60 dBc and, on a truly
                                     * silent channel, become the next
                                     * stationary lines once the carrier is
                                     * notched -- legitimate, but not what
                                     * this case is about */
            int32_t v = g_samples[k];
            lcg = lcg * 1103515245u + 12345u;
            v += (int32_t)((lcg >> 16) % 128u) - 64;
            if (k < lead + n_fr) {
                v += (int32_t)(((int64_t)12000 * NCO_COS[ph >> 20]) >> 15);
                ph += word;
            }
            if (v > 32767) v = 32767;
            if (v < -32768) v = -32768;
            g_samples[k] = (int16_t)v;
        }
        r = rxs_open(MODE_NORMAL, 0);
        for (pos = 0; pos < n; pos += 256) {
            int c = n - pos < 256 ? n - pos : 256;
            got = rxs_push(r, g_samples + pos, c, &ev);
            if (pos <= lead && pos + c > lead) {
                held = rxs_notches();   /* engaged before the frame */
#ifdef STREAM_DEBUG
                { void rxs_dump_bank(void); rxs_dump_bank(); }
#endif
            }
            if (got && ev.type == 1 && ev.pkt_bits_n == pkt_n
                && memcmp(ev.bits, pkt, (size_t)pkt_n) == 0)
                decoded++;
        }
        printf("  carrier: notches at frame start %d, decoded %d, notches at end %d\n",
               held, decoded, rxs_notches());
#ifdef STREAM_DEBUG
        { void rxs_dump_bank(void); rxs_dump_bank(); }
#endif
        check("carrier: notched before the frame, frame decodes, released after",
              held >= 1 && decoded == 1 && rxs_notches() == 0);
    }

    /* ...and a carrier BETWEEN two bins, inside the comb's reach, over a
     * louder floor: 1664.06 Hz is NORMAL bin 35.5, so ~0.4 of it lands in
     * each of two bins, and the shift search centres a three-bin comb
     * tone on it -- the block holds most of its band in one mask. The
     * preamble guard must still count it (block_summary: a carrier is ONE
     * tone): "no bin holds 1/3 of the band" lost it from the finder for
     * good with the carrier 2-6.7 dB over the floor (here +4.6), "no bin
     * holds 1/2" at any strength. */
    {
        uint8_t pkt[512];
        int pkt_n = data_encode(34, (const uint8_t *)"SPLIT CW 27-BYTE PAYLOAD ZZ",
                                27, pkt);
        int lead = 72000, n_fr, n, k, pos, got, decoded = 0, held = 0;
        uint32_t ph = 0, word = 595591168u, lcg = 2424u;   /* 1664.0625 Hz */
        rxs_event_t ev;
        rxs_t *r;
        n_fr = tx_build_frame(MODE_NORMAL, pkt, pkt_n, PKT_TYP_DATA, MOD_BPSK,
                              CC_R12, g_samples + lead);
        n = lead + n_fr + 24000;
        memset(g_samples, 0, (size_t)lead * sizeof(int16_t));
        memset(g_samples + lead + n_fr, 0, 24000 * sizeof(int16_t));
        for (k = 0; k < n; k++) {   /* uniform noise rms 5000; the carrier
                                     * (amplitude 12000, rms 8485) only
                                     * until the frame ends */
            int32_t v = g_samples[k];
            lcg = lcg * 1103515245u + 12345u;
            v += (int32_t)((lcg >> 16) % 17321u) - 8660;
            if (k < lead + n_fr) {
                v += (int32_t)(((int64_t)12000 * NCO_COS[ph >> 20]) >> 15);
                ph += word;
            }
            if (v > 32767) v = 32767;
            if (v < -32768) v = -32768;
            g_samples[k] = (int16_t)v;
        }
        r = rxs_open(MODE_NORMAL, 0);
        for (pos = 0; pos < n; pos += 256) {
            int c = n - pos < 256 ? n - pos : 256;
            got = rxs_push(r, g_samples + pos, c, &ev);
            if (pos <= lead && pos + c > lead)
                held = rxs_notches();
            if (got && ev.type == 1 && ev.pkt_bits_n == pkt_n
                && memcmp(ev.bits, pkt, (size_t)pkt_n) == 0)
                decoded++;
        }
        printf("  split carrier: notches at frame start %d, decoded %d, "
               "notches at end %d\n", held, decoded, rxs_notches());
        check("carrier between two bins on a louder floor: notched before "
              "the frame, frame decodes", held >= 1 && decoded == 1);
    }

    /* The excision bank is global and the ring is shared: a NORMAL
     * instance listening beside an EXTREME one must NOT read the peer's
     * EXTREME tone comb (3.4 s of the same four tones) as a stationary
     * carrier and notch it out from under the EXTREME instance. Both
     * open, an EXTREME frame under a small noise floor: the EXTREME
     * instance decodes, the bank stays empty. */
    {
        uint8_t pkt[512];
        int pkt_n = data_encode(44, (const uint8_t *)"EXTREME  27-BYTE PAYLOAD QQ",
                                27, pkt);
        int lead = 3000, n_fr, n, k, pos, decoded = 0, max_notch = 0;
        uint32_t lcg = 777u;
        rxs_event_t ev;
        rxs_t *rn, *rx;
        n_fr = tx_build_frame(MODE_EXTREME, pkt, pkt_n, PKT_TYP_DATA, MOD_BPSK,
                              CC_R13, g_samples + lead);
        n = lead + n_fr + 12000;
        memset(g_samples, 0, (size_t)lead * sizeof(int16_t));
        memset(g_samples + lead + n_fr, 0, 12000 * sizeof(int16_t));
        for (k = 0; k < n; k++) {
            int32_t v = g_samples[k];
            lcg = lcg * 1103515245u + 12345u;
            v += (int32_t)((lcg >> 16) % 128u) - 64;
            if (v > 32767) v = 32767;
            if (v < -32768) v = -32768;
            g_samples[k] = (int16_t)v;
        }
        rn = rxs_open(MODE_NORMAL, 0);
        rx = rxs_open(MODE_EXTREME, 0);
        for (pos = 0; pos < n; pos += 512) {
            int c = n - pos < 512 ? n - pos : 512;
            (void)rxs_push(rn, g_samples + pos, c, &ev);   /* the bystander */
            if (rxs_push(rx, g_samples + pos, c, &ev) && ev.type == 1
                && ev.pkt_bits_n == pkt_n && memcmp(ev.bits, pkt, (size_t)pkt_n) == 0)
                decoded++;
            if (rxs_notches() > max_notch)
                max_notch = rxs_notches();
        }
        if (rxs_flush(rx, &ev) && ev.type == 1 && ev.pkt_bits_n == pkt_n
            && memcmp(ev.bits, pkt, (size_t)pkt_n) == 0)
            decoded++;
        printf("  shared ring: EXTREME decoded %d, max notches %d\n", decoded, max_notch);
        check("shared ring: a NORMAL instance never notches the EXTREME peer's comb",
              decoded == 1 && max_notch == 0);
    }

    /* EXTREME under a CW carrier 10 dB above the frame, frame at -14 dB
     * SNR, the carrier on from the start: the notch engages 5.1 s in,
     * the frame's tone field begins 5.5 s in. Pins the reset of the
     * search's pending region when a notch engages (rx_stream.c
     * carrier_track): without it the raw carrier's above-threshold
     * region commits by stability as the frame arrives and the frame,
     * 10 dB weaker, cannot preempt the false anchor -- measured 35-63 %
     * PER from ISR 0 dB up at EXTREME with the notch itself on
     * frequency to 0.05 Hz. */
    {
        uint8_t pkt[512];
        int pkt_n = data_encode(55, (const uint8_t *)"CW+EXTREME 27-BYTE PAYLOAD.",
                                27, pkt);
        int lead = 66000, n_fr, n, k, pos, decoded = 0;   /* 523984-sample frame: 598 k fits g_samples */
        uint32_t ph = 0, word = 186030711u, lcg = 31337u;   /* ~519.7 Hz */
        rxs_event_t ev;
        rxs_t *r;
        n_fr = tx_build_frame(MODE_EXTREME, pkt, pkt_n, PKT_TYP_DATA, MOD_BPSK,
                              CC_R13, g_samples + lead);
        n = lead + n_fr + 8000;
        memset(g_samples, 0, (size_t)lead * sizeof(int16_t));
        memset(g_samples + lead + n_fr, 0, 8000 * sizeof(int16_t));
        for (k = 0; k < n; k++) {
            /* frame /8 (rms ~1750), uniform noise +-15000 (rms 8660,
             * -14 dB), carrier amplitude 7800 (rms 5500, ISR +10 dB) */
            int32_t v = g_samples[k] / 8;
            lcg = lcg * 1103515245u + 12345u;
            v += (int32_t)((lcg >> 16) % 30000u) - 15000;
            v += (int32_t)(((int64_t)7800 * NCO_COS[ph >> 20]) >> 15);
            ph += word;
            if (v > 32767) v = 32767;
            if (v < -32768) v = -32768;
            g_samples[k] = (int16_t)v;
        }
        r = rxs_open(MODE_EXTREME, 0);
        for (pos = 0; pos < n; pos += 512) {
            int c = n - pos < 512 ? n - pos : 512;
            if (rxs_push(r, g_samples + pos, c, &ev) && ev.type == 1
                && ev.pkt_bits_n == pkt_n && memcmp(ev.bits, pkt, (size_t)pkt_n) == 0)
                decoded++;
        }
        if (rxs_flush(r, &ev) && ev.type == 1 && ev.pkt_bits_n == pkt_n
            && memcmp(ev.bits, pkt, (size_t)pkt_n) == 0)
            decoded++;
        printf("  EXTREME under CW +10 dB: decoded %d, notches %d\n", decoded, rxs_notches());
        check("EXTREME frame under a CW carrier 10 dB above it decodes", decoded == 1);
    }

    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
