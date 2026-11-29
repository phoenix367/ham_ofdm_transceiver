/* Golden tests for packets.c + tx.c: full frames must match the Python
 * fixed transmitter bit-exactly (FNV-1a 64 hash over all int16 samples,
 * plus the first 64 samples for debuggability). */
#include <stdio.h>
#include <string.h>

#include "../src/bits.h"
#include "../src/packets.h"
#include "../src/tx.h"
#include "../src/arena.h"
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

static uint64_t fnv64(const int16_t *s, int n)
{
    uint64_t h = UINT64_C(14695981039346656037);
    int i;
    for (i = 0; i < n; i++) {
        h ^= (uint16_t)s[i];
        h *= UINT64_C(1099511628211);
    }
    return h;
}

static int16_t g_frame[600000];

/* fnv64 as a running state, so a streamed waveform can be checked
 * against the golden hash without ever holding it whole */
static uint64_t fnv64_upd(uint64_t h, const int16_t *s, int n)
{
    int i;
    for (i = 0; i < n; i++) {
        h ^= (uint16_t)s[i];
        h *= UINT64_C(1099511628211);
    }
    return h;
}

/* Stream one frame/burst through txs_pull in small chunks, checking each
 * chunk against the frame-at-once output as it arrives and folding it
 * into a running hash. chunk deliberately does not divide a symbol, so
 * the generator is exercised across every internal boundary. */
static int stream_matches(link_mode_t mode, const uint8_t *blocks,
                          int pkt_bits_n, int n_blocks, int typ,
                          mod_type_t mod, cc_rate_t spd, int resync_every,
                          const int16_t *ref, int ref_n, uint64_t want_hash,
                          int chunk)
{
    static int16_t buf[4096];
    uint64_t h = UINT64_C(14695981039346656037);
    int total = 0, got, pos = 0;
    txs_t *t = txs_open(mode, blocks, pkt_bits_n, n_blocks, typ, mod, spd,
                        resync_every, 0, &total);

    if (!t || total != ref_n)
        return 0;
    if (chunk > (int)(sizeof(buf) / sizeof(buf[0])))
        chunk = (int)(sizeof(buf) / sizeof(buf[0]));
    while ((got = txs_pull(t, buf, chunk)) > 0) {
        if (pos + got > ref_n || memcmp(buf, ref + pos, (size_t)got * 2) != 0)
            return 0;
        h = fnv64_upd(h, buf, got);
        pos += got;
    }
    return pos == ref_n && h == want_hash;
}

#define TX_CASE(TAG)                                                        \
    do {                                                                    \
        int pkt_n = (int)sizeof(TX_##TAG##_PKT);                            \
        int n = tx_build_frame((link_mode_t)TX_##TAG##_MODE,                \
                               TX_##TAG##_PKT, pkt_n, PKT_TYP_DATA,         \
                               (mod_type_t)TX_##TAG##_MOD,                  \
                               (cc_rate_t)TX_##TAG##_SPD, g_frame);         \
        int head_ok = n >= 64 &&                                            \
            memcmp(g_frame, TX_##TAG##_HEAD, sizeof(TX_##TAG##_HEAD)) == 0; \
        if (!head_ok && n >= 64) {                                          \
            int i;                                                          \
            for (i = 0; i < 64; i++)                                        \
                if (g_frame[i] != TX_##TAG##_HEAD[i]) {                     \
                    printf("  " #TAG " head[%d]: got %d want %d\n", i,      \
                           g_frame[i], TX_##TAG##_HEAD[i]);                 \
                    break;                                                  \
                }                                                           \
        }                                                                   \
        check("tx frame " #TAG,                                             \
              n == TX_##TAG##_LEN && head_ok &&                             \
              fnv64(g_frame, n) == TX_##TAG##_HASH);                        \
    } while (0)

int main(void)
{
    {
        uint8_t hdr[HEADER_BITS];
        header_encode(1, PKT_TYP_DATA, 1, 2, 180, hdr);
        check("header encode",
              memcmp(hdr, HDR_BITS_WANT, HEADER_BITS) == 0);
    }
    {
        uint8_t bits[512];
        int n = data_encode(0x5A5A5, DATA_PAYLOAD,
                            (int)sizeof(DATA_PAYLOAD), bits);
        check("data packet encode",
              n == (int)sizeof(DATA_BITS_WANT) &&
              memcmp(bits, DATA_BITS_WANT, (size_t)n) == 0);
    }

    /* CALLSIGN BEACON (packets.c): bit-exact against packets.Beacon, the
     * article's R9FEU / LO88CA example, plus every refusal */
    {
        static const char HDR_ARTICLE[] = "0100000000101101010011110";
        uint8_t b[BEACON_BITS], b2[BEACON_BITS], hb[HEADER_BITS];
        char call[BEACON_CALL_MAX + 1], qth[7];
        uint64_t cv = 0;
        uint32_t qv = 0;
        int mode = -1, ok = 1, i;
        ok &= beacon_call_value("R9FEU", &cv) == 0 && cv == BCN_CALL_INT;
        ok &= beacon_qth_value("LO88CA", &qv) == 0 && qv == BCN_QTH_INT;
        ok &= beacon_pack("R9FEU", "LO88CA", BEACON_MODE, b) == BEACON_BITS
              && memcmp(b, BCN_BITS_WANT, BEACON_BITS) == 0;
        check("beacon encode (article R9FEU LO88CA)", ok);
        ok = beacon_unpack(b, call, qth, &mode) == 0
             && strcmp(call, "R9FEU") == 0 && strcmp(qth, "LO88CA") == 0
             && mode == BEACON_MODE;
        ok &= beacon_pack(" r9feu ", "lo88ca", BEACON_MODE, b2) == BEACON_BITS
              && memcmp(b, b2, BEACON_BITS) == 0;
        ok &= beacon_pack("R9FEU/P", "AA00AA", BEACON_MODE, b2) == BEACON_BITS
              && beacon_unpack(b2, call, qth, NULL) == 0
              && strcmp(call, "R9FEU/P") == 0 && strcmp(qth, "AA00AA") == 0;
        ok &= beacon_pack("1234567890", "RR99XX", BEACON_MODE, b2)
                  == BEACON_BITS
              && beacon_unpack(b2, call, qth, NULL) == 0
              && strcmp(call, "1234567890") == 0 && strcmp(qth, "RR99XX") == 0;
        check("beacon decode round trip (trim, case, '/', 10 chars, edges)",
              ok);
        ok = beacon_pack("R9_FEU", "LO88CA", BEACON_MODE, b2) < 0
             && beacon_pack("ABCDEFGHIJK", "LO88CA", BEACON_MODE, b2) < 0
             && beacon_pack("", "LO88CA", BEACON_MODE, b2) < 0
             && beacon_pack("   ", "LO88CA", BEACON_MODE, b2) < 0
             && beacon_pack(NULL, "LO88CA", BEACON_MODE, b2) < 0
             && beacon_pack("R9FEU", "SS00AA", BEACON_MODE, b2) < 0
             && beacon_pack("R9FEU", "LO88YA", BEACON_MODE, b2) < 0
             && beacon_pack("R9FEU", "LOX8CA", BEACON_MODE, b2) < 0
             && beacon_pack("R9FEU", "LO88C", BEACON_MODE, b2) < 0
             && beacon_pack("R9FEU", "LO88CAX", BEACON_MODE, b2) < 0
             && beacon_pack("R9FEU", "LO88CA", 16, b2) < 0;
        check("beacon encode refuses bad chars, lengths, locators, mode", ok);
        /* the receiver's check is chosen by the header type */
        ok = pkt_check_crc(PKT_TYP_BEACON, b, BEACON_BITS) == 0
             && pkt_check_crc(PKT_TYP_DATA, b, BEACON_BITS) != 0
             && pkt_check_crc(PKT_TYP_BEACON, b, BEACON_BITS + 1) != 0
             && pkt_check_crc(PKT_TYP_DATA, DATA_BITS_WANT,
                              (int)sizeof(DATA_BITS_WANT)) == 0
             && pkt_check_crc(PKT_TYP_BEACON, DATA_BITS_WANT,
                              (int)sizeof(DATA_BITS_WANT)) != 0;
        for (i = 0; i < BEACON_BITS; i++) {   /* every single-bit error */
            memcpy(b2, b, BEACON_BITS);
            b2[i] ^= 1;
            ok &= pkt_check_crc(PKT_TYP_BEACON, b2, BEACON_BITS) != 0
                  && beacon_unpack(b2, call, qth, NULL) != 0;
        }
        /* a CRC-valid packet with mode 14 is still refused (the article
         * defines only 15), as packets.Beacon.decode does */
        memcpy(b2, b, BEACON_BITS);
        b2[81] = 0;
        {
            uint8_t c = crc8_lte(b2, BEACON_BITS - 8);
            for (i = 0; i < 8; i++)
                b2[82 + i] = (uint8_t)((c >> (7 - i)) & 1);
        }
        ok &= pkt_check_crc(PKT_TYP_BEACON, b2, BEACON_BITS) == 0
              && beacon_unpack(b2, call, qth, NULL) != 0;
        check("beacon CRC-8 by header type; every 1-bit error and mode 14 "
              "refused", ok);
        /* the article's beacon header (verify_article), under ANY key:
         * the beacon is public on transmit */
        ok = 1;
        packets_set_net_key(0x5A);
        header_encode(1, PKT_TYP_BEACON, 0, 0, 90, hb);
        packets_set_net_key(0);
        for (i = 0; i < HEADER_BITS; i++)
            ok &= hb[i] == (uint8_t)(HDR_ARTICLE[i] - '0');
        check("beacon header = the article's, built under net key 0x5A", ok);
    }

    TX_CASE(NORM_BPSK);
    TX_CASE(NORM_QPSK);
    TX_CASE(NORM_QAM16);
    TX_CASE(ROBUST_BPSK);
    TX_CASE(EXTREME_BPSK);

    /* streamed burst: must match the fixed model sample for sample */
    {
        int want = tx_burst_len((link_mode_t)TX_BURST_MODE, TX_BURST_PKT_BITS,
                                (mod_type_t)TX_BURST_MOD,
                                (cc_rate_t)TX_BURST_SPD, TX_BURST_N,
                                TX_BURST_RESYNC);
        int n = tx_build_burst((link_mode_t)TX_BURST_MODE, TX_BURST_BITS,
                               TX_BURST_PKT_BITS, TX_BURST_N, PKT_TYP_DATA,
                               (mod_type_t)TX_BURST_MOD,
                               (cc_rate_t)TX_BURST_SPD, TX_BURST_RESYNC,
                               g_frame);
        int head_ok = n >= 64 && memcmp(g_frame, TX_BURST_HEAD,
                                        sizeof(TX_BURST_HEAD)) == 0;
        check("tx burst length prediction", want == TX_BURST_LEN);
        check("tx burst BURST bit-exact",
              n == TX_BURST_LEN && head_ok &&
              fnv64(g_frame, n) == TX_BURST_HASH);
    }
    /* a one-block burst with no resync IS a frame -- same samples */
    {
        static int16_t frame[600000];
        int a = tx_build_burst((link_mode_t)TX_BURST_MODE, TX_BURST_BITS,
                               TX_BURST_PKT_BITS, 1, PKT_TYP_DATA,
                               (mod_type_t)TX_BURST_MOD,
                               (cc_rate_t)TX_BURST_SPD, 0, g_frame);
        int b = tx_build_frame((link_mode_t)TX_BURST_MODE, TX_BURST_BITS,
                               TX_BURST_PKT_BITS, PKT_TYP_DATA,
                               (mod_type_t)TX_BURST_MOD,
                               (cc_rate_t)TX_BURST_SPD, frame);
        check("1-block burst == frame",
              a == b && a > 0 && memcmp(g_frame, frame,
                                        sizeof(int16_t) * (size_t)a) == 0);
    }

    /* the streaming transmitter must be bit-identical to the
     * frame-at-once path, checked chunk by chunk as it is pulled */
    {
        int n = tx_build_frame((link_mode_t)TX_NORM_QPSK_MODE,
                               TX_NORM_QPSK_PKT,
                               (int)sizeof(TX_NORM_QPSK_PKT), PKT_TYP_DATA,
                               (mod_type_t)TX_NORM_QPSK_MOD,
                               (cc_rate_t)TX_NORM_QPSK_SPD, g_frame);
        check("txs frame NORM_QPSK bit-exact (137-sample chunks)",
              stream_matches((link_mode_t)TX_NORM_QPSK_MODE,
                             TX_NORM_QPSK_PKT,
                             (int)sizeof(TX_NORM_QPSK_PKT), 1, PKT_TYP_DATA,
                             (mod_type_t)TX_NORM_QPSK_MOD,
                             (cc_rate_t)TX_NORM_QPSK_SPD, 0,
                             g_frame, n, TX_NORM_QPSK_HASH, 137));
    }
    {
        int n = tx_build_frame((link_mode_t)TX_EXTREME_BPSK_MODE,
                               TX_EXTREME_BPSK_PKT,
                               (int)sizeof(TX_EXTREME_BPSK_PKT), PKT_TYP_DATA,
                               (mod_type_t)TX_EXTREME_BPSK_MOD,
                               (cc_rate_t)TX_EXTREME_BPSK_SPD, g_frame);
        check("txs frame EXTREME_BPSK bit-exact (1-sample chunks)",
              stream_matches((link_mode_t)TX_EXTREME_BPSK_MODE,
                             TX_EXTREME_BPSK_PKT,
                             (int)sizeof(TX_EXTREME_BPSK_PKT), 1,
                             PKT_TYP_DATA,
                             (mod_type_t)TX_EXTREME_BPSK_MOD,
                             (cc_rate_t)TX_EXTREME_BPSK_SPD, 0,
                             g_frame, n, TX_EXTREME_BPSK_HASH, 1));
    }
    {
        int n = tx_build_burst((link_mode_t)TX_BURST_MODE, TX_BURST_BITS,
                               TX_BURST_PKT_BITS, TX_BURST_N, PKT_TYP_DATA,
                               (mod_type_t)TX_BURST_MOD,
                               (cc_rate_t)TX_BURST_SPD, TX_BURST_RESYNC,
                               g_frame);
        check("txs burst bit-exact (resync ZC crossed mid-chunk)",
              stream_matches((link_mode_t)TX_BURST_MODE, TX_BURST_BITS,
                             TX_BURST_PKT_BITS, TX_BURST_N, PKT_TYP_DATA,
                             (mod_type_t)TX_BURST_MOD,
                             (cc_rate_t)TX_BURST_SPD, TX_BURST_RESYNC,
                             g_frame, n, TX_BURST_HASH, 999));
    }

    {   /* The generator shares the receiver's scratch arena, which is
         * only safe because the link is half duplex (arena.h). Prove the
         * net under it: claim the arena for a receive phase mid-pull and
         * the transmission must STOP and say so, rather than carry on
         * emitting samples generated from someone else's leftovers. */
        int total = 0, first, after, clean;
        txs_t *t = txs_open((link_mode_t)TX_BURST_MODE, TX_BURST_BITS,
                            TX_BURST_PKT_BITS, TX_BURST_N, PKT_TYP_DATA,
                            (mod_type_t)TX_BURST_MOD,
                            (cc_rate_t)TX_BURST_SPD, TX_BURST_RESYNC,
                            0, &total);

        first = t ? txs_pull(t, g_frame, 256) : -1;
        clean = !txs_faulted();
        arena_claim(ARENA_RX);          /* a receive phase runs */
        after = t ? txs_pull(t, g_frame, 256) : -1;
        check("txs: a pull before the arena changes hands succeeds",
              first == 256 && clean);
        check("txs: a half-duplex violation stops the transmission",
              after == 0 && txs_faulted() && total > 512);
    }

    /* NET KEY (packets.c): a keyed DATA header fails under another key
     * and under key 0; a public (BEACON) header built under key 0 is
     * still accepted by a keyed receiver; key 0 is the unchanged CRC */
    {
        uint8_t hb[HEADER_BITS], hb0[HEADER_BITS], bb[HEADER_BITS];
        int ver, typ, mod, spd, len, ok = 1;
        packets_set_net_key(0);
        header_encode(1, PKT_TYP_DATA, 0, 0, 252, hb0);
        header_encode(1, PKT_TYP_BEACON, 0, 0, 90, bb);
        packets_set_net_key(0x5A);
        header_encode(1, PKT_TYP_DATA, 0, 0, 252, hb);
        ok &= memcmp(hb, hb0, 17) == 0 && memcmp(hb + 17, hb0 + 17, 8) != 0;
        ok &= header_decode(hb, &ver, &typ, &mod, &spd, &len) == 0 && len == 252;
        ok &= header_decode(hb0, &ver, &typ, &mod, &spd, &len) != 0; /* foreign */
        ok &= header_decode(bb, &ver, &typ, &mod, &spd, &len) == 0
              && typ == PKT_TYP_BEACON;                              /* public */
        {
            uint8_t bk[HEADER_BITS];   /* a beacon built by a KEYED station */
            header_encode(1, PKT_TYP_BEACON, 0, 0, 90, bk);
            ok &= memcmp(bk, bb, HEADER_BITS) == 0;
            packets_set_net_key(0x3C);
            ok &= header_decode(bk, &ver, &typ, &mod, &spd, &len) == 0
                  && typ == PKT_TYP_BEACON;                     /* other net */
            packets_set_net_key(0);
            ok &= header_decode(bk, &ver, &typ, &mod, &spd, &len) == 0
                  && typ == PKT_TYP_BEACON;                     /* open rx */
            packets_set_net_key(0x5A);
        }
        packets_set_net_key(0x3C);
        ok &= header_decode(hb, &ver, &typ, &mod, &spd, &len) != 0;   /* other net */
        packets_set_net_key(0);
        ok &= header_decode(hb, &ver, &typ, &mod, &spd, &len) != 0;   /* open rx */
        ok &= header_decode(hb0, &ver, &typ, &mod, &spd, &len) == 0;
        check("net key: keyed header round-trips, foreign/other-net fail, "
              "beacon public on rx AND tx", ok);
    }

    /* STATION ADDRESSING (packets.c): the destination rides in the header
     * seed of the addressed types. Golden against the Python twin; every
     * other id fails EXACTLY (not 1 in 256: the CRC is linear in its seed);
     * BEACON/BCAST are untouched by either address; id 0 is today's CRC. */
    {
        uint8_t hb[HEADER_BITS], h0[HEADER_BITS], hp[HEADER_BITS];
        int ver, typ, mod, spd, len, ok = 1, id, typs[3], k, leaks = 0;
        typs[0] = PKT_TYP_DATA; typs[1] = PKT_TYP_EXT_DATA;
        typs[2] = PKT_TYP_BCSTAT;
        packets_set_net_key(0x5A);
        packets_set_tx_addr(3);
        header_encode(1, PKT_TYP_DATA, 1, 2, 180, hb);
        ok &= memcmp(hb, HDR_ADDR_WANT, HEADER_BITS) == 0;
        check("addressing: header golden matches the Python twin", ok);
        ok = 1;
        for (k = 0; k < 3; k++) {
            packets_set_tx_addr(3);
            header_encode(1, typs[k], 0, 0, 100, hb);
            for (id = 0; id < 256; id++) {
                int r;
                packets_set_rx_addr(id);
                r = header_decode(hb, &ver, &typ, &mod, &spd, &len);
                if ((r == 0) != (id == 3))
                    leaks++;
            }
        }
        ok &= leaks == 0;
        /* id 0 on both ends: identical to the unaddressed header */
        packets_set_tx_addr(0);
        header_encode(1, PKT_TYP_DATA, 1, 2, 180, h0);
        packets_set_tx_addr(9);
        header_encode(1, PKT_TYP_BCAST, 1, 2, 180, hp);  /* not addressed */
        packets_set_rx_addr(0);
        ok &= header_decode(h0, &ver, &typ, &mod, &spd, &len) == 0;
        packets_set_rx_addr(17);
        ok &= header_decode(h0, &ver, &typ, &mod, &spd, &len) != 0;
        ok &= header_decode(hp, &ver, &typ, &mod, &spd, &len) == 0
              && typ == PKT_TYP_BCAST;
        packets_set_tx_addr(0);
        packets_set_rx_addr(0);
        packets_set_net_key(0);
        header_encode(1, PKT_TYP_DATA, 1, 2, 180, h0);
        ok &= memcmp(h0, HDR_BITS_WANT, HEADER_BITS) == 0;
        check("addressing: only the addressed id passes (3 types x 256 ids), "
              "broadcast and id 0 unchanged", ok);
    }

    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
