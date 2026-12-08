#include "packets.h"
#include "bits.h"
#include <string.h>

static uint8_t *put_bits(uint8_t *out, uint32_t val, int count)
{
    int i;
    for (i = count - 1; i >= 0; i--)
        *out++ = (uint8_t)((val >> i) & 1);
    return out;
}

static uint8_t g_net_key = 0;
static int g_tx_addr = 0, g_rx_addr = 0;   /* station ids, 0 = unaddressed */

void packets_set_net_key(uint8_t key) { g_net_key = key; }
uint8_t packets_net_key(void) { return g_net_key; }

uint8_t packets_addr_hash(int id) { return (uint8_t)((id * 0x9D) & 0xFF); }
void packets_set_tx_addr(int id) { g_tx_addr = id & 0xFF; }
int packets_tx_addr(void) { return g_tx_addr; }
void packets_set_rx_addr(int id) { g_rx_addr = id & 0xFF; }
int packets_rx_addr(void) { return g_rx_addr; }

/* the header CRC-8 seed for type `typ` addressed to station `id` */
static uint32_t hdr_seed(int typ, int id)
{
    uint32_t s;
    /* A callsign beacon identifies the station to EVERY listener, so it
     * is public on transmit too: its header is always built under key
     * 0, and a receiver on any net key accepts it (header_decode's
     * key-0 re-check). BCAST still carries the sender's key. */
    if (typ == PKT_TYP_BEACON)
        return 0xFFu;
    s = 0xFFu ^ g_net_key;
    if (PKT_TYP_ADDRESSED(typ))
        s ^= packets_addr_hash(id);
    return s;
}

void header_encode(int ver, int typ, int mod, int spd, int len,
                   uint8_t out[HEADER_BITS])
{
    uint8_t *p = out;
    p = put_bits(p, (uint32_t)ver, 2);
    p = put_bits(p, (uint32_t)typ, 3);
    p = put_bits(p, (uint32_t)mod, 2);
    p = put_bits(p, (uint32_t)spd, 2);
    p = put_bits(p, (uint32_t)len, 8);
    put_bits(p, crc8_lte_seed(out, 17, hdr_seed(typ, g_tx_addr)), 8);
}

int data_encode(uint32_t reserved, const uint8_t *payload, int payload_len,
                uint8_t *out)
{
    uint8_t *p = out;
    int i;
    p = put_bits(p, reserved, 20);
    for (i = 0; i < payload_len; i++)
        p = put_bits(p, payload[i], 8);
    put_bits(p, crc16_ccitt(out, 20 + 8 * payload_len), 16);
    return 20 + 8 * payload_len + 16;
}

static uint32_t get_bits(const uint8_t *bits, int off, int count)
{
    uint32_t v = 0;
    int i;
    for (i = 0; i < count; i++)
        v = (v << 1) | (bits[off + i] & 1);
    return v;
}

int header_decode(const uint8_t bits[HEADER_BITS], int *ver, int *typ,
                  int *mod, int *spd, int *len)
{
    uint32_t their = get_bits(bits, 17, 8);
    int t = (int)get_bits(bits, 2, 3);
    if (crc8_lte_seed(bits, 17, hdr_seed(t, g_rx_addr)) != their) {
        /* public types (beacons, broadcasts) are still accepted under
         * key 0 by a keyed receiver */
        if (g_net_key == 0 || (t != PKT_TYP_BEACON && t != PKT_TYP_BCAST)
            || crc8_lte(bits, 17) != their)
            return -1;
    }
    *ver = (int)get_bits(bits, 0, 2);
    *typ = t;
    *mod = (int)get_bits(bits, 5, 2);
    *spd = (int)get_bits(bits, 7, 2);
    *len = (int)get_bits(bits, 9, 8);
    return 0;
}

int data_check_crc(const uint8_t *bits, int nbits)
{
    if (nbits < 36)
        return -1;
    return crc16_ccitt(bits, nbits - 16) == get_bits(bits, nbits - 16, 16)
               ? 0 : -1;
}

int pkt_check_crc(int typ, const uint8_t *bits, int nbits)
{
    if (typ == PKT_TYP_BEACON)
        return nbits == BEACON_BITS
                       && crc8_lte(bits, BEACON_BITS - 8)
                              == get_bits(bits, BEACON_BITS - 8, 8)
                   ? 0 : -1;
    return data_check_crc(bits, nbits);
}

/* ---- callsign beacon (packets.Beacon) ---- */

static const char BCN_ALPHABET[] = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/";
#define BCN_BASE 38
#define BCN_QTH_SPAN (18u * 18u * 10u * 10u * 24u * 24u)   /* 18662400 */

static int bcn_index(char c)
{
    int i;
    if (c >= 'a' && c <= 'z')
        c = (char)(c - 'a' + 'A');
    for (i = 0; i < BCN_BASE; i++)
        if (BCN_ALPHABET[i] == c)
            return i;
    return -1;
}

static uint64_t bcn_call_span(void)
{
    uint64_t v = 1;
    int i;
    for (i = 0; i < BEACON_CALL_MAX; i++)
        v *= BCN_BASE;
    return v;   /* 38^10 = 6278211847988224 < 2^53 */
}

static uint8_t *put_bits64(uint8_t *out, uint64_t val, int count)
{
    int i;
    for (i = count - 1; i >= 0; i--)
        *out++ = (uint8_t)((val >> i) & 1);
    return out;
}

static uint64_t get_bits64(const uint8_t *bits, int off, int count)
{
    uint64_t v = 0;
    int i;
    for (i = 0; i < count; i++)
        v = (v << 1) | (bits[off + i] & 1);
    return v;
}

int beacon_call_value(const char *call, uint64_t *out)
{
    int b = 0, e, i, n;
    uint64_t v = 0;
    if (!call)
        return -1;
    e = 0;
    while (call[e])
        e++;
    while (b < e && call[b] == ' ')
        b++;
    while (e > b && call[e - 1] == ' ')
        e--;
    n = e - b;
    if (n < 1 || n > BEACON_CALL_MAX)
        return -1;
    for (i = 0; i < BEACON_CALL_MAX; i++) {   /* left-aligned, space pad */
        int d = i < n ? bcn_index(call[b + i]) : 0;
        if (d < 0)
            return -1;
        v = v * BCN_BASE + (uint64_t)d;
    }
    *out = v;
    return 0;
}

int beacon_qth_value(const char *qth, uint32_t *out)
{
    char q[6];
    int i;
    if (!qth)
        return -1;
    for (i = 0; i < 6; i++) {
        char c = qth[i];
        if (!c)
            return -1;
        q[i] = (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c;
    }
    if (qth[6])
        return -1;
    if (q[0] < 'A' || q[0] > 'R' || q[1] < 'A' || q[1] > 'R'
        || q[2] < '0' || q[2] > '9' || q[3] < '0' || q[3] > '9'
        || q[4] < 'A' || q[4] > 'X' || q[5] < 'A' || q[5] > 'X')
        return -1;
    *out = (uint32_t)(q[0] - 'A');
    *out = *out * 18 + (uint32_t)(q[1] - 'A');
    *out = *out * 10 + (uint32_t)(q[2] - '0');
    *out = *out * 10 + (uint32_t)(q[3] - '0');
    *out = *out * 24 + (uint32_t)(q[4] - 'A');
    *out = *out * 24 + (uint32_t)(q[5] - 'A');
    return 0;
}

int beacon_pack(const char *call, const char *qth, int mode,
                uint8_t out[BEACON_BITS])
{
    uint64_t cv;
    uint32_t qv;
    uint8_t *p = out;
    if (beacon_call_value(call, &cv) != 0 || beacon_qth_value(qth, &qv) != 0
        || mode < 0 || mode > 15)
        return -1;
    p = put_bits64(p, cv, 53);
    p = put_bits(p, qv, 25);
    p = put_bits(p, (uint32_t)mode, 4);
    put_bits(p, crc8_lte(out, BEACON_BITS - 8), 8);
    return BEACON_BITS;
}

int beacon_unpack(const uint8_t bits[BEACON_BITS], char call[BEACON_CALL_MAX + 1],
                  char qth[7], int *mode)
{
    uint64_t cv = get_bits64(bits, 0, 53);
    uint32_t qv = get_bits(bits, 53, 25);
    int m = (int)get_bits(bits, 78, 4), i, b, e;
    char tmp[BEACON_CALL_MAX];
    if (pkt_check_crc(PKT_TYP_BEACON, bits, BEACON_BITS) != 0
        || m != BEACON_MODE || cv >= bcn_call_span() || qv >= BCN_QTH_SPAN)
        return -1;
    for (i = BEACON_CALL_MAX - 1; i >= 0; i--) {
        tmp[i] = BCN_ALPHABET[cv % BCN_BASE];
        cv /= BCN_BASE;
    }
    b = 0;
    e = BEACON_CALL_MAX;
    while (b < e && tmp[b] == ' ')
        b++;
    while (e > b && tmp[e - 1] == ' ')
        e--;
    if (e == b)
        return -1;   /* an all-blank callsign is not an identification */
    for (i = 0; i < e - b; i++)
        call[i] = tmp[b + i];
    call[e - b] = 0;
    qth[5] = (char)('A' + qv % 24); qv /= 24;
    qth[4] = (char)('A' + qv % 24); qv /= 24;
    qth[3] = (char)('0' + qv % 10); qv /= 10;
    qth[2] = (char)('0' + qv % 10); qv /= 10;
    qth[1] = (char)('A' + qv % 18); qv /= 18;
    qth[0] = (char)('A' + qv % 18);
    qth[6] = 0;
    if (mode)
        *mode = m;
    return 0;
}

int call_qth_pack(const char *call, const char *qth,
                  uint8_t out[CALL_QTH_BYTES])
{
    uint8_t bits[BEACON_BITS];
    int i;
    if (beacon_pack(call, qth, BEACON_MODE, bits) != BEACON_BITS)
        return -1;
    memset(out, 0, CALL_QTH_BYTES);
    for (i = 0; i < 78; i++)          /* callsign + locator, no mode/CRC */
        if (bits[i])
            out[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
    return 0;
}

int call_qth_unpack(const uint8_t in[CALL_QTH_BYTES],
                    char call[BEACON_CALL_MAX + 1], char qth[7])
{
    uint8_t bits[BEACON_BITS];
    int i;
    if (in[CALL_QTH_BYTES - 1] & 0x03)
        return -1;                    /* the pad bits must be zero */
    for (i = 0; i < 78; i++)
        bits[i] = (uint8_t)((in[i >> 3] >> (7 - (i & 7))) & 1);
    put_bits(bits + 78, BEACON_MODE, 4);
    put_bits(bits + 82, crc8_lte(bits, BEACON_BITS - 8), 8);
    return beacon_unpack(bits, call, qth, 0);
}
