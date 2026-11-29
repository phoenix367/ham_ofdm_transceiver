#include "packets.h"
#include "bits.h"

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
    uint32_t s = 0xFFu ^ g_net_key;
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
