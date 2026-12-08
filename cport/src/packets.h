/* Packet bit layouts -- C twin of ofdm_phy/packets.py.
 * Header: ver(2) typ(3) mod(2) spd(2) len(8) + CRC-8  -> 25 bits
 * Data:   reserved(20) payload(8*n) + CRC-16          -> 36 + 8*n bits
 * Beacon: callsign(53, Base38) qth(25) mode(4) + CRC-8 -> 90 bits
 * All fields MSB-first. */
#ifndef OFDM_PACKETS_H
#define OFDM_PACKETS_H

#include <stdint.h>

#define HEADER_BITS 25
#define PKT_TYP_BEACON 0
#define PKT_TYP_DATA 4
/* extended data frame: header `len` counts payload BYTES (not packet
 * bits) -> payloads up to 255 bytes; conv FEC only (LDPC K=256 is too
 * small). C-stack extension beyond the article's format. */
#define PKT_TYP_EXT_DATA 5
/* broadcast (non-ARQ): Data-shaped, but the reserved field is NOT a link
 * control word and the frame must never reach the ARQ reassembler */
#define PKT_TYP_BCAST 6
/* broadcast STATS reply (receiver -> sender, unicast): Data-shaped,
 * answers the end-of-block marker; never reaches the ARQ reassembler */
#define PKT_TYP_BCSTAT 7

/* packet bit count from a decoded header (type-dependent len units) */
#define PKT_BITS_FROM_HDR(typ, len) \
    ((typ) == PKT_TYP_EXT_DATA ? 36 + 8 * (len) : (len))

/* NET KEY (packets.Header in the model): seeds the header CRC-8 with
 * 0xFF ^ key, so a stranger's link frame fails at the header instead of
 * feeding its link-control word to the station; key 0 is the article's
 * CRC. BEACON and BCAST frames are public: a keyed receiver still
 * accepts them under key 0. A BEACON is also BUILT under key 0 whatever
 * the key, so stations on every net read it; a BCAST carries the
 * sender's key. One key per program (one station). */
void packets_set_net_key(uint8_t key);
uint8_t packets_net_key(void);

/* STATION ADDRESSING (docs/link.md "Addressing"). The DESTINATION of a
 * link or stats frame rides in the header CRC-8 seed beside the net key:
 * seed = 0xFF ^ key ^ packets_addr_hash(dst) for the ADDRESSED types
 * (DATA, EXT_DATA, BCSTAT). The CRC is linear in its seed and its
 * polynomial has a constant term, so on a fixed header two seeds never
 * give the same CRC: an error-free frame addressed to another station
 * ALWAYS fails at the header -- before its data block, a burst walk, the
 * ladder or the rung tracking see it -- at zero air cost. Id 0 means
 * "unaddressed" and hashes to 0, so a station with addressing off builds
 * and accepts exactly the frames it always did; an addressed station and
 * an unaddressed one ignore each other's link frames. BEACON and BCAST
 * are not addressed (public, unchanged). The tx address is set by the
 * station immediately before each build (the header is encoded inside
 * the build call); the rx address is this station's own id. Known alias:
 * (key K, id d) is (key K ^ hash(d), id 0) on the air. */
#define PKT_TYP_ADDRESSED(t) \
    ((t) == PKT_TYP_DATA || (t) == PKT_TYP_EXT_DATA || (t) == PKT_TYP_BCSTAT)
uint8_t packets_addr_hash(int id);   /* (id * 0x9D) & 0xFF: a bijection */
void packets_set_tx_addr(int id);    /* destination of the next build */
int packets_tx_addr(void);
void packets_set_rx_addr(int id);    /* this station's own id; 0 = off */
int packets_rx_addr(void);

void header_encode(int ver, int typ, int mod, int spd, int len,
                   uint8_t out[HEADER_BITS]);

/* returns bit count = 20 + 8*payload_len + 16 */
int data_encode(uint32_t reserved, const uint8_t *payload, int payload_len,
                uint8_t *out);

/* parse + CRC-check a received header; returns 0 or -1 on CRC mismatch */
int header_decode(const uint8_t bits[HEADER_BITS], int *ver, int *typ,
                  int *mod, int *spd, int *len);

/* CRC-16 check over a Data packet's bits (reserved+payload+crc) */
int data_check_crc(const uint8_t *bits, int nbits);

/* The data-block check a receiver applies, chosen by the HEADER's type:
 * a beacon is exactly BEACON_BITS with a CRC-8, every other type is
 * Data-shaped with a CRC-16. 0 = good. */
int pkt_check_crc(int typ, const uint8_t *bits, int nbits);

/* CALLSIGN BEACON (packets.Beacon, the article's typ 0): a 10-character
 * Base38 callsign (alphabet " 0-9A-Z/", left-aligned, space-padded, 53
 * bits), a 6-character Maidenhead locator (field A-R, square 0-9,
 * subsquare A-X; 25 bits), a 4-bit mode (BEACON_MODE, the only value
 * the article defines) and crc8_lte over the 82 bits before it -- NOT
 * the header's keyed seed. Public on both ends (hdr_seed). Lowercase
 * input is accepted and upper-cased; anything else outside those sets
 * is refused (-1), and so are an empty or over-long callsign. Unpack
 * checks the CRC, the mode and both value ranges, and returns the
 * callsign trimmed. Not to be confused with the firmware's JTAG status
 * record, also called "beacon". */
#define BEACON_BITS 90
#define BEACON_MODE 15
#define BEACON_CALL_MAX 10
int beacon_call_value(const char *call, uint64_t *out);
int beacon_qth_value(const char *qth, uint32_t *out);
int beacon_pack(const char *call, const char *qth, int mode,
                uint8_t out[BEACON_BITS]);
int beacon_unpack(const uint8_t bits[BEACON_BITS],
                  char call[BEACON_CALL_MAX + 1], char qth[7], int *mode);

/* A station's identity in CALL_QTH_BYTES bytes: the beacon's callsign
 * (53 bits) and locator (25 bits) values, MSB first, then 2 zero bits --
 * the beacon's first 78 bits without its mode and CRC-8, because the
 * frame that carries it has a CRC-16 of its own (the capability record,
 * station.h). Same rules as beacon_pack; unpack also refuses nonzero pad
 * bits and an out-of-range value, and returns the callsign trimmed. */
#define CALL_QTH_BYTES 10
int call_qth_pack(const char *call, const char *qth,
                  uint8_t out[CALL_QTH_BYTES]);
int call_qth_unpack(const uint8_t in[CALL_QTH_BYTES],
                    char call[BEACON_CALL_MAX + 1], char qth[7]);

#endif /* OFDM_PACKETS_H */
