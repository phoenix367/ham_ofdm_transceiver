/* Host link protocol for the OFDM modem as a USB device.
 *
 * WHY NOT CDC-ACM. A USB-serial bridge is the obvious way to get a
 * modem onto a PC and the wrong one here: it enumerates as yet another
 * /dev/ttyACM* or /dev/ttyUSB*, indistinguishable from every other
 * adapter on the bus, so the host has to guess which port is the modem
 * -- and guesses wrong when the numbering shifts on the next boot. It
 * also reduces a packet interface to a byte stream, so framing has to
 * be reinvented on top anyway, without the reliability guarantees USB
 * already provides.
 *
 * Instead the modem is its own device class: a vendor-specific
 * interface with bulk endpoints, a fixed VID/PID, and a serial string
 * derived from the STM32's 96-bit unique ID. The host finds it by
 * identity rather than by port number, and udev can give it a stable
 * name per unit. See usb_desc.h.
 *
 * WHAT CROSSES THE LINK. The MCU runs the whole stack -- PHY, FEC, link
 * layer, ARQ -- so this carries MESSAGES and CONTROL, not audio.
 * Roughly 27 bytes per frame at up to a few frames a second: the link
 * is idle by USB standards, and its job is identity and framing rather
 * than throughput. An optional audio tap exists for debugging and is
 * off by default.
 *
 * FRAMING. Bulk transfers preserve packet boundaries only up to the
 * endpoint size, and a host may coalesce reads, so frames are
 * self-delimiting:
 *
 *     A5 5A | type:u8 | len:u16le | payload[len]     (5-byte header)
 *
 * Two sync bytes rather than one so that resynchronising after a
 * truncated transfer is cheap and unambiguous enough in practice. No
 * checksum: USB already CRCs every packet and retries, and a second
 * layer of integrity here would be answering a question the bus has
 * already answered.
 */
#ifndef OFDM_USB_PROTO_H
#define OFDM_USB_PROTO_H

#include <stdint.h>

#define UP_SYNC0 0xA5u
#define UP_SYNC1 0x5Au
#define UP_HDR_LEN 5   /* sync0 sync1 type len_lo len_hi */
/* FRAMING VERSION 2 (bInterfaceProtocol 2, usb_desc.h) ends every frame
 * with a CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no
 * final xor; Python's binascii.crc_hqx(data, 0xFFFF)) over type, len and
 * payload, low byte first. Version 1 had none, and a host that lost
 * bytes mid-frame (a cancelled USB read -- modem-protocol.md §4.2) got
 * the frame CORRUPTED: the parser filled the hole from the next frames
 * and handed it on. Measured: a file part 128 bytes short, delivered.
 * With the CRC such a frame is dropped and counted (`crc_errors`), and
 * the frames after it still arrive.
 *
 * A v1 frame is the v2 frame without its last UP_CRC_LEN bytes, which is
 * how a host still talks to firmware that predates this: encode v2,
 * strip the trailer, and run its parser with framing = 1. */
#define UP_CRC_LEN 2
#define UP_FRAMING_V1 1
#define UP_FRAMING_V2 2
/* bytes on the wire for an n-byte payload: size EVERY frame buffer with
 * this, never UP_HDR_LEN + n (that is one CRC short) */
#define UP_FRAME_LEN(n) (UP_HDR_LEN + (n) + UP_CRC_LEN)
/* One decoded message plus its sub-header; also the largest thing the
 * link layer will hand up in one piece. */
/* One frame must carry one station message plus its qos byte, and the
 * boards now hold 2 kB messages (a 256-byte message was 2 fragments,
 * so a transfer paid one acknowledgment per 260 bytes -- ~50 B/s at
 * rung 12 where the raw rate is ~1 kbit/s). */
#ifndef UP_MAX_PAYLOAD
#define UP_MAX_PAYLOAD 3336
#endif
#define UP_MAX_FRAME UP_FRAME_LEN(UP_MAX_PAYLOAD)

/* host -> device */
enum {
    UP_CMD_INFO    = 0x01, /* -- */
    UP_CMD_SUBMIT  = 0x02, /* qos:u8, data[] */
    UP_CMD_CONFIG  = 0x03, /* key:u8, value:i32le */
    UP_CMD_PING    = 0x04, /* token:u32le */
    UP_CMD_RESET   = 0x05, /* -- : re-init the station, keep the link up */
    UP_CMD_BCAST   = 0x06, /* ptype:u8, rung:u8 (0xFF = link's last rung),
                            * data[] -- start a NON-ARQ broadcast. One
                            * command is one broadcast; nothing is ever
                            * retransmitted. */
    UP_CMD_DISCONNECT = 0x07, /* -- : the host program is closing. Drops
                            * the "host attached" indication at once
                            * instead of after HOST_ALIVE_MS of missed
                            * pings; changes no station state. */
    /* STATION ADDRESSING (UP_CAP_ADDR; docs/link.md "Addressing") */
    UP_CMD_SUBMIT_TO = 0x08, /* dst:u8, qos:u8, data[] -- SUBMIT to a
                            * named station (1..254). Refused (a log
                            * line) when addressing is off or dst is
                            * not another station. */
    UP_CMD_PEERS   = 0x09, /* -- : answered by UP_EVT_PEERS */
    /* CALLSIGN BEACON (UP_CAP_BEACON; docs/link.md "Identifying the
     * station"): op:u8, then
     *   UP_BEACON_SET:  call[10] qth[6], ASCII, space-padded -- the
     *                   identity; an all-blank call clears it
     *   UP_BEACON_SEND: rung:u8 (0xFF = the beacon_rung key) -- key one
     *                   beacon now
     * Refusals (bad identity, none set, board IDLE) are log lines. */
    UP_CMD_BEACON  = 0x0A
};

#define UP_BEACON_SET  0
#define UP_BEACON_SEND 1
#define UP_BEACON_CALL_LEN 10   /* = packets.h BEACON_CALL_MAX */
#define UP_BEACON_SET_LEN (1 + UP_BEACON_CALL_LEN + 6)

/* device -> host */
enum {
    UP_RSP_INFO    = 0x81, /* see up_info_t */
    UP_EVT_MESSAGE = 0x82, /* qos:u8, data[] */
    UP_EVT_STATUS  = 0x83, /* see up_status_t */
    UP_EVT_DIAG    = 0x84, /* ev:u8, a..d:i32le, t_ms:u32le */
    UP_RSP_PONG    = 0x85, /* token:u32le, echoed */
    UP_EVT_LOG     = 0x86, /* utf-8 text, no terminator */
    UP_EVT_AUDIO   = 0x87, /* int16le samples, debug tap, off by default */
    UP_EVT_BCAST   = 0x88, /* received broadcast. flags:u8 (bit7 = start,
                            * low nibble then carries the ptype; bit6 =
                            * EOS, payload is stats: frames_ok:u16le,
                            * frames_lost:u16le, snr_q8:i16le), else
                            * payload = reassembled data bytes as they
                            * decode -- STREAMED, the host stores or
                            * prints them; gaps are never repaired. */
    UP_EVT_MSG_FROM = 0x89, /* src:u8 -- the station the NEXT
                            * UP_EVT_MESSAGE came from (addressing on).
                            * Always pushed together with that message,
                            * never alone; a host that ignores it still
                            * gets every message. */
    UP_EVT_BEACON  = 0x8B, /* a callsign beacon was heard: rung:u8 (the
                            * rung it was sent at, 0xFF unknown),
                            * snr_q8:i16le, mode:u8 (the packet's mode
                            * field, 15), call[10], qth[6] -- ASCII,
                            * space-padded. UP_BEACON_EVT_LEN bytes;
                            * fields are only ever appended. */
    UP_EVT_PEERS   = 0x8A  /* n:u8, then n x UP_PEER_ENTRY_LEN entries:
                            * id:u8, flags:u8 (bit0 active, bit1 its
                            * capability record held), req_rung:u8 (the
                            * rung we ask it to send at), tx_rung:i8 (the
                            * rung we would send at, -1 none), snr_q8:i16
                            * (last frame heard), heard_age_s:u16 (0xFFFF
                            * never), n_rx:u16, n_tx:u16 */
};

#define UP_BEACON_EVT_LEN (4 + UP_BEACON_CALL_LEN + 6)   /* 20 */
#define UP_PEER_ENTRY_LEN 12
#define UP_PEERS_MAX 16        /* bound for decoders; a station has fewer */

/* UP_CMD_CONFIG keys */
enum {
    UP_CFG_RUNG_CEILING = 1, /* operator cap on the rate ladder */
    UP_CFG_BURST_WINDOW = 2,
    UP_CFG_BURST_STREAM = 3, /* 0/1 */
    UP_CFG_FREQ_TRIM_MHZ= 4, /* millihertz, signed */
    UP_CFG_AUDIO_TAP    = 5, /* 0 = off, else decimation factor */
    UP_CFG_ANCHOR       = 6, /* 0/1, AFC frequency reference */
    UP_CFG_DIAG_STREAM  = 7, /* 0/1, default OFF -- see usb_modem.c */
    UP_CFG_CODECS       = 9, /* CODEC_* bitmap the ATTACHED HOST can
                              * decode. The board moves bytes and has no
                              * codec of its own, so the only station that
                              * can answer "what voice can you play?" is
                              * the program on the far side of USB -- it
                              * declares here and the board carries it
                              * into the capability record. Unset = 0 =
                              * "never said", which is not "none". */
    UP_CFG_NET_KEY      = 10, /* header CRC-8 seed (packets.h): frames of
                               * other nets fail at the header; 0 = open */
    UP_CFG_WIN_MAX      = 8, /* streamed-window ceiling we accept AND
                              * send (1..BURST_STREAM_MAX); declared to
                              * the peer in the capability record, as
                              * RUNG_CEILING now also is */
    /* CHANNEL DEBUG MODE (chanimp.h): impair this board's OWN transmit
     * output so the peer sees a channel instead of a cross-wire. Not
     * station state; a test aid. Off by default. */
    UP_CFG_CHAN_SNR     = 12, /* AWGN, dB re the clean signal's mean
                               * power; 999 (CHANIMP_OFF) = no noise */
    UP_CFG_CHAN_FADE    = 13, /* Rayleigh Doppler spread, centi-Hz;
                               * 0 = no fading (CCIR 520: 10 good,
                               * 50 moderate, 100 poor) */
    UP_CFG_CHAN_DELAY   = 14, /* second path delay, 0.1 ms units;
                               * 0 = one flat tap (5 good, 10
                               * moderate, 20 poor) */
    /* PTT on PB14 (ptt.h): the pin is keyed for every transmission;
     * these add time around the frame for a RADIO on the pin. Both 0 by
     * default (the cable stand has no radio), clamped to 0..2000. */
    UP_CFG_PTT_LEAD     = 15, /* ms of mid-rail AFTER keying, before the
                               * frame: the radio's TX attack time */
    UP_CFG_PTT_TAIL     = 16, /* ms of mid-rail after the frame, before
                               * releasing */
    /* which pin the receiver samples (radio firmware): 0 = PA6, the
     * board-to-board wire (default); 1 = PA0, a radio's audio through
     * an RC front end. Switched between two ADC conversions, so the
     * wire can stay connected while a radio is tried on the other pin. */
    UP_CFG_RX_INPUT     = 17,
    /* the radio MICROPHONE output's level (radio firmware): DAC1_OUT2
     * (PA5) carries every transmitted sample into an AIOC-style network
     * whose attenuator leg ends on PA3. 0 = MIC level (default: PA3
     * open-drain LOW, attenuator in, ~24 mV peak); 1 = LINE level (PA3
     * released, ~0.3 V peak, 22 dB hotter). PA4 and the wire are not
     * affected either way. */
    UP_CFG_MIC_BOOST    = 18,
    /* the radio mic output's DIGITAL gain (radio firmware), whole dB,
     * clamped to -40..0, default 0: scales DAC channel 2 (PA5) only,
     * so the radio's level is set without touching the wire on PA4.
     * For finding the level a radio's limiter leaves alone. */
    UP_CFG_MIC_GAIN     = 19,
    /* an ACTION, not a setting (radio firmware): writing N > 0 keys ONE
     * linear test sweep 280 -> 2700 Hz lasting N ms (clamped 100..30000)
     * as soon as the transmitter is idle -- PTT, lead and tail, both DAC
     * channels, mic_gain and mic_boost all apply, at the RMS of a modem
     * frame. Announced by a log line; counted in tx_frames. */
    UP_CFG_CHIRP        = 20,
    /* station: how many times a frame that expects an answer is sent
     * without one before its message is DROPPED (station.h
     * ST_MAX_TRIES, default 8; 0 = unlimited, clamped to 100). After a
     * drop the peer counts as gone and later messages get ST_LOST_TRIES
     * until a frame of its is heard. Every drop is announced by an
     * EVT_LOG line and counted in the status frame's `dropped`. */
    UP_CFG_MAX_TRIES    = 21,
    /* the RECEIVE GATE (radio firmware), 0/1, default 1: the receivers
     * start a frame only while carrier sense saw a carrier at its
     * preamble (rx_stream.c "RECEIVE GATE"), so an idle board ignores
     * noise -- an open-squelch radio's hiss no longer holds it in failed
     * acquisitions. The gate opens by itself on a loud input carrier
     * sense cannot judge; 0 turns it off (weak-signal work: an FM
     * carrier too weak to quiet the hiss 8 dB is not heard with it on) */
    UP_CFG_RX_GATE      = 22,
    /* BROADCAST PTT HOLD (radio firmware), 0/1, default 1: a broadcast
     * stream keeps the transmitter keyed between its groups, on
     * mid-rail silence, instead of keying each group separately -- one
     * PTT lead, one squelch opening at the far radio, for the stream.
     * Released at the stream's end, for a block-stats reply window,
     * after BC_HOLD_IDLE_MS with nothing to send, and after
     * BC_HOLD_MAX_S of continuous carrier (carrier-sense time
     * constants). 0 = one keying per group, the original behaviour */
    UP_CFG_BC_HOLD      = 23,
    /* the test chirp's sweep range in Hz (radio firmware), read when a
     * `chirp` starts: default 280 -> 2700 (the modem band); widen it to
     * find a radio path's edges. Clamped to 50..5800, lo < hi */
    UP_CFG_CHIRP_LO     = 24,
    UP_CFG_CHIRP_HI     = 25,
    /* STATION ADDRESSING: this station's id, 0 = off (every frame as
     * before), 1..254. Changing it starts the link over: queued and
     * in-flight messages are dropped and every peer is forgotten. */
    UP_CFG_STATION_ID   = 26,
    /* where a plain SUBMIT goes (and whose record the status frame's
     * peer_* fields describe): 1..254, 0 = none -- SUBMIT is then
     * refused while addressing is on */
    UP_CFG_PEER         = 27,
    /* CALLSIGN BEACON timer (ident.h): 0 off (only on command), 1 while
     * active (every beacon_every s of activity and at its end), 2 every
     * beacon_every s regardless */
    UP_CFG_BEACON_AUTO  = 28,
    UP_CFG_BEACON_EVERY = 29,   /* seconds, clamped to 60..86400 */
    UP_CFG_BEACON_RUNG  = 30    /* default rung of a beacon, 0 = EXTREME */
};

/* --- payload layouts, all little-endian, all fixed size ------------- */

typedef struct {
    uint8_t  proto_ver;      /* this protocol's version, 1 */
    uint8_t  n_modes;        /* 3 */
    uint16_t fw_ver;         /* (major<<8)|minor */
    uint8_t  uid[12];        /* STM32 96-bit unique ID, as read */
    uint32_t caps;           /* UP_CAP_* */
    uint32_t sample_rate;    /* 12000 */
    uint16_t msg_max;        /* the station's ST_MSG_MAX: the largest
                              * message SUBMIT accepts (0 from an older
                              * firmware: assume 256) */
} up_info_t;

#define UP_CAP_LDPC       (1u << 0)
#define UP_CAP_EXT_FRAMES (1u << 1)
#define UP_CAP_BURST      (1u << 2)
#define UP_CAP_AUDIO_TAP  (1u << 3)
#define UP_CAP_BCAST      (1u << 4)
#define UP_CAP_ADDR       (1u << 5)  /* station addressing: SUBMIT_TO,
                                      * PEERS, MSG_FROM, config keys
                                      * station_id / peer */
#define UP_CAP_BEACON     (1u << 6)  /* callsign beacon: CMD_BEACON,
                                      * EVT_BEACON, keys 28-30 */

typedef struct {
    int32_t  rung;           /* current tx rung, -1 = none yet */
    int32_t  snr_q8;         /* last SNR, dB in Q8 */
    uint32_t tx_frames, rx_frames, timeouts, retransmissions;
    uint16_t q_ctl, q_inter, q_bulk;  /* queue depths */
    uint8_t  busy;           /* the CHANNEL as the board sees it,
                              * UP_CHAN_* bits; 0 = not reported */
    uint8_t  pending;        /* a frame awaiting acknowledgement */
    /* what the PEER declared in the capability handshake (station.h
     * FLAG_CAPS). peer_state: 0 unknown, 1 legacy (never answered),
     * 2 record held, 3 record held and ours confirmed. Absent from an
     * older firmware's status frame; decoders default it to 0. */
    uint8_t  peer_state, peer_caps;
    uint16_t peer_msg_max;
    uint8_t  peer_win_max;
    uint8_t  peer_max_rung1; /* peer's declared rung ceiling + 1; 0 =
                              * unspecified (an older record) */
    uint16_t bc_free;        /* free bytes in the broadcast source
                              * buffer (chunked broadcastfile pacing) */
    int8_t   rung_now;       /* the rung the next frame would go out at,
                              * as opposed to `rung` above, which is the
                              * last one actually TRANSMITTED and may be
                              * hours old. -1 = no rung yet,
                              * UP_RUNG_ABSENT = older firmware did not
                              * send the field at all. */
    int16_t  temp_q8;        /* die temperature, degrees C in Q8, from
                              * the part's internal sensor (src/temp.h).
                              * UP_TEMP_NONE when there is no sensor:
                              * every host build, and a board whose
                              * calibration words did not check out.
                              * Absent from an older firmware's frame;
                              * decoders default it to UP_TEMP_NONE. */
    uint8_t  peer_codecs;    /* CODEC_* the PEER declared it can decode
                              * (station.h). 0 = it never said, which is
                              * NOT "supports none": a peer predating the
                              * field, or one whose host never called
                              * config("codecs", ...). A sender chooses a
                              * codec from this; what it does about 0 is
                              * its own policy. Absent from an older
                              * firmware's frame; decoders default 0. */
    uint16_t dropped;        /* messages abandoned at the retransmission
                              * limit (UP_CFG_MAX_TRIES), saturating.
                              * Absent from an older firmware's frame --
                              * which never dropped one: decode as 0. */
    /* station addressing; 0 when off, and from an older firmware */
    uint8_t  station_id;     /* this station's id */
    uint8_t  dst;            /* default destination (UP_CFG_PEER); the
                              * peer_* fields above describe ITS record */
    uint8_t  active;         /* the peer the station is talking to now */
    /* BULK DELIVERY. The queue depth above drops when a message starts
     * transmitting, not when it arrives, so a host could not tell a file
     * part delivered from one in flight -- nor the last part from a
     * finished file. All six are absent from an older firmware's frame:
     * decoders then clear `xfer` (and the fields). */
    uint8_t  xfer;           /* decoded only: 1 = the fields below were sent */
    uint16_t bulk_acked;     /* bulk messages the peer acknowledged WHOLE;
                              * WRAPS at 2^16 -- hosts take differences */
    uint16_t bulk_dropped;   /* bulk messages given up on (stats.dropped's
                              * bulk share); wraps likewise */
    uint16_t tx_done, tx_len;/* the bulk message being sent: bytes the
                              * peer has acknowledged, its length;
                              * tx_len 0 = none in flight */
    uint16_t rx_done, rx_len;/* the bulk message being received: bytes
                              * held, its length (station_rx_progress:
                              * an upper bound until a burst's last
                              * fragment, 0 for stop-and-wait) */
    /* MESSAGE DELIVERY for the other two classes: the bulk pair's twins,
     * so a host can show each chat (interactive) or control message as
     * delivered or failed the way it shows file parts -- a FIFO of what
     * it submitted, retired one per counter step, each class sent in
     * queue order one message at a time. Absent from an older
     * firmware's frame, all four or none: decoders then clear `msgs`. */
    uint8_t  msgs;           /* decoded only: 1 = the four below were sent */
    uint16_t ctl_acked, ctl_dropped;     /* wrap at 2^16, like bulk_* */
    uint16_t inter_acked, inter_dropped;
} up_status_t;

/* Status byte 30 (`busy`): the channel as the board sees it. It was
 * reserved and always 0 -- the console read that as "idle" forever --
 * so a firmware that reports it sets UP_CHAN_VALID, and 0 means "not
 * reported", never "idle". */
#define UP_CHAN_CARRIER 0x01  /* carrier sense: something is on the air */
#define UP_CHAN_TX      0x02  /* our own transmitter is keyed */
#define UP_CHAN_RX      0x04  /* a frame is being received (a decoder is
                               * locked on a preamble, or walking a burst
                               * or broadcast) */
#define UP_CHAN_VALID   0x80  /* the byte is reported */

/* "no reading" -- must equal TEMP_Q8_NONE in src/temp.h */
#define UP_TEMP_NONE ((int16_t)-32768)

/* Wire size of the status payload. It GROWS as fields are appended, so
 * every buffer that must hold one is sized from this and never from a
 * literal: the temperature field turned a hardcoded `out[UP_HDR_LEN +
 * 40]` (today UP_FRAME_LEN(40)) in usb_modem.c into a buffer two bytes too small, up_encode
 * refused the frame, and the board simply stopped pushing status --
 * enumeration and commands all still worked, which is what made it
 * look like a firmware hang rather than an arithmetic slip. */
#define UP_STATUS_LEN 69

/* the status frame carried no rung_now (firmware older than this field) */
#define UP_RUNG_ABSENT ((int8_t)-128)

/* --- encoding ------------------------------------------------------- */

/* CRC-16/CCITT-FALSE of n bytes, continuing from crc (0xFFFF to start) */
uint16_t up_crc16(const uint8_t *p, int n, uint16_t crc);

/* Write one v2 frame into out (>= UP_FRAME_LEN(len)). Returns bytes
 * written, or -1 if it would not fit. */
int up_encode(uint8_t type, const void *payload, int len,
              uint8_t *out, int out_cap);

int up_encode_info(const up_info_t *info, uint8_t *out, int out_cap);
int up_encode_status(const up_status_t *st, uint8_t *out, int out_cap);
int up_encode_diag(int ev, int a, int b, int c, int d, uint32_t t_ms,
                   uint8_t *out, int out_cap);

/* UP_EVT_BEACON's payload: call and qth as C strings (padded with
 * spaces on the wire, trimmed again by the decoder) */
typedef struct {
    int rung;                /* 0xFF = unknown */
    int snr_q8;
    int mode;
    char call[UP_BEACON_CALL_LEN + 1];
    char qth[7];
} up_beacon_evt_t;
int up_encode_beacon_evt(const up_beacon_evt_t *e, uint8_t *out,
                         int out_cap);

/* --- decoding ------------------------------------------------------- */

/* Streaming parser: bytes arrive in whatever chunks the bus delivers,
 * frames come out whole. One instance per direction. */
typedef struct {
    uint8_t buf[UP_MAX_FRAME];
    int have;                /* bytes in buf */
    int want;                /* full frame length once the header is in */
    uint32_t resyncs;        /* bytes dropped hunting for a sync -- 0 on a
                              * healthy link; a rising count means the
                              * stream lost alignment */
    uint32_t crc_errors;     /* frames refused for their CRC (v2) -- 0 on
                              * a healthy link; each is a frame that a v1
                              * parser would have delivered corrupted */
    int framing;             /* UP_FRAMING_V2 (the default) or _V1 */
} up_parser_t;

/* framing UP_FRAMING_V2; set p->framing = UP_FRAMING_V1 for old firmware */
void up_parser_init(up_parser_t *p);

/* Feed n bytes; cb is called once per complete frame. Returns the
 * number of frames delivered. */
int up_parser_push(up_parser_t *p, const uint8_t *data, int n,
                   void (*cb)(void *ctx, uint8_t type,
                              const uint8_t *payload, int len),
                   void *ctx);

/* Fixed-layout payload readers; return 0 on success, -1 on a short or
 * malformed payload. */
int up_decode_info(const uint8_t *payload, int len, up_info_t *out);
int up_decode_status(const uint8_t *payload, int len, up_status_t *out);
int up_decode_beacon_evt(const uint8_t *payload, int len,
                         up_beacon_evt_t *out);

#endif /* OFDM_USB_PROTO_H */
