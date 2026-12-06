/* The modem as a USB device: binds the host protocol (usb_proto.h) to a
 * station (station.h).
 *
 * Transport-agnostic on purpose. It never touches a USB register: bytes
 * arrive through usb_modem_rx() and leave through usb_modem_poll(),
 * so the same object runs on the OTG peripheral, on a TinyUSB callback,
 * or on a pipe -- which is how it is tested (bench/usb_modem_emu.c)
 * without a bus in the room. The USB peripheral driver's whole job is to
 * move bytes between two bulk endpoints and these two calls. */
#ifndef OFDM_USB_MODEM_H
#define OFDM_USB_MODEM_H

#include <stdint.h>

#include "chanimp.h"
#include "ident.h"
#include "station.h"
#include "usb_proto.h"

#ifndef UM_TXQ
#define UM_TXQ 4096          /* device -> host staging */
#endif

typedef struct {
    station_t *st;
    up_parser_t parser;
    uint8_t txq[UM_TXQ];
    int txq_head, txq_len;   /* ring */
    uint32_t dropped;        /* frames LOST: staging ring was full */
    uint32_t diag_suppressed;/* diag events not sent because the stream
                              * is off, or shed under backpressure --
                              * NOT a loss. Kept separate because a
                              * single 'dropped' counter that mixed the
                              * two read as data loss during a wedge
                              * diagnosis when nothing had been lost. */
    up_info_t info;
    int delivered_seen;      /* how much of the delivered log we have sent */
    double now;              /* protocol time, set by the caller */
    int diag_on;             /* UP_CFG_DIAG_STREAM, default 0 */
    /* UP_CMD_BCAST lands here; the firmware owns the broadcast engine
     * (it is not station traffic -- nothing is acknowledged). NULL =
     * command ignored. */
    void (*bcast_cb)(void *ctx, int ptype, int rung, const uint8_t *data,
                     int len);
    void *bcast_ctx;
    /* commands received from the host. Non-zero means a host PROGRAM has
     * attached, which is more than the cable being plugged in: the
     * console announces itself with UP_CMD_INFO. Clear it on unmount. */
    uint32_t host_cmds;
    /* UP_CMD_DISCONNECT frames received: the host said goodbye. The
     * firmware compares it against what it last saw and takes the
     * indication down without waiting for the ping timeout. */
    uint32_t host_disconnects;
    /* free bytes in the firmware's broadcast source buffer, published
     * by the owner of that buffer; reported in the status frame so a
     * host can pace a chunked broadcastfile against it */
    uint16_t bcast_free;
    /* the channel as the owner of the radio sees it (UP_CHAN_* bits,
     * status byte 30); 0 = not reported (host builds, demoapp) */
    uint8_t  chan_state;
    int16_t  temp_q8;       /* die temperature the board last read, Q8;
                             * UP_TEMP_NONE on anything without the
                             * sensor (host builds, demoapp) */
    /* the transmit-output impairment (channel debug mode), owned by
     * whoever owns the DAC path; NULL = the UP_CFG_CHAN_* keys are
     * ignored (the emulator, a host build) */
    chanimp_t *chan;
    /* PTT timing (ptt.h), owned by the firmware's transmit path; NULL =
     * the UP_CFG_PTT_* keys are ignored (the emulator, a host build) */
    struct ptt *ptt;
    /* receive input select (UP_CFG_RX_INPUT), owned by the firmware's
     * converter tick, which applies it between two conversions: 0 =
     * the default input, 1 = the alternate. NULL = the key is ignored
     * (the emulator, a host build) */
    volatile int *rx_input;
    /* radio mic output level (UP_CFG_MIC_BOOST), owned by the firmware's
     * main loop, which drives the attenuator pin when it changes: 0 =
     * mic level, 1 = line level. NULL = the key is ignored (the
     * emulator, a host build) */
    volatile int *mic_boost;
    /* radio mic output gain (UP_CFG_MIC_GAIN), whole dB clamped to
     * -40..0, applied by the firmware to DAC channel 2 only. NULL = the
     * key is ignored (the emulator, a host build) */
    volatile int *mic_gain;
    /* test sweep request (UP_CFG_CHIRP), ms, consumed by the firmware's
     * main loop when its transmitter is idle. NULL = the key is ignored
     * (the emulator, a host build) */
    volatile int *chirp_req;
    /* receive audio tap (UP_CFG_AUDIO_TAP): 0 = off, else the
     * decimation factor, clamped to 0..48; the firmware streams what its
     * receivers consume as EVT_AUDIO. NULL = the key is ignored (the
     * emulator, a host build) */
    volatile int *audio_tap;
    /* receive gate (UP_CFG_RX_GATE), 0/1, read by the firmware's receive
     * loop. NULL = the key is ignored (the emulator, a host build) */
    volatile int *rx_gate;
    /* broadcast PTT hold (UP_CFG_BC_HOLD), 0/1. NULL = ignored */
    volatile int *bc_hold;
    /* the test chirp's sweep range, Hz (UP_CFG_CHIRP_LO/HI). NULL =
     * ignored */
    volatile int *chirp_lo, *chirp_hi;
    /* CALLSIGN BEACON: the identity and its timer live here, so the
     * emulator answers SET and the query like the board; the firmware
     * reads them for its transmit gate. UP_BEACON_SEND lands in
     * beacon_cb (the firmware keys it); NULL = refused with a log line. */
    ident_t ident;
    void (*beacon_cb)(void *ctx, int rung);
    void *beacon_ctx;
} usb_modem_t;

void usb_modem_init(usb_modem_t *m, station_t *st, const uint8_t uid[12],
                    uint16_t fw_ver, uint32_t caps);

/* bytes from the OUT endpoint */
void usb_modem_rx(usb_modem_t *m, const uint8_t *data, int n);

/* Drain up to cap bytes for the IN endpoint; returns the count. Call
 * usb_modem_tick() first so pending events are staged. */
int usb_modem_poll(usb_modem_t *m, uint8_t *out, int cap);

/* Stage whatever the station has produced since the last call: delivered
 * messages, and a status frame if `status` is nonzero. */
void usb_modem_tick(usb_modem_t *m, double now, int status);

/* Emit one frame to the host (queued behind whatever is pending).
 * For firmware-level events that are not the station's business --
 * broadcast reception, for instance. */
void usb_modem_emit(usb_modem_t *m, uint8_t type, const void *payload,
                    int len);

/* A callsign beacon was decoded: stage UP_EVT_BEACON (room-checked like
 * every other event; a full ring counts it in `dropped`). */
void usb_modem_beacon_heard(usb_modem_t *m, int rung, int snr_q8, int mode,
                            const char *call, const char *qth);

/* Station diagnostic callback -- register with station_set_diag so the
 * event stream reaches the host. */
void usb_modem_diag(void *ctx, int ev, int a, int b, int c, int d,
                    double t);

#endif /* OFDM_USB_MODEM_H */
