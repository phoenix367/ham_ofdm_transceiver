#define _POSIX_C_SOURCE 200809L /* nanosleep */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <libusb-1.0/libusb.h>

#include "usb_host.h"

#define VID 0x1209
#define PID 0x0001
#define EP_OUT 0x01
#define EP_IN 0x81
/* bInterfaceProtocol is the framing version ON THE WIRE (usb_desc.h):
 * a future incompatible framing is told apart here, before anything is
 * opened, rather than by parsing garbage from the first byte. */
/* 2 = frames carry a CRC-16 trailer (usb_proto.h); 1 = the firmware
 * before it. Both are spoken: usbh_framing() says which, and the caller
 * sets its parser and strips the trailer from what it sends to a v1 board,
 * so the tools keep working with boards not yet reflashed. */
#define IF_PROTOCOL_MIN 1
#define IF_PROTOCOL_MAX 2
#define IF_OK(p) ((p) >= IF_PROTOCOL_MIN && (p) <= IF_PROTOCOL_MAX)
#define USBH_WRITE_TIMEOUT_MS 5000

/* READING NEVER CANCELS A TRANSFER THAT MAY HOLD DATA.
 *
 * The first reader was one synchronous 512-byte transfer with the
 * caller's timeout (50 ms in the console). The board's main loop stops
 * servicing USB for up to 2.3 s inside a decode, so a long frame (a
 * 3.3 kB message) regularly stalls mid-way, the read times out holding
 * the packets that did arrive, and libusb cancels it. Cancelling a
 * partially filled IN transfer is where the host controller can report
 * a length of 0 for data it had already taken -- measured on the stand
 * (xHCI, the boards behind a USB 2.0 hub): a received file part was
 * missing exactly 128 bytes, two whole 64-byte packets at frame offset
 * 64, and since the framing has no checksum the parser filled the hole
 * with the next frames' bytes and delivered the part corrupted
 * ("corrupt compressed stream", 43 resyncs). usb_soak reproduces it.
 *
 * So the IN endpoint now keeps RX_XFERS transfers of ONE packet each
 * permanently queued, with no timeout of their own: every packet
 * completes a transfer (nothing waits half-filled for a short packet),
 * the completion callback appends it to a ring, and the caller's
 * timeout only bounds how long usbh_read waits for EVENTS. Transfers are
 * cancelled only at close. OFDM_USB_SYNC_READ=1 restores the old reader
 * (for an A/B, never for use). */
#define RX_XFERS 16
#define RX_RING (1 << 17)

struct usbh {
    libusb_context *ctx;
    libusb_device_handle *dev;
    char serial[64];
    int stale;
    int framing;                        /* bInterfaceProtocol: 1 or 2 */
    int sync_read;                      /* OFDM_USB_SYNC_READ: the old path */
    int mps;                            /* EP_IN max packet size */
    struct libusb_transfer *rx[RX_XFERS];
    unsigned char rxbuf[RX_XFERS][512];
    int in_flight;
    int rx_dead;                        /* a transfer failed: device gone */
    unsigned char ring[RX_RING];
    int r_head, r_len;
    long overflow;                      /* bytes the ring could not take */
};

static void LIBUSB_CALL rx_done(struct libusb_transfer *t)
{
    usbh_t *u = t->user_data;
    int i;
    u->in_flight--;
    if (t->status == LIBUSB_TRANSFER_CANCELLED)
        return;                         /* closing */
    for (i = 0; i < t->actual_length; i++) {
        if (u->r_len == RX_RING) {
            u->overflow++;              /* caller not reading: count it */
            continue;
        }
        u->ring[(u->r_head + u->r_len) % RX_RING] = t->buffer[i];
        u->r_len++;
    }
    if (t->status != LIBUSB_TRANSFER_COMPLETED
        || libusb_submit_transfer(t) != 0) {
        u->rx_dead = 1;                 /* unplugged, or the endpoint broke */
        return;
    }
    u->in_flight++;
}

static int rx_start(usbh_t *u)
{
    int i;
    u->mps = libusb_get_max_packet_size(libusb_get_device(u->dev), EP_IN);
    if (u->mps <= 0 || u->mps > 512)
        u->mps = 64;
    for (i = 0; i < RX_XFERS; i++) {
        u->rx[i] = libusb_alloc_transfer(0);
        if (!u->rx[i])
            return -1;
        libusb_fill_bulk_transfer(u->rx[i], u->dev, EP_IN, u->rxbuf[i],
                                  u->mps, rx_done, u, 0 /* no timeout */);
        if (libusb_submit_transfer(u->rx[i]) != 0)
            return -1;
        u->in_flight++;
    }
    return 0;
}

/* interface 0 alt 0's bInterfaceProtocol, or -1 if the configuration
 * cannot be read (the test PID is shared with other prototypes, and a
 * stranger's descriptor may be anything) */
static int if_protocol(libusb_device *dev)
{
    struct libusb_config_descriptor *c;
    int v = -1;
    if (libusb_get_active_config_descriptor(dev, &c) != 0
        && libusb_get_config_descriptor(dev, 0, &c) != 0)
        return -1;
    if (c->bNumInterfaces >= 1 && c->interface[0].num_altsetting >= 1)
        v = c->interface[0].altsetting[0].bInterfaceProtocol;
    libusb_free_config_descriptor(c);
    return v;
}

static int get_serial(libusb_device_handle *h, char *out, int cap)
{
    struct libusb_device_descriptor d;
    int tries;
    if (libusb_get_device_descriptor(libusb_get_device(h), &d) != 0
        || d.iSerialNumber == 0)
        return -1;
    /* The string read is a control transfer (langid fetch + the
     * descriptor) and transiently fails when the device is mid-traffic
     * or freshly enumerated -- measured as an intermittent
     * "<unreadable>" in --list while the peer console was streaming.
     * The serial is factory-constant, so a retry costs nothing and
     * cannot return a stale answer.
     *
     * The BUDGET is not arbitrary: the board stops servicing USB for as
     * long as its worst blocking decode, 2283 ms measured on the part,
     * so 4 x 50 ms of retrying could not outlast one. 10 x 300 ms can.
     * (The Python host had no retry at all and raised ValueError("no
     * langid") on 3 opens in 12 -- an error that reads like a
     * permission problem and is not.) */
    for (tries = 0; tries < 10; tries++) {
        if (libusb_get_string_descriptor_ascii(h, d.iSerialNumber,
                                               (unsigned char *)out,
                                               cap) > 0)
            return 0;
        {
            struct timespec ts = { 0, 300 * 1000 * 1000 };
            nanosleep(&ts, 0);
        }
    }
    return -1;
}

int usbh_list(void)
{
    libusb_context *ctx;
    libusb_device **list;
    ssize_t n, i;
    int count = 0;

    if (libusb_init(&ctx) != 0) {
        fprintf(stderr, "libusb init failed\n");
        return 0;
    }
    n = libusb_get_device_list(ctx, &list);
    for (i = 0; i < n; i++) {
        struct libusb_device_descriptor d;
        libusb_device_handle *h;
        char ser[64] = "<unreadable>";
        if (libusb_get_device_descriptor(list[i], &d) != 0
            || d.idVendor != VID || d.idProduct != PID
            || !IF_OK(if_protocol(list[i])))
            continue;
        if (libusb_open(list[i], &h) == 0) {
            get_serial(h, ser, sizeof(ser));
            libusb_close(h);
        } else {
            snprintf(ser, sizeof(ser), "<open failed -- udev rule?>");
        }
        printf("  bus %03d dev %03d  serial %s  framing v%d%s\n",
               libusb_get_bus_number(list[i]),
               libusb_get_device_address(list[i]), ser,
               if_protocol(list[i]),
               if_protocol(list[i]) < 2 ? " (no CRC: reflash)" : "");
        count++;
    }
    libusb_free_device_list(list, 1);
    libusb_exit(ctx);
    if (!count)
        printf("no OFDM modem on the bus (%04x:%04x) -- cable? udev "
               "rule (host/99-ofdm-modem.rules)?\n", VID, PID);
    else
        printf("%d modem(s). Select one with --usb <serial>.\n", count);
    return count;
}

usbh_t *usbh_open(const char *serial)
{
    usbh_t *u = calloc(1, sizeof(*u));
    libusb_device **list;
    libusb_device_handle *found = 0;
    ssize_t n, i;
    int matches = 0;

    if (!u || libusb_init(&u->ctx) != 0) {
        fprintf(stderr, "libusb init failed\n");
        free(u);
        return 0;
    }
    n = libusb_get_device_list(u->ctx, &list);
    for (i = 0; i < n; i++) {
        struct libusb_device_descriptor d;
        libusb_device_handle *h;
        char ser[64] = "";
        if (libusb_get_device_descriptor(list[i], &d) != 0
            || d.idVendor != VID || d.idProduct != PID)
            continue;
        if (!IF_OK(if_protocol(list[i]))) {
            fprintf(stderr, "skipping a 1209:0001 device whose interface "
                            "protocol is %d, not %d..%d (not this modem, "
                            "or an incompatible framing)\n",
                    if_protocol(list[i]), IF_PROTOCOL_MIN, IF_PROTOCOL_MAX);
            continue;
        }
        if (libusb_open(list[i], &h) != 0)
            continue;
        get_serial(h, ser, sizeof(ser));
        if (serial && strcmp(ser, serial) != 0) {
            libusb_close(h);
            continue;
        }
        matches++;
        if (!found) {
            found = h;
            u->framing = if_protocol(list[i]);
            snprintf(u->serial, sizeof(u->serial), "%s", ser);
        } else {
            libusb_close(h);
        }
    }
    libusb_free_device_list(list, 1);
    if (!found || (matches > 1 && !serial)) {
        fprintf(stderr, matches > 1
                ? "several modems attached -- pass --usb <serial> "
                  "(see --list)\n"
                : serial ? "no modem with serial %s\n"
                         : "no OFDM modem on the bus\n",
                serial);
        if (found)
            libusb_close(found);
        libusb_exit(u->ctx);
        free(u);
        return 0;
    }
    u->dev = found;
    if (libusb_claim_interface(u->dev, 0) != 0) {
        fprintf(stderr, "cannot claim the modem interface (udev rule? "
                        "another console attached?)\n");
        libusb_close(u->dev);
        libusb_exit(u->ctx);
        free(u);
        return 0;
    }
    libusb_clear_halt(u->dev, EP_OUT);   /* OUT only; see usb_host.h */
    u->sync_read = getenv("OFDM_USB_SYNC_READ") != 0;
    {   /* drain: consume whatever the device armed for a dead session */
        unsigned char junk[512];
        int got, quiet = 0;
        while (quiet < 3) {              /* 3 x 50 ms of silence */
            if (libusb_bulk_transfer(u->dev, EP_IN, junk, sizeof(junk),
                                     &got, 50) == 0 && got > 0) {
                u->stale += got;
                quiet = 0;
            } else {
                quiet++;
            }
            if (u->stale > 65536)
                break;
        }
    }
    if (!u->sync_read && rx_start(u) != 0) {
        fprintf(stderr, "cannot queue the modem's read transfers\n");
        usbh_close(u);
        return 0;
    }
    return u;
}

int usbh_read(usbh_t *u, void *buf, int cap, int timeout_ms)
{
    unsigned char *out = buf;
    int n, i;
    if (u->sync_read) {                 /* the old reader, for an A/B */
        int got = 0;
        int rc = libusb_bulk_transfer(u->dev, EP_IN, buf, cap, &got,
                                      timeout_ms < 1 ? 1
                                                     : (unsigned)timeout_ms);
        if (rc == 0 || rc == LIBUSB_ERROR_TIMEOUT
            || rc == LIBUSB_ERROR_INTERRUPTED)
            return got;
        return -1;
    }
    if (!u->r_len && !u->rx_dead) {
        /* wait for packets; a signal (the full-screen console's resize
         * handler) or an OUT completion may end the wait early, which
         * the caller sees as a quiet read */
        struct timeval tv;
        if (timeout_ms < 1)
            timeout_ms = 1;
        tv.tv_sec = timeout_ms / 1000;
        tv.tv_usec = (timeout_ms % 1000) * 1000;
        libusb_handle_events_timeout_completed(u->ctx, &tv, 0);
    }
    if (!u->r_len)
        return u->rx_dead ? -1 : 0;
    n = u->r_len < cap ? u->r_len : cap;
    for (i = 0; i < n; i++)
        out[i] = u->ring[(u->r_head + i) % RX_RING];
    u->r_head = (u->r_head + n) % RX_RING;
    u->r_len -= n;
    return n;
}

long usbh_overflow(usbh_t *u) { return u->overflow; }
int usbh_framing(usbh_t *u) { return u->framing; }

/* The device stops servicing USB for as long as its worst blocking
 * receive burst -- 2283 ms measured on the part (the end-of-frame commit
 * that sizes the capture FIFO) -- so a healthy board mid-decode can miss
 * a write deadline shorter than that. The old 2000 ms sat just under the
 * measurement. 5 s clears it, and a timeout that moved NO bytes is
 * retried once; a PARTIAL one never is, because repeating the head of a
 * frame would desync the device's parser. */
int usbh_write(usbh_t *u, const void *buf, int n)
{
    int attempt;
    for (attempt = 0; attempt < 2; attempt++) {
        int done = 0;
        int rc = libusb_bulk_transfer(u->dev, EP_OUT, (unsigned char *)buf,
                                      n, &done, USBH_WRITE_TIMEOUT_MS);
        if (rc == 0 && done == n)
            return n;
        if ((rc != LIBUSB_ERROR_TIMEOUT && rc != LIBUSB_ERROR_INTERRUPTED)
            || done != 0)
            break;
    }
    return -1;
}

const char *usbh_serial(usbh_t *u) { return u->serial; }
int usbh_stale(usbh_t *u) { return u->stale; }

void usbh_close(usbh_t *u)
{
    int i, spins;
    if (!u)
        return;
    for (i = 0; i < RX_XFERS; i++)
        if (u->rx[i])
            libusb_cancel_transfer(u->rx[i]);
    for (spins = 0; u->in_flight > 0 && spins < 100; spins++) {
        struct timeval tv = { 0, 10000 };
        libusb_handle_events_timeout_completed(u->ctx, &tv, 0);
    }
    for (i = 0; i < RX_XFERS && u->in_flight == 0; i++)
        if (u->rx[i])
            libusb_free_transfer(u->rx[i]);  /* after the cancels landed;
                                              * a stuck one is leaked, not
                                              * freed under the kernel */
    libusb_release_interface(u->dev, 0);
    libusb_close(u->dev);
    libusb_exit(u->ctx);
    free(u);
}
