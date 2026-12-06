/* Flash-resident USB modem WITH A RADIO: the station behind the USB
 * endpoints transmits and receives through the board's own converters.
 *
 * The USB bring-up image (usb_flash_main.c, removed 2026-12-01) bound a
 * stub PHY -- everything above the PHY was real but nothing reached the
 * air. analog_link.c proved the opposite half:
 * frames cross a wire between two boards' converters, but with no link
 * layer and no host. This image is the two of them in one, which makes a
 * board a complete station a host can drive over USB and a peer can hear
 * over a wire.
 *
 *   DAC1_OUT1 (PA4) --- wire ---> ADC1_INP3 (PA6) on the peer, and back
 *   TIM6 at 12 kHz drives both directions; a common ground is required.
 *   The board BOOTS on the radio instead (DEF_RX_INPUT: ADC1_INP16, PA0,
 *   a radio's audio through an RC front end; a 400-ms PTT lead; mic_gain
 *   -6): the wire is for debugging, `config rx_input 0` (wire.conf).
 *   DAC1_OUT2 (PA5) carries the SAME samples to a radio's microphone
 *   through an AIOC-style network, whose attenuator leg ends on PA3
 *   (open-drain, LOW = mic level by default; `config mic_boost 1`
 *   releases it for line level) and `config mic_gain <dB>` scales
 *   channel 2 alone, digitally (0 .. -40 dB). `config chirp <ms>` keys
 *   one 280-2700 Hz test sweep through the same path (channel tests).
 *
 * ## Why the transmitter never renders a frame
 *
 * station_phy_t::build is frame-at-once: it is handed a buffer and
 * returns the sample count. demoapp does exactly that with a 600000-
 * sample (1.2 MB) buffer. An EXTREME frame is ~38 s = ~456000 samples =
 * 912 kB, so that shape is impossible here.
 *
 * It is also unnecessary. The station never reads or writes those
 * samples -- it only passes the buffer through to build() and hands the
 * returned COUNT to the caller (checked: `out`/`out_cap` appear nowhere
 * else in station_poll_tx). So build() here opens a STREAMING generator
 * and returns the total it reports, without writing a sample; the main
 * loop then pulls from that generator into a small FIFO as the ISR
 * drains it. Bit-identical to the frame-at-once path -- a 1-block burst
 * with no resync is the same waveform as a frame, which both test suites
 * assert.
 *
 * ## Half duplex is not a simplification here, it is the contract
 *
 * The streaming transmitter's generator state lives in the shared arena
 * ACROSS txs_pull calls, while the receiver's scratch is call-scoped.
 * That is only safe because a station never does both at once
 * (arena.h). So this image must never call rxs_push while a
 * transmission is in flight -- and does not: the ISR feeds the capture
 * FIFO only when not transmitting, the FIFO is dropped when a
 * transmission starts, and txs_faulted() is checked as a backstop that
 * would catch the violation rather than let it corrupt a waveform.
 *
 * ## The ADC does not block the ISR
 *
 * analog_link.c started a conversion and waited for it inside the tick
 * (19.2 us of an 83.3 us period, 23%). That was fine when the decoder
 * ran afterwards, and is not fine when the decoder has to keep up in
 * real time. Here the ISR reads the conversion STARTED BY THE PREVIOUS
 * TICK and immediately starts the next, so it never waits: the sample
 * is one tick (83 us) old, a constant delay the receiver cannot tell
 * from cable length.
 */

#include <stdint.h>
#include <string.h>

#include "tusb.h"
#include "usb_proto.h"
#include "usb_desc.h"
#include "usb_modem.h"
#include "station.h"
#include "link.h"
#include "tx.h"
#include "rx_stream.h"
#include "dcblock.h"
#include "csense.h"
#include "chanimp.h"
#include "broadcast.h"
#include "packets.h"
#include "led.h"
#include "ptt.h"
#include "temp.h"
#include "audtap.h"

void ofdm_usb_bsp_init(int rhport);
int  ofdm_usb_bsp_supply_ready(void);

/* --- beacon at 0x24000000 ------------------------------------------- */
#define BEACON_MAGIC 0x0AD10BEEu
typedef struct {
    uint32_t magic, stage, mounted, ms, rx_bytes, tx_bytes, isr_count;
    uint32_t tx_frames, rx_decodes, cap_overruns, tx_underruns, tx_faults;
    uint32_t adc_ready, rxs_ready;
    int32_t  last_rung, last_snr_q8;
    uint32_t loops, rx_samples, push_ms_max;
    uint32_t rx_active_mask, my_req, follow_changes;
    uint32_t burst_starts, burst_blocks, burst_misses;
    uint32_t burst_refused, ring_miss;
    uint32_t tx_short, tx_last_pulled, tx_last_total;
    int32_t  last_miss_type, last_miss_bits;
    /* forensics of the FIRST failed continued block since boot:
     * the leading 44 decoded bits (20-bit LC word + 3 subheader
     * bytes -- all predictable), packed MSB-first into two words,
     * the SNR the demod saw, and the walk geometry. The host
     * harness decodes 8/8 under every modeled impairment, so
     * whatever kills block 1 exists only on the boards -- make
     * the boards say what they decoded. */
    uint32_t miss_lead_hi, miss_lead_lo;  /* bits 0..31, 32..43 */
    int32_t  miss_snr_q8, miss_start;
    uint32_t walk_base_lo, walk_step;     /* block-0 end, length */
    uint32_t miss_cs;                     /* cs_mean at first miss */
    /* the last four key-ups: when, and what carrier sense saw.
     * B transmitted over A's live stream while poll_tx is gated
     * on the busy verdict -- so either CS answered idle against
     * 2e8 of mean-square signal, or the key-up came at a moment
     * the air was genuinely quiet. This is the recorder that
     * stops that being a mystery a second time. */
    uint32_t keyups;
    uint32_t keyup_ms[4], keyup_cs[4], keyup_floor[4];
    /* broadcast (non-ARQ) forensics. The first two-board run keyed a
     * correct group -- the host twin decodes the SAME waveform, see
     * `make bcrepro` -- and the receiving board reported nothing at
     * all: no frame, no failed block, no false lock. That is three
     * different failures (never transmitted / never heard / heard and
     * refused) with one symptom, so each gets a counter. */
    uint32_t bc_tx_groups, bc_tx_ms;      /* groups keyed, last key-up */
    uint32_t bc_rx_frames, bc_rx_lost;    /* cumulative, never reset */
    uint32_t ev_n, ev_neg;                /* rxs events: total, failures */
    uint32_t ev_last;                     /* mode<<24 | type&0xff<<16 | typ */
    uint32_t ev_last_ms, ev_cap_ovr;      /* when, and drops by then */
    /* the loudest thing this receiver heard while not transmitting.
     * A quiet wire reads ~2e4 of mean square and a peer's carrier
     * ~2e8, so this alone separates "the peer never keyed" from
     * "the peer keyed and we could not decode it". */
    uint32_t cs_peak, cs_peak_ms;
    /* the last 8 receiver events, oldest first once ev_n > 8: when,
     * what, and where. One counter per event class is not enough to
     * tell "never locked" from "locked and refused eight times" --
     * and that distinction is the whole diagnosis. */
    uint32_t ev_ring[8][3];   /* ms | mode<<28|(type&0xf)<<24|typ<<16|cap_ovr16 | start_abs */
    uint32_t led;             /* 0 dark, 1 host, 2 receiving, 3 transmitting */
    uint32_t host_disconnects;/* CMD_DISCONNECT frames honoured */
    uint32_t chan_samples;    /* channel debug mode: samples impaired */
    uint32_t chan_sat;        /* ... and output clamps */
    uint32_t chan_snr;        /* the setting (999 = off), for the record */
    /* PTT on PB14 (ptt.h). ptt_keyups must equal tx_frames: every
     * transmission keys the radio, and a path that set g_tx_on without
     * keying would put a frame into a radio that is not transmitting.
     * ptt_cuts counts the stall watchdog: the DAC starved for 1 s while
     * keyed and PTT was dropped mid-frame. */
    uint32_t ptt_keyups, ptt_cuts;
    uint32_t ptt_lead_ms, ptt_tail_ms;   /* the settings, for the record */
    uint32_t ptt_last_ticks;  /* the last transmission's keyed time, in
                               * 12 kHz ticks: lead + frame + tail +
                               * drain latency (compare tx_last_total) */
    /* receive input as APPLIED by the tick (not merely requested):
     * RX_INPUT_TAG | 0 = PA6, | 1 = PA0. Tagged because the beacon is
     * read by length, so an older image shows whatever follows its
     * struct here -- the tag tells "not reported" from a real 0. */
    uint32_t rx_input;
    /* the receivers' COLOURED-NOISE MODE (rx_stream.c): RX_COLOUR_TAG |
     * bit i = instance i (NORMAL, ROBUST, EXTREME) engaged | the
     * EXTREME instance's |tilt| in 1/16 octave << 8 (engages above 16 =
     * 1 octave; an open-squelch FM radio reads ~70) | carrier sense:
     * bit 3 = the input is an open-squelch FM radio (csense.h noise
     * squelch deciding), bit 4 = quieted (a carrier) right now. Tagged
     * like rx_input. */
    uint32_t rx_colour;
    /* the RECEIVE GATE (`config rx_gate`, rx_stream.c): RX_GATE_TAG |
     * bit 0 enabled | bits 1-2 what carrier sense judges by (0 = it
     * cannot judge this input, gate open; 1 = FM quieting; 2 = energy
     * over a quiet floor) | bit 3 carrier flag on the newest sample.
     * rx_gated: RX_GATED_TAG | tone commits refused, all receivers,
     * saturating at 2^24-1. Tagged like rx_input. */
    uint32_t rx_gate;
    uint32_t rx_gated;
    /* the RECEIVE STATE (rx_state_tick): RX_STATE_TAG | bit 0 RECEIVING
     * (a host is attached; else IDLE: receivers muted, transmitter
     * held) | IDLE -> RECEIVING transitions mod 256 << 1 | RECEIVING ->
     * IDLE resets mod 128 << 9. rx_dropped: RX_DROPPED_TAG | messages
     * those resets dropped (saturating). Tagged like rx_input. */
    uint32_t rx_state;
    uint32_t rx_dropped;
    /* BROADCAST PTT HOLD (`config bc_hold`): BC_HELD_TAG | groups keyed
     * INSIDE a held transmission, i.e. without a key-up of their own
     * (mod 65536). tx_frames counts them, ptt_keyups does not: the two
     * reconcile as keyups + held. Tagged like rx_input. */
    uint32_t bc_held;
} beacon_t;
#define RX_INPUT_TAG 0x52580000u               /* 'RX' */
#define RX_COLOUR_TAG 0x434C0000u              /* 'CL' */
#define RX_GATE_TAG 0x47540000u                /* 'GT' */
#define RX_GATED_TAG 0x47000000u               /* 'G' */
#define RX_STATE_TAG 0x52530000u               /* 'RS' */
#define RX_DROPPED_TAG 0x52440000u             /* 'RD' */
#define BC_HELD_TAG 0x42480000u                /* 'BH' */
volatile beacon_t g_beacon __attribute__((section(".results"), used));
enum { ST_ENTER = 1, ST_SUPPLY, ST_ANALOG, ST_RXS, ST_TUSB, ST_LOOP,
       ST_MOUNTED };

/* --- core ----------------------------------------------------------- */
#define SYST_CSR  (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR  (*(volatile uint32_t *)0xE000E014u)
#define SYST_CVR  (*(volatile uint32_t *)0xE000E018u)
#define NVIC_ISER ((volatile uint32_t *)0xE000E100u)
#define NVIC_IPR  ((volatile uint8_t  *)0xE000E400u)
#define IRQ_OTG_FS 101
#define IRQ_TIM6_DAC 54

static volatile uint32_t g_ms;
static uint32_t g_temp_next_ms;   /* next die-temperature reading */
static dcblock_t g_dcb;
static csense_t g_cs;

void SysTick_Handler(void) { g_ms++; }

void OTG_FS_Handler(void)
{
    g_beacon.isr_count++;
    tud_int_handler(0);
}

static double now_s(void) { return (double)g_ms * 0.001; }

/* Push the beacon out to memory.
 *
 * With the D-cache enabled the debugger does NOT see dirty lines -- it
 * reads through the AHB-AP, not the cache -- so every counter here would
 * read stale or zero over JTAG. Two 32-byte lines, called once per
 * millisecond, which is far cheaper than the confusion of debugging a
 * beacon that lies. */
#define SCB_DCCMVAC (*(volatile uint32_t *)0xE000EF68u)
static void beacon_flush(void)
{
    uint32_t a = (uint32_t)(uintptr_t)&g_beacon & ~31u;
    uint32_t end = (uint32_t)(uintptr_t)&g_beacon + sizeof(g_beacon);
    __asm__ volatile("dsb");
    for (; a < end; a += 32u)
        SCB_DCCMVAC = a;
    __asm__ volatile("dsb");
}

/* --- peripherals (register set as in bench/analog_link.c) ------------ */
#define RCC_BASE      0x58024400u
#define RCC_D3CCIPR   (*(volatile uint32_t *)(RCC_BASE + 0x58u))
#define RCC_AHB1ENR   (*(volatile uint32_t *)(RCC_BASE + 0xD8u))
#define RCC_AHB4ENR   (*(volatile uint32_t *)(RCC_BASE + 0xE0u))
#define RCC_APB1LENR  (*(volatile uint32_t *)(RCC_BASE + 0xE8u))

#define TIM6_BASE     0x40001000u
#define TIM6_CR1      (*(volatile uint32_t *)(TIM6_BASE + 0x00u))
#define TIM6_DIER     (*(volatile uint32_t *)(TIM6_BASE + 0x0Cu))
#define TIM6_SR       (*(volatile uint32_t *)(TIM6_BASE + 0x10u))
#define TIM6_EGR      (*(volatile uint32_t *)(TIM6_BASE + 0x14u))
#define TIM6_PSC      (*(volatile uint32_t *)(TIM6_BASE + 0x28u))
#define TIM6_ARR      (*(volatile uint32_t *)(TIM6_BASE + 0x2Cu))

#define DAC1_BASE     0x40007400u
#define DAC_CR        (*(volatile uint32_t *)(DAC1_BASE + 0x00u))
#define DAC_DHR12RD   (*(volatile uint32_t *)(DAC1_BASE + 0x20u))
#define DAC_MCR       (*(volatile uint32_t *)(DAC1_BASE + 0x3Cu))
/* Both channels get every sample, in ONE write (DHR12RD: channel 1 in
 * 11:0, channel 2 in 27:16): channel 1 (PA4) is the board-to-board
 * wire, channel 2 (PA5) a radio's microphone network. Two outputs
 * rather than one shared pin so the wire never carries the network's
 * load, and so the radio's level can differ later without touching
 * the wire. PA5 is MEASURED free on both boards (follows the internal
 * pull both ways, 2026-11-17), like PA0. */
#define DAC_OUT(v)    (DAC_DHR12RD = (uint32_t)(v) * 0x00010001u)

/* The mic network's attenuator leg (AIOC rev 1.2: R17 100R || C12 100n
 * from the network's node to its DAC_ATTEN end) is wired to PA3,
 * MEASURED free on both boards. Open-drain LOW pulls the node to
 * ~94 ohm and the output to mic level, which is the AIOC's own default
 * (TXBOOST 0) for these radios; released (open-drain high = Hi-Z) the
 * output is line level, 22 dB hotter, which overdrives a Baofeng. */
#define MIC_PORT_BASE 0x58020000u                /* GPIOA */
#define MIC_REG(off)  (*(volatile uint32_t *)(MIC_PORT_BASE + (off)))
#define MIC_ATTEN_PIN 3                          /* PA3 */

/* drive the attenuator pin: boost 0 = LOW (mic level), 1 = released */
static void mic_atten_apply(int boost)
{
    MIC_REG(0x18u) = boost ? (1u << MIC_ATTEN_PIN)            /* BSRR */
                           : (1u << (MIC_ATTEN_PIN + 16));
}

/* Open-drain output, LOW before the pin becomes an output so it never
 * glitches to line level. GPIOA's clock must already be on. */
static void mic_atten_init(void)
{
    mic_atten_apply(0);
    MIC_REG(0x04u) |= 1u << MIC_ATTEN_PIN;                     /* OTYPER: OD */
    MIC_REG(0x0Cu) &= ~(3u << (2 * MIC_ATTEN_PIN));            /* PUPDR: none */
    MIC_REG(0x00u) = (MIC_REG(0x00u) & ~(3u << (2 * MIC_ATTEN_PIN)))
                   | (1u << (2 * MIC_ATTEN_PIN));             /* MODER: out */
}

#define ADC1_BASE     0x40022000u
#define ADC_ISR_R     (*(volatile uint32_t *)(ADC1_BASE + 0x00u))
#define ADC_CR        (*(volatile uint32_t *)(ADC1_BASE + 0x08u))
#define ADC_CFGR      (*(volatile uint32_t *)(ADC1_BASE + 0x0Cu))
#define ADC_SMPR1     (*(volatile uint32_t *)(ADC1_BASE + 0x14u))
#define ADC_SMPR2     (*(volatile uint32_t *)(ADC1_BASE + 0x18u))
#define ADC_PCSEL     (*(volatile uint32_t *)(ADC1_BASE + 0x1Cu))
#define ADC_SQR1      (*(volatile uint32_t *)(ADC1_BASE + 0x30u))
#define ADC_DR        (*(volatile uint32_t *)(ADC1_BASE + 0x40u))
#define ADC_CCR       (*(volatile uint32_t *)(ADC1_BASE + 0x308u))
#define ADC_CHANNEL   3                      /* ADC12_INP3 = PA6 */
/* The alternate receive input, `config rx_input 1`: a radio's audio
 * through an RC front end while PA6 stays on the board-to-board wire.
 * PA0 = ADC1_INP16 (DS12110 pin table, LQFP100 pin 22; a "fast" direct
 * channel). Chosen because it is MEASURED free on these boards: the LED
 * hunt (bench/led_test.c) found it following the internal pull both
 * ways, so nothing on the PCB drives or loads it, and this firmware
 * leaves it in its reset state (analog). */
#define ADC_CHANNEL_ALT 16                   /* ADC1_INP16 = PA0 */

/* APB1 timer clock, measured on the part by bench/analog_link.c as
 * 199999720 Hz. TIM6 divides it to 12 kHz; both boards land on the same
 * divisor, so what remains between them is the crystal difference. */
#define TIM_HZ  200000000u
#define FS_HZ   12000u

/* --- the two FIFOs between the ISR and the main loop ----------------- */
/* Capture: sized by the receiver's WORST BURST, not by a frame.
 *
 * The decoder's cost is wildly uneven. Quiet blocks are cheap; the
 * commit at the end of a frame -- acquisition, demodulation of every
 * tiled symbol, Viterbi -- is one long blocking call. Measured on this
 * part at EXTREME: 2283 ms in a single rxs_push, against a 19.5 s
 * frame. That is only ~12% average duty, comfortably real time, but it
 * arrives all at once, so what matters is whether the FIFO can hold the
 * samples that keep arriving THROUGH the burst.
 *
 * 16384 samples (1.37 s) could not: the receiver dropped 33036 samples
 * mid-frame and decoded nothing. 65536 is 5.5 s, more than twice the
 * worst burst measured. cap_overruns and push_ms_max in the beacon are
 * how this is checked rather than assumed. */
#define CAP_N 65536
/* RECEIVE GATE: one carrier-sense bit per 256 captured samples, stamped
 * by the tick as it stores each sample (cs_carrier: the flag for THAT
 * sample, from the ISR's own running averages), so the receive loop --
 * which may be seconds behind the air after a long commit -- tells its
 * receivers whether a carrier was up at the samples it pushes, not
 * whether one is up now. Two FIFOs deep, so a block is never re-stamped
 * while the receivers can still reach it. */
#define CAR_WORDS (2 * CAP_N / 256 / 32)
static volatile uint32_t g_car_bits[CAR_WORDS];
static volatile int g_rx_gate = 1;   /* config rx_gate (UP_CFG_RX_GATE) */
static volatile int g_bc_hold = 1;   /* config bc_hold (UP_CFG_BC_HOLD) */
static int g_bc_holding;     /* this transmission is a held broadcast */
static uint32_t g_bc_hold_t0;    /* g_ms at its key-up */
static uint32_t g_bc_hold_idle;  /* g_ms its silence began, 0 = a group on */
static uint32_t g_bc_held;       /* groups keyed inside a hold */
static int car_bit(uint32_t idx)
{
    uint32_t b = idx >> 8;
    return (int)((g_car_bits[(b >> 5) & (CAR_WORDS - 1)] >> (b & 31u)) & 1u);
}
#define TXF_N 2048

static int16_t g_cap[CAP_N];
static volatile uint32_t g_cap_w, g_cap_r;
/* RECEIVE AUDIO TAP, ISR side (audtap.h): every TIM6 tick is counted,
 * and the capture path records a seam wherever tick - FIFO index
 * changes, so the tap can give the host a real timeline. Sixteen
 * entries: one seam per key-up or overrun episode, and the tap never
 * lags more than one ring (5.5 s). */
#define SEAM_N 16
static volatile uint32_t g_tick;
static volatile audtap_seam_t g_seam[SEAM_N];
static volatile uint32_t g_seam_n;
static uint32_t g_seam_off;       /* ISR only: tick - FIFO index now */
static int16_t g_txf[TXF_N];
/* CHANNEL DEBUG MODE: AWGN and Rayleigh fading applied to the samples
 * on their way into the DAC FIFO (chanimp.h), so the peer sees a
 * channel on the cross-wire. Configured over USB (UP_CFG_CHAN_*), off
 * by default, integer and saturating. */
static chanimp_t g_chan;
/* PTT on PB14 (ptt.h): keyed from key-up until the FIFO drains, with an
 * optional lead (mid-rail before the frame, for a radio to come up) and
 * tail, DEF_PTT_LEAD_MS / DEF_PTT_TAIL_MS by default; released by the ISR if the DAC starves for
 * 1 s while keyed, and by fault_safe_state() on any fault. */
static ptt_t g_ptt;
/* BOOT DEFAULTS ARE THE RADIO LINK'S (2026-12-02): each board keys its
 * own Baofeng and the stand has no wire between the boards -- the
 * values demoapp/radio.conf measured (docs/radio.md). The board-to-board
 * wire is a DEBUGGING setup: demoapp/wire.conf puts a board back on it
 * (rx_input 0, ptt_lead 0, mic_gain 0). A reset returns these. */
#define DEF_RX_INPUT 1          /* PA0: the radio's audio, RC front end */
#define DEF_PTT_LEAD_MS 400     /* TX radio's attack + RX radio's squelch */
#define DEF_PTT_TAIL_MS 0       /* the peer's lead covers our release */
#define DEF_MIC_GAIN_DB (-6)    /* under a Wide channel's limiter */
/* Receive input (UP_CFG_RX_INPUT): 0 = PA6, 1 = PA0. Written by the
 * USB config path, applied by the tick between two conversions; the
 * channel the converter is actually set to is g_adc_ch (PA6 out of
 * adc_init, so the tick makes the first switch). */
static volatile int g_rx_input = DEF_RX_INPUT;
static uint32_t g_adc_ch = ADC_CHANNEL;
/* Mic output level (UP_CFG_MIC_BOOST): written by the USB config path,
 * driven onto PA3 by the main loop when it differs from g_mic_applied. */
static volatile int g_mic_boost;
static int g_mic_applied;
/* Mic output gain (UP_CFG_MIC_GAIN), whole dB <= 0: written by the USB
 * config path, converted by the main loop to the Q15 factor the tick
 * applies to channel 2 only (one 32-bit store, so the tick never sees
 * half an update). Digital, so it costs resolution: at -12 dB the frame
 * still spans ~+-385 of the 12-bit DAC's codes. */
static volatile int g_mic_gain = DEF_MIC_GAIN_DB;
static int g_mic_gain_applied;   /* 0 = g_mic_q15's unity: the main loop
                                  * applies the default on its first pass */
static volatile int32_t g_mic_q15 = 32768;
static volatile uint32_t g_txf_w, g_txf_r;
static volatile int g_tx_on;      /* ISR: 1 = drive DAC, 0 = sample ADC */

static void tim6_isr(void)
{
    TIM6_SR = 0;
    g_tick++;
    if (g_tx_on) {
        uint32_t r = g_txf_r;
        if (ptt_in_lead(&g_ptt)) {
            /* the radio is still coming up on frequency: hold mid-rail
             * and leave the FIFO alone -- the frame starts later, it is
             * never cut. Not an underrun. */
            DAC_OUT(2048);
        } else if (r != g_txf_w) {
            /* 3/4 scale: the DAC's buffer cannot reach the rails and the
             * transmitter reaches int16 full scale (same mapping the
             * analog bench measured a clean path with). */
            int32_t d = (g_txf[r & (TXF_N - 1)] * 3) >> 6;
            /* channel 2 (the radio's mic) scaled by mic_gain, Q15 */
            DAC_DHR12RD = (uint32_t)(2048 + d)
                        | ((uint32_t)(2048 + ((d * g_mic_q15) >> 15)) << 16);
            g_txf_r = r + 1;
            ptt_fed(&g_ptt);
        } else {
            DAC_OUT(2048);
            g_beacon.tx_underruns++;   /* the main loop fell behind */
            ptt_starved(&g_ptt);       /* 1 s of this drops PTT */
        }
    } else {
        uint32_t w = g_cap_w;
        /* the conversion started last tick is finished long since */
        int16_t v = (int16_t)(ADC_DR - 32768u);
        /* DC blocker FIRST, so every consumer -- capture FIFO, carrier
         * sense -- sees a zero-mean signal whatever operating point the
         * analog side carries: a parked peer DAC, a bias network for
         * AC-coupling capacitors, a ground offset. The peer-side park
         * fix (tx end) remains for the peer's benefit, but this
         * receiver no longer CARES what the input's DC is. Corner
         * 7.5 Hz, two decades under the band; see dcblock.h. */
        v = dcblock_step(&g_dcb, v);
        /* carrier sense on LIVE samples. This call was meant to arrive
         * with its own commit and did not -- the edit's
         * pattern had the wrong indentation and replaced nothing, so
         * the mean stayed 0 and the busy verdict answered idle FOREVER.
         * That is what let this station answer block 0's ack request
         * over the top of the peer's still-running stream. Caught by
         * the key-up recorder: cs=0 at every key-up, when a quiet wire
         * (the peer's DAC holds mid-rail) reads ~2e4. */
        /* Carrier sense gets the SAME warm-up discard as the capture
         * path; skipping that cost five minutes of mute per boot. The
         * ADC's settling samples put a near-zero mean into the floor,
         * which latched at its 25.0 clamp (a demoapp-scale number),
         * and the real quiet wire -- ~6.6e4 of mean-square, mostly the
         * mid-rail DC -- then read as "busy" against 9x25 FOREVER.
         * Only the CS_REBASE_S timer cleared it, so both boards' first
         * key-ups landed at ms=300031 and ms=300029: the rebase window
         * to the millisecond, and a collision, both stations going
         * deaf-mute together at boot. At the old 60 s rebase the same
         * latch-up existed but freed before anyone could see it. */
        if (g_ms > 500u)
            cs_feed(&g_cs, v);
        if ((uint32_t)(w - g_cap_r) < CAP_N) {
            audtap_note(g_seam, SEAM_N, &g_seam_n, &g_seam_off, w,
                        g_tick);              /* audio tap timeline */
            {   /* the receive gate's stamp for this sample's block */
                uint32_t b = w >> 8, bit = 1u << (b & 31u);
                volatile uint32_t *cw = &g_car_bits[(b >> 5)
                                                    & (CAR_WORDS - 1)];
                if ((w & 255u) == 0u)
                    *cw &= ~bit;
                if (cs_carrier(&g_cs))
                    *cw |= bit;
            }
            g_cap[w & (CAP_N - 1)] = v, g_cap_w = w + 1;
        } else {
            g_beacon.cap_overruns++;
        }
        /* Input switch, between conversions: SQR1 is writable only with
         * ADSTART clear, which it is here -- the single conversion
         * started last tick ended long ago -- but check rather than
         * assume, and retry next tick if not. The sample above was the
         * OLD input's, the next is the new one's. The DC blocker and
         * carrier sense see a step and settle (~0.1 s, floor tracker). */
        {
            uint32_t ch = g_rx_input ? ADC_CHANNEL_ALT : ADC_CHANNEL;
            if (ch != g_adc_ch && !(ADC_CR & (1u << 2))) {
                ADC_SQR1 = ch << 6;
                g_adc_ch = ch;
            }
        }
        ADC_CR |= (1u << 2);           /* ADSTART: next one, do not wait */
    }
}

void TIM6_DAC_Handler(void) { tim6_isr(); }

/* --- bring-up -------------------------------------------------------- */
static int adc_init(void)
{
    uint32_t guard;
    RCC_AHB1ENR |= (1u << 5);                       /* ADC12EN */
    RCC_D3CCIPR = (RCC_D3CCIPR & ~(3u << 16)) | (2u << 16);  /* per_ck */
    ADC_CCR = (4u << 18);                           /* async, /8 */
    ADC_CR &= ~(1u << 29);                          /* DEEPPWD off */
    ADC_CR |= (1u << 28);                           /* ADVREGEN */
    for (guard = 0; guard < 4000000u; guard++)
        if (ADC_ISR_R & (1u << 12))                 /* LDORDY */
            break;
    for (guard = 0; guard < 200000u; guard++)
        __asm__ volatile("nop");
    ADC_CR |= (1u << 8);                            /* BOOST */
    ADC_CR |= (1u << 31);                           /* ADCAL */
    for (guard = 0; guard < 40000000u; guard++)
        if (!(ADC_CR & (1u << 31)))
            break;
    ADC_CFGR = 0;                                   /* 16-bit, single, sw */
    /* both inputs preselected and timed up front, so switching between
     * them (rx_input) is one SQR1 write */
    ADC_PCSEL = (1u << ADC_CHANNEL)                 /* H7: or read garbage */
              | (1u << ADC_CHANNEL_ALT);
    ADC_SQR1 = (uint32_t)ADC_CHANNEL << 6;
    ADC_SMPR1 = 5u << (3 * ADC_CHANNEL);            /* 64.5 cycles */
    ADC_SMPR2 = 5u << (3 * (ADC_CHANNEL_ALT - 10)); /* 64.5 cycles */
    ADC_ISR_R = 1u;                                 /* clear ADRDY */
    ADC_CR |= 1u;                                   /* ADEN */
    for (guard = 0; guard < 4000000u; guard++)
        if (ADC_ISR_R & 1u)
            return 1;
    return 0;
}

static void dac_init(void)
{
    uint32_t g;
    RCC_APB1LENR |= (1u << 29);                     /* DAC12EN */
    DAC_MCR = 0;                      /* both channels: buffer on, to pin */
    DAC_OUT(2048);
    DAC_CR = 1u | (1u << 16);                       /* EN1 | EN2 */
    for (g = 0; g < 200000u; g++)
        __asm__ volatile("nop");
}

static void tim6_init(void)
{
    RCC_APB1LENR |= (1u << 4);                      /* TIM6EN */
    TIM6_CR1 = 0;
    TIM6_PSC = 0;
    TIM6_ARR = (TIM_HZ + FS_HZ / 2u) / FS_HZ - 1u;
    TIM6_EGR = 1;
    TIM6_SR = 0;
    TIM6_DIER = 1;                                  /* UIE */
    NVIC_IPR[IRQ_TIM6_DAC] = 0x40;                  /* above USB's 0x80 */
    NVIC_ISER[IRQ_TIM6_DAC >> 5] = 1u << (IRQ_TIM6_DAC & 31);
    TIM6_CR1 = 1;                                   /* CEN */
}

/* --- the PHY --------------------------------------------------------- */
static station_t g_st;
static usb_modem_t g_modem;
static txs_t *g_txs;                 /* live generator, NULL when idle */
static int g_tx_total, g_tx_pulled;
static int g_tx_cut;   /* this frame was cut short on purpose (receive
                        * state reset): not a tx_short fault */
static int g_tx_checked;  /* this frame's pulled/total already judged */

/* Opens a generator and reports its length WITHOUT writing a sample --
 * see the file header for why that is both necessary and safe. */
static int phy_build_stream(const uint8_t *blocks, int pkt_n, int n_blocks,
                            int typ, int rung, int resync_every, int fec)
{
    int total = 0;
    if (g_txs)
        return -1;                    /* already transmitting */
    g_txs = txs_open(ladder_mode(rung), blocks, pkt_n, n_blocks, typ,
                     ladder_mod(rung), ladder_spd(rung), resync_every, fec,
                     &total);
    if (!g_txs || total <= 0) {
        g_txs = 0;
        return -1;
    }
    g_tx_total = total;
    g_tx_pulled = 0;
    g_tx_checked = 0;
    return total;
}

/* the station's interleaver codes are the transmitter's */
typedef char st_fec_is_tx_fec[(ST_FEC_CC == TX_FEC_CC
                               && ST_FEC_CC2 == TX_FEC_CC2) ? 1 : -1];

static int phy_build(void *c, const uint8_t *b, int n, int typ, int rung,
                     int16_t *out, int cap)
{
    (void)c; (void)out; (void)cap;    /* never written: we stream instead */
    /* the station says which interleaver the PEER can take (CAP_IL2) */
    return phy_build_stream(b, n, 1, typ, rung, 0, station_tx_fec(&g_st));
}

static int phy_build_burst(void *c, const uint8_t *blocks, int pkt_n,
                           int n_blocks, int typ, int rung, int resync_every,
                           int16_t *out, int cap)
{
    (void)c; (void)out; (void)cap;
    return phy_build_stream(blocks, pkt_n, n_blocks, typ, rung,
                            resync_every, station_tx_fec(&g_st));
}

static int phy_recv_unused(void *c, const int16_t *s, int n, uint8_t *bits,
                           int *nb, double *snr, double *cfo, int *harq,
                           const int64_t *pl, int pn, int64_t *lo, int *ln)
{
    (void)c;(void)s;(void)n;(void)bits;(void)nb;(void)snr;(void)cfo;
    (void)harq;(void)pl;(void)pn;(void)lo;(void)ln;
    return -1;                        /* decoded through rxs_push instead */
}

/* --- TEST CHIRP (`config chirp <ms>`, UP_CFG_CHIRP) -------------------
 * A measurement source, not a station frame: one LINEAR sweep
 * CHIRP_F1 -> CHIRP_F2 over the requested time, keyed through the same
 * path as every transmission (tx_begin / tx_fill / tx_key_up, PTT lead
 * and tail, both DAC channels, mic_gain and the attenuator on PA5), so
 * what it measures is the path the frames take. Its amplitude gives it
 * the SAME RMS as a modem frame (frames measure rms/peak -8.0 dB at
 * every mode; a sine of peak 18400 has that power), so a mic_gain that
 * is clean for the chirp is the same level for a frame. 10 ms
 * raised-cosine ends keep the key-up and key-down clicks out of the
 * band. Phase law, exactly reproducible on the host:
 *   inc[n] = (F1 + n (F2 - F1) / (N - 1)) / FS,  phase[n+1] = phase[n]
 *   + inc[n] (mod 1), sample = AMP * env[n] * sin(2 pi phase[n]).
 * Double precision on the M7's FPU; sine from a table built with a
 * rotation recurrence, so no libm. */
#define CHIRP_F1    280      /* defaults of `config chirp_lo/chirp_hi` */
#define CHIRP_F2    2700
static volatile int g_chirp_lo = CHIRP_F1, g_chirp_hi = CHIRP_F2;
static int g_chirp_f1, g_chirp_f2;     /* the sweep in progress */
#define CHIRP_AMP   18400.0
#define CHIRP_RAMP  120                  /* 10 ms at 12 kHz */
#define CHIRP_TAB   1024
static float g_sin_tab[CHIRP_TAB + 1];
static volatile int g_chirp_req;         /* ms, from USB config; 0 = none */
static int g_chirp_on, g_chirp_n, g_chirp_i, g_tx_is_test;
static double g_chirp_ph, g_chirp_inc, g_chirp_dinc;

static void chirp_table(void)
{
    /* sin/cos of one table step by Taylor series (x = 2 pi / 1024: the
     * x^7 term is 1e-17), then a rotation per entry */
    const double x = 6.283185307179586 / CHIRP_TAB;
    const double sx = x - x*x*x/6.0 + x*x*x*x*x/120.0;
    const double cx = 1.0 - x*x/2.0 + x*x*x*x/24.0 - x*x*x*x*x*x/720.0;
    double c = 1.0, s = 0.0, c2;
    int k;
    for (k = 0; k <= CHIRP_TAB; k++) {
        g_sin_tab[k] = (float)s;
        c2 = c * cx - s * sx;
        s = s * cx + c * sx;
        c = c2;
    }
}

static double chirp_sin(double cycles)   /* cycles in [0, 1) */
{
    double p = cycles * CHIRP_TAB;
    int i = (int)p;
    return g_sin_tab[i] + (p - i) * (g_sin_tab[i + 1] - g_sin_tab[i]);
}

static int chirp_start(int ms)
{
    if (ms < 100) ms = 100;
    if (ms > 30000) ms = 30000;
    if (g_sin_tab[CHIRP_TAB / 4] == 0.0f)
        chirp_table();
    g_chirp_f1 = g_chirp_lo;
    g_chirp_f2 = g_chirp_hi;
    if (g_chirp_f2 <= g_chirp_f1) {      /* nonsense range: the default */
        g_chirp_f1 = CHIRP_F1;
        g_chirp_f2 = CHIRP_F2;
    }
    g_chirp_n = ms * 12;
    g_chirp_i = 0;
    g_chirp_ph = 0.0;
    g_chirp_inc = (double)g_chirp_f1 / 12000.0;
    g_chirp_dinc = (double)(g_chirp_f2 - g_chirp_f1) / 12000.0
                   / (double)(g_chirp_n - 1);
    g_chirp_on = 1;
    return g_chirp_n;
}

static int chirp_pull(int16_t *dst, int n)
{
    int k = 0;
    while (k < n && g_chirp_i < g_chirp_n) {
        int i = g_chirp_i, e = g_chirp_n - 1 - i;
        double env = 1.0, v;
        if (i < CHIRP_RAMP || e < CHIRP_RAMP) {
            /* sin^2 (pi/2 * j/RAMP) = 0.5 - 0.5 cos: the raised cosine */
            int j = i < e ? i : e;
            double s = chirp_sin((double)j / (4.0 * CHIRP_RAMP));
            env = s * s;
        }
        v = CHIRP_AMP * env * chirp_sin(g_chirp_ph);
        dst[k++] = (int16_t)(v < 0 ? v - 0.5 : v + 0.5);
        g_chirp_ph += g_chirp_inc;
        if (g_chirp_ph >= 1.0)
            g_chirp_ph -= 1.0;
        g_chirp_inc += g_chirp_dinc;
        g_chirp_i++;
    }
    return k;
}

/* The transmit SOURCE: the modem's generator or the test chirp. tx_fill
 * reads samples only through these, so the FIFO arithmetic below stays
 * the single implementation it has to be. */
static int tx_src_live(void) { return g_txs != 0 || g_chirp_on; }

static int tx_src_pull(int16_t *dst, int n)
{
    return g_txs ? txs_pull(g_txs, dst, n) : chirp_pull(dst, n);
}

static void tx_src_close(void)
{
    g_txs = 0;
    g_chirp_on = 0;
}

/* Pull from the live generator into the DAC FIFO until it is within
 * `slack` samples of full, or the generator is exhausted (which clears
 * g_txs). ONE implementation on purpose: this arithmetic was written
 * twice and the second copy was wrong -- it passed
 *     TXF_N - (w - r) - (w & (TXF_N-1))
 * as the capacity, which with r = 0 is TXF_N - 2w: it double-counts the
 * write index against the free space and reaches zero once the FIFO is
 * half full. txs_pull then returned 0, the caller read that as "frame
 * finished" and dropped the generator, and the board transmitted a
 * TRUNCATED frame. It hid at EXTREME, where the first pull fills the
 * whole FIFO and the loop breaks before the second iteration, and for
 * frames shorter than the FIFO, where the generator really was
 * exhausted -- so the link bootstrapped happily, climbed to a rung
 * whose frames are longer than the FIFO but pulled in small pieces, and
 * then stopped being decodable at all. */
static void tx_fill(uint32_t slack)
{
    while (tx_src_live() && (uint32_t)(g_txf_w - g_txf_r) + slack < TXF_N) {
        int wi = (int)(g_txf_w & (TXF_N - 1));
        int room = (int)(TXF_N - (g_txf_w - g_txf_r));
        int lin = (int)TXF_N - wi;      /* contiguous, to the wrap */
        int got;
        if (room > lin)
            room = lin;
        if (room <= 0)
            break;
        got = tx_src_pull(g_txf + wi, room);
        if (got <= 0) {
            /* generator exhausted. Fading runs the output behind the
             * input by the Hilbert delay plus the path delay: emit
             * that tail (noise included) or the last symbol loses its
             * end. Not counted in g_tx_pulled -- tx_short compares
             * the GENERATOR's samples against its promise. */
            int fl = chanimp_flush(&g_chan, g_txf + wi, room);
            if (fl > 0) {
                g_txf_w += (uint32_t)fl;
                continue;
            }
            /* then the PTT tail (mid-rail, 0 by default) -- after the
             * last real sample, so the radio does not drop the carrier
             * on it; likewise not counted in g_tx_pulled */
            fl = ptt_tail(&g_ptt, g_txf + wi, room);
            if (fl > 0) {
                g_txf_w += (uint32_t)fl;
                continue;
            }
            tx_src_close();
            break;
        }
        chanimp_apply(&g_chan, g_txf + wi, got);
        g_txf_w += (uint32_t)got;
        g_tx_pulled += got;
    }
}

/* Every transmission -- station frame, broadcast group, stats reply --
 * goes tx_begin(), tx_fill(0), tx_key_up(), and ends where the FIFO has
 * drained. One helper pair so the three sites cannot drift: PTT is a
 * radio's transmitter, and a site that set g_tx_on without keying it
 * would put a frame into a radio that is not transmitting. */
static void tx_begin(void)
{
    g_txf_r = g_txf_w = 0;
    g_tx_cut = 0;
    g_bc_holding = 0;       /* a broadcast group's keying sets it after */
    chanimp_start(&g_chan);   /* channel debug mode */
    ptt_arm(&g_ptt);          /* tail owed from here: a short frame can
                               * exhaust its generator in the pre-fill */
}

static void tx_key_up(void)
{
    ptt_key_up(&g_ptt);       /* lead written before the ISR can see... */
    g_tx_on = 1;              /* ...the transmission start */
}

/* Called by startup_flash.c's Default_Handler on ANY fault or stray
 * interrupt: a keyed radio behind a dead firmware would stay on the air
 * until its own time-out timer. */
void fault_safe_state(void)
{
    ptt_pin_write(0);
}

static rxs_t *g_rxs[3];   /* declared here: burst_advance() needs it */

/* --- streamed bursts -------------------------------------------------
 *
 * phy.receive_burst stays NULL, and not for want of trying: the station
 * only ever reaches it through phy.receive(), the FRAME-AT-ONCE entry
 * point that is handed a whole recording. This firmware never has one
 * -- it decodes as samples arrive -- and buffering a burst would be the
 * 912 kB problem that phy.build already refuses. The streaming receiver
 * has its own continuation instead: after a block whose packet says
 * more follow, rxs_continue_burst() takes the next block from the
 * deterministic offset after this one rather than hunting for a
 * preamble. Same arrangement demoapp uses.
 *
 * The continuation MUST know where to stop. While stepping through
 * blocks the receiver is not running the preamble detector, so chasing
 * blocks that were never sent makes it deaf for one block-time each --
 * measured in demoapp as a ~12 s hole that ate the peer's next burst
 * and produced an endless retransmit loop. The stop signal is the
 * ack-request bit on the burst's last block, tested as "set AND not the
 * first block of this stream" because the first block carries it too
 * (for peers that cannot stream at all). A consecutive-failure bound
 * covers the case where that last block is itself the one that did not
 * decode. */
static int g_burst_left[3], g_burst_miss[3];
/* the last broadcast heard: its sender and the station it named to
 * answer the block statistics (0 = none named / unaddressed) */
static int g_bc_rx_src, g_bc_rx_named;
/* A walk in progress HOLDS this station's transmitter (below), so
 * it must not be able to last forever: if the peer dies mid-
 * stream no further events fire, burst_left never reaches 0, and
 * without a deadline the hold would mute us for good. */
static uint32_t g_burst_deadline[3];

/* the station's own reading of the streamed marker: with addressing on
 * a source byte precedes the sub-header, and a source id >= 128 read at
 * the old offset would look like the marker */
static int frame_is_streamed(const uint8_t *bits, int nbits, int *ack_req)
{
    return station_frame_streamed(&g_st, bits, nbits, ack_req);
}

/* One decoded block (or one that failed) on receiver m. Returns with
 * g_burst_left[m] set to however many blocks are still expected. */
static void burst_advance(int m, const rxs_event_t *ev)
{
    int ackreq = 0, streamed;

    streamed = ev->type == 1
               && frame_is_streamed(ev->bits, ev->pkt_bits_n, &ackreq);
    if (g_burst_left[m] > 0 || streamed)
        g_burst_deadline[m] = g_ms + 15000u;
    if (streamed && g_burst_left[m] == 0) {
        g_burst_left[m] = BURST_STREAM_MAX - 1;
        g_burst_miss[m] = 0;
        g_beacon.burst_starts++;
        /* geometry of the walk this arms: block 0's start and the step
         * the continuation will take from its end */
        g_beacon.walk_base_lo = (uint32_t)ev->start_abs;
        g_beacon.walk_step = (uint32_t)ev->pkt_bits_n;
    } else if (streamed) {
        g_burst_miss[m] = 0;
        g_beacon.burst_blocks++;
        if (ackreq)
            g_burst_left[m] = 0;      /* the last block: burst complete */
        else
            g_burst_left[m]--;
    } else if (g_burst_left[m] > 0) {
        /* a block we could not decode: keep going, so one bad block does
         * not cost the tail -- but not forever */
        g_beacon.burst_misses++;
        /* what KIND of miss: a failed decode (type != 1) or a decode
         * that did not look like a streamed block (type 1, not
         * streamed)? The two want different fixes. */
        g_beacon.last_miss_type = ev->type;
        g_beacon.last_miss_bits = ev->type == 1 ? ev->pkt_bits_n : -1;
        if (g_beacon.miss_lead_hi == 0 && g_beacon.miss_lead_lo == 0) {
            uint32_t hi = 0, lo = 0;
            int b;
            for (b = 0; b < 32; b++)
                hi = (hi << 1) | (ev->bits[b] & 1u);
            for (b = 32; b < 44; b++)
                lo = (lo << 1) | (ev->bits[b] & 1u);
            g_beacon.miss_lead_hi = hi;
            g_beacon.miss_lead_lo = lo;
            g_beacon.miss_snr_q8 = (int32_t)(ev->snr_db * 256.0);
            g_beacon.miss_start = ev->start_abs;
            g_beacon.miss_cs = g_cs.mean;
        }
        if (++g_burst_miss[m] >= 2)
            g_burst_left[m] = 0;
        else
            g_burst_left[m]--;
    }
    if (g_burst_left[m] > 0
        && !rxs_continue_burst(g_rxs[m], BURST_STREAM_RESYNC)) {
        g_beacon.burst_refused++;   /* the decoder would not arm */
        g_burst_left[m] = 0;
    }
    g_beacon.ring_miss = (uint32_t)(rxs_ring_miss(g_rxs[0])
                                    + rxs_ring_miss(g_rxs[1])
                                    + rxs_ring_miss(g_rxs[2]));
}

/* --- broadcast: the non-ARQ train ------------------------------------
 *
 * Mirrors demoapp's engine, minus what a board cannot afford and a host
 * console does better. TX: the payload arrives whole in one
 * UP_CMD_BCAST (<= 1022 B -- the protocol frame cap; demoapp holds
 * 64 kB because a PC can); groups of BC_GROUP frames go out one keying
 * per group through the SAME streaming generator every other
 * transmission uses, yielding to carrier sense between groups, so no
 * air buffer exists at all. The hold-and-probe machinery runs HERE
 * (bc_poll_link below), demoapp's line for line -- it first stayed on
 * the host side, and the first operator promptly hit a silent
 * half-hour EXTREME broadcast.
 * RX: the walk is demoapp's line for line -- descriptor BEFORE arming
 * the group count, EOS ends the group whatever the descriptor
 * promised, failed blocks are stepped over but bounded -- and the
 * reassembled bytes STREAM to the host as UP_EVT_BCAST chunks. */
#define BC_GROUP 4
/* Source buffer. 1022 was "one USB command" and capped a broadcast at
 * a chat message; a FILE streams from the host in chunks (bit 7 of the
 * ptype byte = more follows, bit 6 = continuation of the same
 * broadcast), paced against bc_free in the status frame, so the buffer
 * only has to cover the air time of a few groups. DTCM has the room. */
#define BC_TX_CAP 8192
#define BC_FRAME 26
/* How long a heard broadcast holds this transmitter. The train has
 * gaps between groups and keying into one costs the whole group, so
 * the hold has to outlast a gap -- which means outlasting a GROUP,
 * whose air time is mode-dependent (9.2 s for four NORMAL frames,
 * ~20 s for the single frame BC_GROUP_MAX_AIR_S allows at ROBUST or
 * EXTREME). demoapp uses 12 s and only ever runs NORMAL broadcasts;
 * the boards pick by the mode they heard it on. */
#define BC_RX_HOLD_S 12.0
static const double BC_RX_HOLD_MODE_S[3] = { BC_RX_HOLD_S, 35.0, 35.0 };
static double g_bc_hold_s = BC_RX_HOLD_S;
#define BC_MAX_MISS 4

static uint8_t g_bc_src[BC_TX_CAP];
static int g_bc_src_len, g_bc_src_off, g_bc_seq, g_bc_rung, g_bc_ptype_tx;
static int g_bc_complete = 1;  /* no more chunks coming from the host */
/* Real time (ptype bit 5): key whatever bytes are here rather than waiting
 * for a full group. Speech cannot wait 3 s for BC_GROUP*(BC_FRAME-2) = 96
 * bytes to accumulate -- that delay IS the latency, and a late group is
 * worth less than a short one. Costs a preamble per keying, so it is opt
 * in and off for every other broadcast. */
#define BC_RT 0x20
static int g_bc_realtime;
/* Hold-and-probe, the socket demo's line for line (bc_poll_link): a
 * broadcast with no rung given and an idle link is HELD while
 * control-class probes drive the ladder up -- a probe is a frame the
 * peer answers, which is exactly what moves it. Released the moment
 * the link reaches a rung that can carry a broadcast; dropped, with a
 * log line, if 180 s of probing cannot get it there. An explicit -r
 * bypasses the hold entirely: the operator said where. */
static int g_bc_waiting;
/* an incomplete stream the host stopped feeding is CLOSED on the air
 * with an explicit zero-length EOS frame -- without one, the stale
 * tail of a superseded broadcast lands in the next sink: measured, a
 * 73 kB file arrived as 74027 bytes, the first 665 of them the
 * previous aborted run's groups */
static int g_bc_close_due;     /* emit a closing EOS group first */
/* the transmission now draining the DAC is a BROADCAST group, not a
 * station frame: its end must NOT reach station_on_tx_end. It did --
 * and a stale expects_reply then re-armed a 17 s reply timer at every
 * group end (one RTO diag line per group, the queued control probe
 * never transmitting, and a phantom loss charged to the ladder when
 * the bogus timer finally lapsed on an idle channel). */
static int g_tx_is_bc;
/* CALLSIGN BEACON (ident.h; the identity and timer are g_modem.ident).
 * g_tx_is_id marks the transmission on the air as a beacon: not a
 * station frame (its end must not reach station_on_tx_end) and not
 * "activity" for the ID timer. g_ident_req is a one-shot from the host
 * (UP_BEACON_SEND): the rung to key one at, -1 = none. */
static int g_tx_is_id;
static int g_ident_req = -1;
/* The beacon's packet bits, at FILE scope on purpose: txs_open keeps a
 * POINTER to its input and encodes the data block lazily, when the
 * generator reaches it -- ~17 s into an EXTREME frame, long after the
 * transmit gate's block has exited. The first version kept them in a
 * block-scoped array: the header (encoded at open) went out right, the
 * data block was whatever had reused that stack slot, and every
 * receiver logged type -3 typ 0 (measured on the stand, both ways). The
 * demo app never showed it: it renders the whole frame at once. */
static uint8_t g_ident_bits[BEACON_BITS];
/* Block-structured stats (CAP_BC_STATS): when the peer's record says
 * it will answer, the stream is cut into ~45 s BLOCKS. Each block ends
 * with an EOB marker -- a dataless single-frame group (SYNC, dlen 0,
 * no EOS), which an old receiver appends zero bytes for and walks past
 * -- and the sender then PAUSES for the reply window. The stats frame
 * (typ BCSTAT) carries frames ok, lost, SNR and the receiver's desired
 * rung, and the sender re-rungs the next groups to it: every group
 * re-announces its geometry, so a mid-stream rung change is already
 * legal on this wire. */
#define BC_BLOCK_AIR_S 45.0
#define BC_BLOCK_AIR_SHORT_S 20.0 /* after trouble: re-probe quickly */
static double g_bc_block_air;     /* air time keyed since the last EOB */
static double g_bc_block_len = BC_BLOCK_AIR_S;
static int g_bc_eob_due;          /* cut the block at the next keying */
static uint32_t g_bc_stat_wait;   /* pause until then, 0 = not waiting */
static int g_bc_stat_arm;         /* an EOB is keying: arm at its end */
static uint32_t g_bc_starve_ms;  /* when the source ran dry, 0 = it has data */
#define BC_FEED_TIMEOUT_MS 30000u
static uint32_t g_bc_wait_deadline, g_bc_next_probe;
#define BC_LINK_TIMEOUT_MS 180000u
#define BC_PROBE_EVERY_MS 25000u
static int g_bc_left[3], g_bc_miss[3];
/* A broadcast walk holds this station's transmitter exactly as a burst
 * walk does, so it needs the same escape: a peer that stops mid-group
 * emits no further events, and without a deadline g_bc_left never
 * returns to zero and the board goes permanently mute. One group's air
 * time bounds it -- 9.2 s for four NORMAL frames, far more at EXTREME
 * -- so the burst walk's 15 s is not enough; 45 s is BURST_FRAG's own
 * air cap and covers a group at any rung the ladder allows. */
#define BC_WALK_DEADLINE_MS 45000u
static uint32_t g_bc_deadline[3];
static int g_bc_rx_group = 4, g_bc_ptype = -1, g_bc_last_seq = -1;
static int g_bc_frames, g_bc_lost;
static int g_bc_evt_open;
static int g_bc_stat_due;        /* an EOB asked us for a stats frame */
static int g_bc_last_ask = -1;   /* what we asked last block, -1 = none */
static int g_bc_frames0, g_bc_lost0;  /* snapshot at the last reply */   /* a start event went to the host; EOS or a
                             * dead walk clears it -- per-group SYNCs in
                             * between emit nothing */
static double g_bc_last_snr;
static uint32_t g_bc_rx_last_ms = 0;   /* 0 = never */

/* UP_CMD_BCAST: one command is one broadcast. A command that arrives
 * while another broadcast is still going REPLACES what has not been
 * sent yet -- the group already keyed finishes (the generator holds
 * g_bc_blocks, not this buffer), then the next group opens on the new
 * payload with a fresh SYNC, which is exactly what a receiver needs to
 * follow the switch. There is no queue: a broadcast nobody
 * acknowledges has no backpressure to queue against. */
static int bc_group_frames(void);
static void bc_announce(void);

/* the image has no stdio: two helpers are cheaper than pulling one in */
static char *bc_num(char *p, int v)
{
    char t[12];
    int n = 0;
    if (v < 0) {
        *p++ = '-';
        v = -v;
    }
    do {
        t[n++] = (char)('0' + v % 10);
        v /= 10;
    } while (v);
    while (n-- > 0)
        *p++ = t[n];
    return p;
}

static char *bc_str(char *p, const char *s)
{
    while (*s)
        *p++ = *s++;
    return p;
}

/* UP_BEACON_SEND (usb_modem.c checked that an identity is set): queue
 * one beacon; the transmit gate keys it when the channel and the link
 * allow (see there). A rung outside the ladder means the default. */
static void ident_cmd(void *ctx, int rung)
{
    char msg[48], *q = msg;
    (void)ctx;
    g_ident_req = (rung >= 0 && rung < ladder_n()) ? rung
                                                   : g_modem.ident.rung;
    q = bc_str(q, "callsign beacon queued at rung ");
    q = bc_num(q, g_ident_req);
    usb_modem_emit(&g_modem, UP_EVT_LOG, msg, (int)(q - msg));
}

static void bc_cmd(void *ctx, int ptype, int rung, const uint8_t *data,
                   int len)
{
    int more = (ptype & 0x80) != 0;   /* further chunks will follow */
    int cont = (ptype & 0x40) != 0;   /* continuation, not a new start */
    (void)ctx;
    if (len <= 0 || len > BC_TX_CAP)
        return;
    g_bc_realtime = (ptype & BC_RT) != 0;
    if (cont) {
        if (g_bc_src_len == 0)
            return;   /* no broadcast in flight: a stray continuation
                       * (host bug, or a chunk after an overflow drop)
                       * must not seed a new one with garbage */
        /* Append to the broadcast in flight. Compact first if the sent
         * prefix has left room at the front; a chunk that still does
         * not fit is a pacing failure on the host side -- drop the
         * whole broadcast rather than corrupt its byte stream. */
        if (g_bc_src_len + len > BC_TX_CAP && g_bc_src_off > 0) {
            memmove(g_bc_src, g_bc_src + g_bc_src_off,
                    (size_t)(g_bc_src_len - g_bc_src_off));
            g_bc_src_len -= g_bc_src_off;
            g_bc_src_off = 0;
        }
        if (g_bc_src_len + len > BC_TX_CAP) {
            g_bc_src_len = g_bc_src_off = 0;
            g_bc_complete = 1;
            usb_modem_emit(&g_modem, UP_EVT_LOG,
                           "broadcast: chunk overran the source buffer"
                           " -- dropped (host pacing bug)", 68);
            return;
        }
        memcpy(g_bc_src + g_bc_src_len, data, (size_t)len);
        g_bc_src_len += len;
        g_bc_complete = !more;
        return;
    }
    if (!g_bc_complete || g_bc_src_off < g_bc_src_len)
        g_bc_close_due = 1;   /* an unfinished stream is on the air:
                               * close it before this one starts */
    /* A new broadcast supersedes a held one, and the hold belongs to the
     * command that armed it. Without this the flag survives: the hold
     * branch below only runs when no rung was given, so the operator
     * following this board's OWN advice ("held -- ... use -r") takes the
     * explicit-rung path, the broadcast announces itself, and the
     * transmit gate refuses to key it because g_bc_waiting is still set.
     * Worse, the first command's 180 s deadline keeps running and wipes
     * THIS payload when it expires. */
    g_bc_waiting = 0;
    memcpy(g_bc_src, data, (size_t)len);
    g_bc_src_len = len;
    g_bc_src_off = 0;
    g_bc_seq = 0;
    g_bc_complete = !more;
    g_bc_ptype_tx = ptype & 0x0F;
    /* An explicit rung is honoured exactly, including a slow one: a
     * broadcast meant for stations that have never been heard from
     * belongs at EXTREME, the only mode every idle receiver keeps
     * active (see follow_rung).
     *
     * The DEFAULT is the rung this station would send the peer a
     * frame at -- ctl_tx_rung(), which IS the peer's own request --
     * because that is the one rung the peer is guaranteed to be
     * listening on. Two earlier defaults were wrong and the second
     * was wrong on the wire: `stats.last_rung` is what we last
     * TRANSMITTED at (stale, and 0 before the ladder has climbed),
     * and flooring it at BURST_MIN_RUNG turned "this link runs at
     * EXTREME" into "broadcast at NORMAL" -- measured, a station
     * whose peer had decayed to EXTREME-only listening heard the
     * carrier at 1.1e8 and decoded nothing, twice, with every
     * counter healthy. A broadcast nobody can hear is worse than a
     * slow one, and the group air cap keeps the slow case honest. */
    /* station_tx_rung, not ctl_tx_rung: the controller's answer still has
     * to pass the operator's ceiling (config rung_ceiling) and the
     * peer's DECLARED maximum. Calling the controller directly ignored
     * both, so a peer that had said "nothing above rung 6" got a rung-10
     * QAM16 broadcast train it could not decode -- with every counter
     * healthy on both boards, which is the failure this whole subsystem
     * was built to avoid. */
    /* addressed: the link questions below are about the default
     * destination, so make it the active peer while the station is
     * free. Busy, or none set: no remembered rung to trust -- a rung
     * given explicitly still goes as given; otherwise none set means
     * EXTREME (the one mode every idle station keeps listening on),
     * and busy means hold and probe until it is free. */
    {
        int sel = !g_st.my_id
                  || (g_st.default_dst
                      && station_select(&g_st, g_st.default_dst,
                                        g_modem.now));
        g_bc_rung = (rung >= 0 && rung <= ladder_n() - 1)
                        ? rung
                        : sel ? station_tx_rung(&g_st, g_modem.now)
                              : 0;
        if (g_st.my_id && !g_st.default_dst && rung > 12) {
            rung = 0;           /* nobody to negotiate with: EXTREME */
            g_bc_rung = 0;
            usb_modem_emit(&g_modem, UP_EVT_LOG,
                           "broadcast: no peer set -- going at EXTREME "
                           "(give a rung with -r to choose)", 72);
        }
    }
    if (rung > 12) {
        /* the default is only trustworthy while the peer's request is
         * FRESH: the staleness decay walks a remembered rung 12 down
         * one rung per 90 s of silence, and an operator 10 minutes
         * after the last exchange got rung 7 -- a 45-minute broadcast
         * committed to a guess, when one probe exchange refreshes the
         * true rung in seconds */
        link_diag_t d;
        ctl_diag(&g_st.ctl, g_modem.now, &d);
        if (d.req_age_s > 90.0)
            g_bc_rung = 0;    /* force the hold below */
    }
    if (rung > 12 && g_bc_rung < BURST_MIN_RUNG) {
        /* no rung given and the link cannot carry a broadcast yet:
         * hold the payload and bring the link up first */
        g_bc_waiting = 1;
        g_bc_wait_deadline = g_ms + BC_LINK_TIMEOUT_MS;
        g_bc_next_probe = g_ms + BC_PROBE_EVERY_MS;
        if (!g_st.peer.valid && !g_st.peer.legacy
            && (!g_st.my_id || g_st.peer_id == g_st.default_dst)) {
            g_st.caps_kick = 1;
        } else {
            static const uint8_t probe[] = "LINK";
            station_submit(&g_st, probe, (int)sizeof(probe) - 1,
                           QOS_CONTROL);
        }
        usb_modem_emit(&g_modem, UP_EVT_LOG,
                       "broadcast: held -- link is idle, probing to bring "
                       "it up (release at NORMAL, give up after 180 s)",
                       102);
        return;
    }
    bc_announce();
}

static void bc_announce(void)
{
    {   /* Say what was chosen. The host asked for "the link's rung"
         * and cannot see which one that was -- and when a broadcast
         * goes unheard the rung is the first thing to check, because
         * it decides whether the peer is listening on that mode at
         * all. No stdio in this image, so the line is assembled by
         * hand. */
        static const char *const MODE_NAME[3] = { "NORMAL", "ROBUST",
                                                  "EXTREME" };
        char msg[192], *p = msg;
        int grp = bc_group_frames();
        int air10 = (int)(stream_air_time_pub(g_bc_rung, BC_FRAME, grp)
                          * 10.0 + 0.5);
        p = bc_str(p, "broadcast: ");
        p = bc_num(p, g_bc_src_len);
        if (!g_bc_complete)
            p = bc_str(p, "+ B (streaming from the host) at rung ");
        else
            p = bc_str(p, " B at rung ");
        p = bc_num(p, g_bc_rung);
        p = bc_str(p, " (");
        p = bc_str(p, MODE_NAME[(int)ladder_mode(g_bc_rung)]);
        p = bc_str(p, "), ");
        p = bc_num(p, grp);
        p = bc_str(p, " frame(s) per group, ");
        p = bc_num(p, air10 / 10);
        *p++ = '.';
        p = bc_num(p, air10 % 10);
        p = bc_str(p, " s each");
        {   /* the consequence, not just the rate: at an idle link the
             * default rung is 0 and a 1 kB file is half an HOUR of
             * EXTREME frames -- "no any action" from the operator's
             * chair. Say the total, and say the way out. */
            int per = (BC_FRAME - 3) + (grp - 1) * (BC_FRAME - 2);
            int groups = (g_bc_src_len - g_bc_src_off + per - 1) / per;
            int total_s = (groups * air10 + 9) / 10;
            p = bc_str(p, g_bc_complete ? ", ~" : ", ~>");
            if (total_s >= 120) {
                p = bc_num(p, (total_s + 59) / 60);
                p = bc_str(p, " min total");
            } else {
                p = bc_num(p, total_s);
                p = bc_str(p, " s total");
            }
            if (g_bc_rung == 0 && total_s >= 120)
                p = bc_str(p, " -- idle link defaults to EXTREME: "
                              "exchange a message first, or use -r");
        }
        usb_modem_emit(&g_modem, UP_EVT_LOG, msg, (int)(p - msg));
    }
}

/* the hold's poll: runs in the 1 kHz block */
static void bc_poll_link(void)
{
    if (!g_bc_waiting)
        return;
    /* addressed: read the DESTINATION's link, which needs it active */
    if (!g_st.my_id
        || station_select(&g_st, g_st.default_dst, g_modem.now)) {
        link_diag_t d;
        int rung = ctl_tx_rung(&g_st.ctl, g_modem.now);
        ctl_diag(&g_st.ctl, g_modem.now, &d);
        if (rung >= BURST_MIN_RUNG && d.req_age_s <= 90.0) {
            g_bc_waiting = 0;
            g_bc_rung = rung;
            bc_announce();
            return;
        }
    }
    if ((int32_t)(g_ms - g_bc_wait_deadline) > 0) {
        g_bc_waiting = 0;
        g_bc_src_len = g_bc_src_off = 0;
        g_bc_complete = 1;
        usb_modem_emit(&g_modem, UP_EVT_LOG,
                       "broadcast: gave up -- 180 s of probing and the "
                       "link still cannot carry it", 76);
        return;
    }
    if ((int32_t)(g_ms - g_bc_next_probe) >= 0) {
        g_bc_next_probe = g_ms + BC_PROBE_EVERY_MS;
        if (!g_st.peer.valid && !g_st.peer.legacy
            && (!g_st.my_id || g_st.peer_id == g_st.default_dst)) {
            /* probe WITH the capability record: the exchange moves the
             * ladder exactly as a LINK frame would, and fills the peer
             * record -- so status can answer "who is out there" before
             * the broadcast releases */
            g_st.caps_kick = 1;
        } else {
            static const uint8_t probe[] = "LINK";
            station_submit(&g_st, probe, (int)sizeof(probe) - 1,
                           QOS_CONTROL);
        }
    }
}

/* build ONE group's packets and open the streaming generator for it.
 * Returns the total sample count (g_txs armed), or 0 = nothing to do. */
/* file-scope so the linker script can place it by name (DTCM): a
 * function-local static gets a compiler-numbered section that cannot
 * be matched portably, and AXI is full to within ~450 B */
static uint8_t g_bc_blocks[BC_GROUP * (36 + 8 * BC_FRAME)];

/* Frames per group at this rung. One group is ONE keying, so its air
 * time is bound by the same constants as everything else the station
 * emits -- a four-frame group is 9.2 s at rung 4 but over a minute at
 * EXTREME, which would break the carrier-sense floor climb and the
 * peer's own transmit gate. Halve, never decrement: the SYNC
 * descriptor carries log2(group), so the size must be a power of two.
 * Never returns 0 -- one frame must always be sendable. */
#define BC_GROUP_MAX_AIR_S 30.0

/* STATION ADDRESSING on broadcast (docs/link.md "Addressing"). A
 * broadcast stays public -- unaddressed header, everyone decodes it --
 * but its reserved field, unused before, now names the SENDER (bits
 * 19..12) and the one station asked to answer the block statistics
 * (bits 11..4): with several receivers, every one holding CAP_BC_STATS
 * used to reply into the same window and they collided. The named
 * responder is the default destination, if its record declares the
 * capability; 0 = nobody named (unaddressed, or no such record), which
 * is also what every older sender sends -- a receiver then answers as
 * before. */
static int bc_stats_dst(void)
{
    st_link_t l;
    int dst = g_st.default_dst;
    if (!g_st.my_id || !dst)
        return 0;
    if (!station_peer_link(&g_st, dst, &l) || !l.peer.valid
        || !(l.peer.flags & CAP_BC_STATS))
        return 0;
    return dst;
}

static uint32_t bc_reserved(void)
{
    return ((uint32_t)(g_st.my_id & 0xFF) << 12)
           | ((uint32_t)(bc_stats_dst() & 0xFF) << 4);
}

/* does the station we broadcast to answer block statistics? */
static int bc_peer_stats(void)
{
    if (g_st.my_id)
        return bc_stats_dst() != 0;
    return g_st.peer.valid && (g_st.peer.flags & CAP_BC_STATS);
}

static int bc_group_frames(void)
{
    int g = BC_GROUP;
    while (g > 1
           && stream_air_time_pub(g_bc_rung, BC_FRAME, g) > BC_GROUP_MAX_AIR_S)
        g >>= 1;
    if (g_bc_realtime && !g_bc_complete) {
        /* Shrink to what is actually queued. The SYNC descriptor carries
         * log2(group), so the count must stay a POWER OF TWO and must
         * match the frames really keyed -- announce four and send three
         * and the receiver's walk waits for a block that never comes,
         * going deaf for a block time (the same failure that made
         * streamed bursts loop). */
        int avail = g_bc_src_len - g_bc_src_off;
        int need = 1;
        if (avail > BC_FRAME - 3)
            need += (avail - (BC_FRAME - 3) + (BC_FRAME - 3))
                    / (BC_FRAME - 2);
        while (g > 1 && g > need)
            g >>= 1;
    }
    return g;
}

static int bc_open_group(void)
{
    uint8_t *blocks = g_bc_blocks;
    uint8_t payload[BC_FRAME];
    int pkt_n = 0, nf = 0, first = 1, cap0 = BC_FRAME - 3,
        cap = BC_FRAME - 2, grp = bc_group_frames();

    if (g_bc_close_due || g_bc_eob_due) {
        int eob = !g_bc_close_due;
        memset(payload, 0, sizeof(payload));
        payload[0] = (uint8_t)((eob ? BC_SYNC : BC_EOS)
                               | (g_bc_seq & BC_SEQ_MASK));
        payload[1] = 0;                       /* zero data bytes */
        if (eob) {
            payload[2] = (uint8_t)(g_bc_ptype_tx & 0x0F);
            g_bc_seq++;                       /* EOB consumes a seq */
            g_bc_eob_due = 0;
            g_bc_block_air = 0.0;
            g_bc_stat_arm = 1;   /* window opens at tx END, below */
        } else {
            g_bc_close_due = 0;
        }
        pkt_n = data_encode(bc_reserved(), payload, BC_FRAME, blocks);
        return phy_build_stream(blocks, pkt_n, 1, PKT_TYP_BCAST, g_bc_rung,
                                BURST_STREAM_RESYNC, TX_FEC_CC);   /* public */
    }
    if (g_bc_src_off >= g_bc_src_len)
        return 0;
    while (nf < grp && g_bc_src_off < g_bc_src_len) {
        int take = first ? cap0 : cap;
        int flags = first ? BC_SYNC : 0;
        if (take > g_bc_src_len - g_bc_src_off)
            take = g_bc_src_len - g_bc_src_off;
        if (g_bc_complete && g_bc_src_off + take >= g_bc_src_len) {
            char msg[64], *q = msg;
            flags |= BC_EOS;
            q = bc_str(q, "broadcast: last group keying now -- ");
            q = bc_num(q, g_bc_seq + 1);
            q = bc_str(q, " frame(s) sent");
            usb_modem_emit(&g_modem, UP_EVT_LOG, msg, (int)(q - msg));
        }
        memset(payload, 0, sizeof(payload));
        payload[0] = (uint8_t)(flags | (g_bc_seq & BC_SEQ_MASK));
        payload[1] = (uint8_t)take;
        if (first) {
            int gc = 0, g = grp;
            while (g > 1) { g >>= 1; gc++; }
            payload[2] = (uint8_t)((gc << 4) | g_bc_ptype_tx);
        }
        memcpy(payload + (first ? 3 : 2), g_bc_src + g_bc_src_off,
               (size_t)take);
        pkt_n = data_encode(bc_reserved(), payload, BC_FRAME,
                            blocks + (size_t)nf * (36 + 8 * BC_FRAME));
        g_bc_src_off += take;
        g_bc_seq++;
        nf++;
        first = 0;
    }
    {   /* pack the bit-arrays contiguously at the real pkt_n stride */
        int i;
        for (i = 1; i < nf; i++)
            memmove(blocks + (size_t)i * pkt_n,
                    blocks + (size_t)i * (36 + 8 * BC_FRAME),
                    (size_t)pkt_n);
    }
    {
        int n = phy_build_stream(blocks, pkt_n, nf, PKT_TYP_BCAST,
                                 g_bc_rung, BURST_STREAM_RESYNC,
                                 TX_FEC_CC);   /* public: any receiver */
        if (n > 0) {
            g_bc_block_air += (double)n / 12000.0;
            /* NOT in real time. The block/stats exchange cuts the stream,
             * keys a dataless EOB and then HOLDS the transmitter for the
             * reply window -- 8.1 s here (5.0 + 2.0*air(floor,8B)). For a
             * file that is a good trade: the pause buys a re-rung and the
             * sender was going to take minutes anyway. For speech it is an
             * 8-second silence every 45 s of talking, and the listener has
             * no way to tell it from a dead link.
             *
             * It does not ACCUMULATE -- measured: the pause queues ~253 B,
             * BC_RT then keys 4-frame groups (55.1 B/s against 31.25 B/s
             * of arriving speech, because a bigger group amortizes the
             * shared preamble) and drains it in ~11 s, well inside the
             * 45 s block period. The end-to-end delay is a sawtooth, not
             * a ramp. But a bounded 8 s stall is still a stall, and voice
             * cannot use what the pause buys: the codec rate is fixed at
             * 250 bit/s and the rung is settled by the warm-up before the
             * operator speaks, not renegotiated mid-utterance. */
            if (g_bc_block_air >= g_bc_block_len && !g_bc_realtime
                && bc_peer_stats()
                && !(g_bc_complete && g_bc_src_off >= g_bc_src_len))
                g_bc_eob_due = 1;   /* cut here; EOS ends the last block */
        }
        return n;
    }
}

/* one decoded (or failed) event on receiver m: the broadcast walk.
 * Returns 1 if the event was broadcast traffic (consumed). */
static void bc_emit_stats(void)
{
    uint8_t st[7];
    int16_t q8 = (int16_t)(g_bc_last_snr * 256.0);
    st[0] = (uint8_t)(BC_EOS | (g_bc_ptype >= 0 ? g_bc_ptype : 0x0F));
    st[1] = (uint8_t)(g_bc_frames & 0xFF);
    st[2] = (uint8_t)(g_bc_frames >> 8);
    st[3] = (uint8_t)(g_bc_lost & 0xFF);
    st[4] = (uint8_t)(g_bc_lost >> 8);
    st[5] = (uint8_t)(q8 & 0xFF);
    st[6] = (uint8_t)((q8 >> 8) & 0xFF);
    usb_modem_emit(&g_modem, UP_EVT_BCAST, st, 7);
    g_bc_frames = g_bc_lost = 0;
    g_bc_last_seq = -1;
}

static int bc_advance(int m, const rxs_event_t *ev)
{
    if (ev->type == -3 && ev->hdr.typ == PKT_TYP_BCAST && g_bc_left[m] > 0) {
        /* failed block mid-group: deterministic offsets, step over it --
         * but a lost EOS leaves nothing to stop on, so bound the chase */
        g_bc_left[m]--;
        g_bc_lost++;
        g_beacon.bc_rx_lost++;
        g_bc_rx_last_ms = g_ms ? g_ms : 1;
        g_bc_hold_s = BC_RX_HOLD_MODE_S[m];
        if (++g_bc_miss[m] >= BC_MAX_MISS)
            g_bc_left[m] = 0;
        if (g_bc_left[m] > 0
            && !rxs_continue_burst(g_rxs[m], BURST_STREAM_RESYNC))
            g_bc_left[m] = 0;
        return 1;
    }
    if (ev->type != 1 || ev->hdr.typ != PKT_TYP_BCAST)
        return 0;
    {
        const uint8_t *b = ev->bits;
        int plen = (ev->pkt_bits_n - 36) / 8;
        int j, v, flags, seq, dlen, head = 2;
        uint8_t out[1 + BC_FRAME];
        int nb = 0;

        {   /* reserved: the sender and the named stats responder */
            uint32_t r = 0;
            for (j = 0; j < 20; j++)
                r = (r << 1) | (b[j] & 1);
            g_bc_rx_src = (int)((r >> 12) & 0xFF);
            g_bc_rx_named = (int)((r >> 4) & 0xFF);
        }
        for (j = 0, v = 0; j < 8; j++)
            v = (v << 1) | (b[20 + j] & 1);
        flags = v & ~BC_SEQ_MASK;
        seq = v & BC_SEQ_MASK;
        for (j = 0, v = 0; j < 8; j++)
            v = (v << 1) | (b[28 + j] & 1);
        dlen = v;
        if (flags & BC_SYNC) {
            int t = 0, q;
            head = 3;
            for (q = 0; q < 8; q++)
                t = (t << 1) | (b[36 + q] & 1);
            g_bc_ptype = t & 0x0F;
            g_bc_rx_group = 1 << (t >> 4);
            if (g_bc_rx_group < 1 || g_bc_rx_group > BURST_STREAM_MAX)
                g_bc_rx_group = 4;
            g_bc_left[m] = g_bc_rx_group - 1;
            g_bc_deadline[m] = g_ms + BC_WALK_DEADLINE_MS;
            if (dlen == 0 && !(flags & BC_EOS)) {
                /* the EOB marker: a dataless SYNC group. Answer with a
                 * stats frame in the window the sender is now holding
                 * open -- we declared CAP_BC_STATS, that is the deal --
                 * unless the sender named another station to answer */
                if (g_bc_rx_named == 0 || g_bc_rx_named == g_st.my_id)
                    g_bc_stat_due = 1;
            } else if (!g_bc_evt_open) {
                g_bc_evt_open = 1;
                out[nb++] = (uint8_t)(BC_SYNC | g_bc_ptype);
                out[nb++] = (uint8_t)g_bc_rx_src;   /* appended: sender */
                usb_modem_emit(&g_modem, UP_EVT_BCAST, out, nb);
            }
            nb = 0;
        } else if (g_bc_left[m] > 0) {
            g_bc_left[m]--;
        }
        if (g_bc_last_seq >= 0) {
            int gap = (seq - g_bc_last_seq - 1) & BC_SEQ_MASK;
            if (gap > 0 && gap < 32)
                g_bc_lost += gap;
        } else if (seq > 0 && seq < 32) {
            /* every stream starts at seq 0, so joining at seq N means
             * N frames are already gone -- the head loss the gap
             * arithmetic cannot see. Measured: a first-group
             * acquisition miss delivered 73267 of 73362 bytes with
             * "0 lost" reported. */
            g_bc_lost += seq;
        }
        g_bc_last_seq = seq;
        g_bc_frames++;
        g_beacon.bc_rx_frames++;
        g_bc_rx_last_ms = g_ms ? g_ms : 1;
        g_bc_hold_s = BC_RX_HOLD_MODE_S[m];
        g_bc_last_snr = ev->snr_db;
        if (dlen > plen - head)
            dlen = plen - head;
        out[nb++] = 0;                      /* flags: plain data chunk */
        for (j = 0; j < dlen; j++) {
            int bb, val = 0;
            for (bb = 0; bb < 8; bb++)
                val = (val << 1) | (b[20 + 8 * (head + j) + bb] & 1);
            out[nb++] = (uint8_t)val;
        }
        if (nb > 1)
            usb_modem_emit(&g_modem, UP_EVT_BCAST, out, nb);
        g_bc_miss[m] = 0;
        if (flags & BC_EOS)
            g_bc_left[m] = 0;               /* the stream ends HERE */
        if (g_bc_left[m] > 0
            && !rxs_continue_burst(g_rxs[m], BURST_STREAM_RESYNC))
            g_bc_left[m] = 0;
        if (flags & BC_EOS) {
            bc_emit_stats();
            g_bc_evt_open = 0;
            g_bc_last_ask = -1;
            g_bc_frames0 = g_bc_lost0 = 0;
        }
        return 1;
    }
}

/* --- carrier sense: src/csense.c + dcblock.h, scenario-tested on the
 * host (`make cstest`): boot latch, parked DC, 45-s busy hold,
 * frame/gap cycling, DC steps -- every measured failure replayed.
 * g_cs itself is declared beside g_dcb at the top: the ISR uses both. */


/* --- the board LED (PA1) ---------------------------------------------
 *
 * One pin says what the station is doing, and the priority is what
 * matters most from across the room -- who is keying:
 *
 *   transmitting   10 Hz    our carrier is on the wire
 *   receiving       2 Hz    a burst/broadcast walk is live, carrier
 *                           sense reads busy, or a frame decoded in
 *                           the last half second
 *   host attached  solid    a console has spoken to the modem
 *   otherwise        off    powered and running, but nobody is home
 *
 * The blink phase is derived from g_ms rather than kept in a counter,
 * so a state change takes effect on the next millisecond and nothing
 * can drift. Carrier sense is NOT polled for this: cs_busy() carries
 * the floor tracker with it and is deliberately called once per
 * millisecond from one place only (see the tx gate), so the LED reads
 * that call's verdict rather than adding a second caller.
 *
 * PA1 was found with `make run-led` (bench/led_test.c). It is the pin
 * this board holds high against an internal pull-down; PA0, the
 * obvious first guess, floats and is connected to nothing. If the
 * solid states come out dark, the LED is wired to VDD: build with
 * -DLED_ACTIVE_LOW=1. */
enum { LED_ST_OFF = 0, LED_ST_HOST, LED_ST_RX, LED_ST_TX };

static int g_cs_busy_seen;     /* last verdict from the tx gate's call */
static uint32_t g_led_rx_ms;   /* g_ms of the last decoded frame */
static int g_host_seen;        /* a host program has talked to us */
static int g_rx_open;          /* receivers listening, else IDLE (see
                                * rx_state_tick) */
static uint32_t g_host_last_ms; /* g_ms of the last host command */
static uint32_t g_host_cmds_seen;
static uint32_t g_host_disc_seen;
/* A console that closes does not unmount anything -- the cable is
 * still in and TinyUSB still says mounted -- so "attached" has to be
 * kept alive by traffic. Both consoles ping once a second; three
 * missed beats and the indication goes down. A console that closes
 * NORMALLY (quit, EOF, Ctrl-C) says so with UP_CMD_DISCONNECT and the
 * indication goes down at once; the timeout remains for the crash and
 * the pulled cable. */
#define HOST_ALIVE_MS 3000u

static void led_tick(void)
{
    uint32_t half;
    int st;

    if (g_tx_on) {
        st = LED_ST_TX;
    } else if ((g_burst_left[0] | g_burst_left[1] | g_burst_left[2]
                | g_bc_left[0] | g_bc_left[1] | g_bc_left[2]) != 0
               || (g_rx_open && g_cs_busy_seen)   /* idle hears nothing */
               || (g_led_rx_ms
                   && (uint32_t)(g_ms - g_led_rx_ms) < 500u)) {
        st = LED_ST_RX;
    } else {
        st = g_host_seen ? LED_ST_HOST : LED_ST_OFF;
    }
    g_beacon.led = (uint32_t)st;

    switch (st) {
    case LED_ST_TX:
        half = 50u;                      /* 10 Hz */
        break;
    case LED_ST_RX:
        half = 250u;                     /* 2 Hz */
        break;
    case LED_ST_HOST:
        led_set(1);
        return;
    default:
        led_set(0);
        return;
    }
    led_set((int)((g_ms / half) & 1u));
}

/* --- receivers, one per mode over the shared raw ring ----------------
 *
 * Which modes to listen for is a CPU BUDGET, not a free choice. Each
 * open receiver runs its own detector over every sample, and the
 * EXTREME one is much the most expensive (its detection window is 64x
 * a NORMAL symbol). demoapp opens all three because a workstation can
 * afford to; this part measurably cannot -- see the header of
 * follow_rung(). Bit 0 NORMAL, bit 1 ROBUST, bit 2 EXTREME.
 *
 * All of them are OPENED; which are ACTIVE follows the negotiated rung
 * (see follow_rung). A muted instance still consumes every sample --
 * it has to, the raw ring is shared and indexed by abs_n -- but skips
 * the per-block detection, which is where the cost is. */
#ifndef OFDM_RX_MODES
#define OFDM_RX_MODES 0x7
#endif
/* Seconds of silence after which the mode we last heard the peer on
 * stops being evidence of anything. Above the ladder's own staleness
 * decay, so the request has already fallen back to EXTREME by then. */
#define RX_MODE_STALE_S 120.0

/* Listen where the peer is actually going to transmit.
 *
 * The peer transmits at the rung WE asked it for -- ctl.my_req, the
 * inbound half of the link control word -- so that is the mode to
 * listen for. Two more are kept active alongside it, and both matter:
 *
 *   EXTREME, always. It is rung 0, so it is the bootstrap; it is where
 *   the ladder decays to after RX_STALE_S of silence; and it is what a
 *   peer that cannot hear us falls back to. Muting it would make the
 *   link undiscoverable and unrecoverable exactly when recovery is
 *   needed.
 *
 *   The mode we LAST decoded on. my_req is a request, not an
 *   observation: the peer only moves once it has received it, so
 *   between our raising the request and the peer acting on it, the peer
 *   is still transmitting at the old mode. Dropping that mode the
 *   instant we ask for a different one makes us deaf for exactly the
 *   exchange that would have confirmed the change -- we would time out,
 *   the request would decay, and the link would oscillate. Keeping it
 *   until the peer actually moves (or until it goes stale) costs one
 *   muted-to-active detector during the handover and nothing after.
 *
 * In the settled bootstrap state -- my_req 0, last decode EXTREME --
 * this is a single active detector, which is what makes the whole thing
 * fit real time on this part. */
static int g_last_rx_mode = -1;
static double g_last_rx_t = -1e9;

/* --- BROADCAST PTT HOLD (`config bc_hold`, UP_CFG_BC_HOLD) -----------
 *
 * A broadcast went out one KEYING per group: each paid the PTT lead, the
 * far radio's squelch opening and a fresh acquisition, and for speech --
 * real-time groups of one or two frames every second -- that is most of
 * the air. Held, a stream keeps the transmitter keyed between its groups
 * on MID-RAIL SILENCE fed by the main loop, and the next group follows
 * with no lead of its own. Feeding the silence from the main loop rather
 * than letting the ISR idle on an empty FIFO keeps the starved-DAC PTT
 * watchdog meaningful: if the firmware stops, the FIFO runs dry and the
 * pin still drops after 1 s.
 *
 * Released -- the FIFO drains into the normal end of transmission --
 * when the stream is done, when an EOB opens a block-stats reply window
 * (the peer must be able to answer), after BC_HOLD_IDLE_MS with nothing
 * to send (a host that stopped feeding), after BC_HOLD_MAX_MS of
 * continuous carrier, and when the host goes. The ceiling is for the
 * PEER: every carrier-sense time constant must exceed the longest
 * transmission (its FM noise squelch rebases a quieting held 90 s as a
 * closed squelch). The yield between groups -- the carrier-sense gate a
 * held stream skips -- is what the ceiling gives back. */
#define BC_HOLD_IDLE_MS 4000u
#define BC_HOLD_MAX_MS 40000u

/* the keying gate's own test: is a broadcast group ready to go out? */
static int bc_group_ready(void)
{
    return !g_bc_waiting && !g_bc_stat_wait
           && (g_bc_close_due || g_bc_eob_due
               || g_bc_src_off < g_bc_src_len)
           /* while chunks are still arriving, only key a FULL group -- a
            * starved tail group would go out without EOS and the true
            * last frame must carry it. Real time waives this
            * deliberately: the stream is still closed by its own last
            * chunk, so EOS still lands on a real frame. */
           && (g_bc_close_due || g_bc_complete || g_bc_realtime
               || g_bc_src_len - g_bc_src_off
                      >= BC_GROUP * (BC_FRAME - 2));
}

static int bc_hold_wanted(void)
{
    if (!g_bc_hold || !g_rx_open || g_bc_stat_arm || g_bc_waiting
        || g_bc_stat_wait)
        return 0;
    if (g_bc_complete && g_bc_src_off >= g_bc_src_len && !g_bc_close_due
        && !g_bc_eob_due)
        return 0;                         /* the stream is done */
    if ((uint32_t)(g_ms - g_bc_hold_t0) >= BC_HOLD_MAX_MS)
        return 0;
    if (g_bc_hold_idle
        && (uint32_t)(g_ms - g_bc_hold_idle) >= BC_HOLD_IDLE_MS)
        return 0;
    return 1;
}

/* top the DAC FIFO up with mid-rail (sample 0 maps to DAC 2048) */
static void tx_silence(void)
{
    while ((uint32_t)(g_txf_w - g_txf_r) < TXF_N - 256u) {
        g_txf[g_txf_w & (TXF_N - 1)] = 0;
        __asm volatile ("" ::: "memory");   /* sample before index */
        g_txf_w++;
    }
}

/* --- RECEIVE STATE: IDLE unless a host program is attached -----------
 *
 * The board works for a host. With no host attached it is IDLE (beacon
 * rx_state): every receiver is MUTED -- no detector runs, so input noise
 * cannot start a frame or block the main loop in a commit, and nothing
 * is decoded or ACKED -- and it TRANSMITS NOTHING. Acking with nobody
 * behind the board was worse than silence: the message waited in the
 * 4 kB USB queue for a reader that was not there and was lost, while its
 * sender believed it delivered. Idle, the peer's frames go unanswered
 * and its sender times out and reports the drop (ST_MAX_TRIES).
 *
 * RECEIVING starts at the host's first command -- every console and
 * host tool pings once a second -- and ends at once on its goodbye
 * (UP_CMD_DISCONNECT), or RX_HOST_GONE_MS after the last command for a
 * crash or a pulled cable. That is longer than the LED's HOST_ALIVE_MS
 * on purpose: the main loop blocks up to ~2.3 s in one commit and the
 * pings queued behind it then arrive together, and a liveness glitch
 * must not reset a board in the middle of a frame.
 *
 * Leaving RECEIVING is a RESET of the transfer state, not a pause: the
 * station drops every queued and in-flight message and every reply it
 * owes (station_drop_traffic), the broadcast source, hold, block-stats
 * window and owed stats reply go too, and walks end. The first version
 * kept the board RECEIVING until its own traffic finished instead, and
 * the stand showed what that means to an operator: a console that quit
 * with a message unacked left the board keying it -- into the NEXT
 * session, which had sent nothing ("send without any message"). A frame
 * on the air is cut (below). The link identity (sequence numbers,
 * ladder, peer record) stays: the peer still tracks it. */
#define RX_HOST_GONE_MS 10000u
static uint32_t g_rx_opens;    /* IDLE -> RECEIVING transitions */
static uint32_t g_rx_resets;   /* RECEIVING -> IDLE, each one a reset */
static uint32_t g_rx_dropped;  /* messages those resets dropped */

static void rx_state_tick(void)
{
    int host = tud_mounted() && g_host_last_ms
               && (uint32_t)(g_ms - g_host_last_ms) < RX_HOST_GONE_MS;
    int i;

    if (host && !g_rx_open)
        g_rx_opens++;
    if (!host && g_rx_open) {
        g_rx_resets++;
        g_rx_dropped += (uint32_t)station_drop_traffic(&g_st);
        /* a broadcast stops keying. One that already put groups on the
         * air without its EOS stays "incomplete", so the NEXT bcast
         * closes it on the air first (bc_cmd's g_bc_close_due) -- the
         * receivers' sinks must not take the stale tail */
        g_bc_complete = !(g_bc_close_due
                          || (g_bc_seq > 0
                              && (!g_bc_complete
                                  || g_bc_src_off < g_bc_src_len)));
        g_bc_src_len = g_bc_src_off = 0;
        g_bc_close_due = g_bc_eob_due = 0;
        g_bc_waiting = 0;
        g_bc_stat_wait = 0;
        g_bc_stat_arm = 0;
        g_bc_stat_due = 0;
        g_bc_starve_ms = 0;
        /* a walk holds the transmitter and pins its mode active, and a
         * muted receiver will never finish one */
        for (i = 0; i < 3; i++)
            g_burst_left[i] = g_bc_left[i] = 0;
        /* and the frame on the air is CUT: an EXTREME frame runs up to
         * 45 s, which is 45 s of keying for a host that has gone.
         * Closing the generator is race-free -- the ISR only drains the
         * DAC FIFO (<= TXF_N samples, 0.17 s, after any PTT lead) and the
         * normal end-of-frame path then drops PTT and parks the DAC.
         * The peer sees a truncated frame and fails its CRC. */
        if (g_tx_on && tx_src_live()) {
            g_tx_cut = 1;
            tx_src_close();
        }
        g_bc_holding = 0;   /* and no silence after it */
        /* a queued beacon goes with the traffic, and so does activity
         * not yet identified: IDLE keys nothing, and the next session
         * must not open with a stale ID */
        g_ident_req = -1;
        ident_forget_activity(&g_modem.ident);
    }
    g_rx_open = host;
}

static void follow_rung(double now)
{
    int want = 1 << (int)MODE_EXTREME;
    int i, req = g_st.ctl.my_req;

    if (req < 0)
        req = 0;
    want |= 1 << (int)ladder_mode(req);
    if (g_last_rx_mode >= 0 && now - g_last_rx_t < RX_MODE_STALE_S)
        want |= 1 << g_last_rx_mode;
    /* Addressed: a peer we are NOT talking to calls at the rung it holds
     * for us, which is our stored request for it. Listen there too --
     * but only within the part's budget of two detectors outside a walk
     * (three cost the receiver its real-time margin). Reads the stored
     * request: ctl_rx_request mutates and is never called on an
     * inactive entry. */
    if (g_st.my_id)
        for (i = 0; i < ST_PEERS; i++) {
            const st_link_t *pl = &g_st.peers[i];
            int bit, nb2, w;
            if (!pl->id || i == g_st.ai || pl->heard_t < 0.0
                || now - pl->heard_t >= RX_MODE_STALE_S)
                continue;
            bit = 1 << (int)ladder_mode(pl->ctl.my_req < 0 ? 0
                                                           : pl->ctl.my_req);
            for (nb2 = 0, w = want | bit; w; w &= w - 1)
                nb2++;
            if (nb2 <= 2)
                want |= bit;
        }
    /* A receiver walking a burst is not running the preamble detector,
     * and muting rearms the search -- so muting one mid-burst would
     * throw away the rest of the transfer. Hold it until the walk
     * ends, which it always does (ack-request bit, or the
     * consecutive-failure bound). */
    for (i = 0; i < 3; i++)
        if (g_burst_left[i] > 0 || g_bc_left[i] > 0)
            want |= 1 << i;
    /* A broadcast SENDER awaiting stats must be listening on the mode
     * it broadcasts in -- follow_rung otherwise knows nothing about
     * broadcast, and the stand measured the consequence: the sender's
     * mask read EXTREME-only mid-NORMAL-broadcast, and every stats
     * reply the receiver keyed was physically undecodable. */
    if (g_bc_src_off < g_bc_src_len || g_bc_stat_wait || g_bc_eob_due
        || (g_tx_on && g_tx_is_bc))
        want |= 1 << (int)ladder_mode(g_bc_rung);
    if (!g_rx_open)
        want = 0;      /* IDLE: no host, nothing of ours in flight */

    if ((uint32_t)want != g_beacon.rx_active_mask)
        g_beacon.follow_changes++;
    g_beacon.rx_active_mask = (uint32_t)want;
    g_beacon.my_req = (uint32_t)req;
    for (i = 0; i < 3; i++)
        if (g_rxs[i])
            rxs_set_active(g_rxs[i], (want >> i) & 1);
}

/* --- RECEIVE AUDIO TAP (`config audio_tap <N>`, UP_CFG_AUDIO_TAP) -----
 *
 * The capture FIFO streamed to the host as EVT_AUDIO (design, payload and
 * timeline in audtap.h). Off by default. The tap reads g_cap through its
 * own index, so the receivers never notice it.
 *
 * It YIELDS: a frame is staged only while the USB ring keeps room for the
 * largest delivered message plus a status frame. A message that finds no
 * room is lost -- usb_modem_tick does not retry -- so the tap must never
 * be the reason. Waiting costs the tap nothing, since its samples stay in
 * the ring until the ISR laps them. */
#define TAP_FRAME UP_FRAME_LEN(AUDTAP_HDR + 2 * AUDTAP_MAX)
#define TAP_ROOM (UM_TXQ - UP_FRAME_LEN(1 + ST_MSG_MAX) \
                  - UP_FRAME_LEN(1)   /* its UP_EVT_MSG_FROM */ \
                  - UP_FRAME_LEN(UP_STATUS_LEN))
typedef char tap_room_fits_a_frame[(TAP_ROOM >= TAP_FRAME) ? 1 : -1];
static volatile int g_audio_tap;
static audtap_t g_tap;

static int tap_room(void *ctx)
{
    (void)ctx;
    return g_modem.txq_len + TAP_FRAME <= TAP_ROOM;
}

static void tap_emit(void *ctx, const uint8_t *p, int len)
{
    (void)ctx;
    usb_modem_emit(&g_modem, UP_EVT_AUDIO, p, len);
}

static void tap_poll(void)
{
    uint32_t w = g_cap_w;               /* the index BEFORE the seams */
    uint32_t seams = g_seam_n;
    (void)audtap_poll(&g_tap, g_audio_tap, w, seams, tap_room, tap_emit, 0);
}

int main(void)
{
    static uint8_t in[64], out[64];
    static uint8_t air_dummy[64];     /* build() never writes; see header */
    static const uint8_t *const UID = (const uint8_t *)0x1FF1E800u;
    station_phy_t phy;
    double t, last_status = 0.0;
    uint32_t slow = 0;
    int i, n;

    memset((void *)&g_beacon, 0, sizeof(g_beacon));
    g_beacon.magic = BEACON_MAGIC;
    g_beacon.stage = ST_ENTER;
    /* PTT before anything else: PB14 floats (analog) out of reset, and
     * a radio's PTT driver should see the released level as early as
     * the firmware can give it one */
    ptt_init(&g_ptt);
    ptt_config(&g_ptt, DEF_PTT_LEAD_MS, DEF_PTT_TAIL_MS);
    ptt_pin_init();

    SYST_RVR = 400000u - 1u;
    SYST_CVR = 0;
    SYST_CSR = 7u;

    g_beacon.stage = ST_SUPPLY;
    while (!ofdm_usb_bsp_supply_ready())
        ;
    ofdm_usb_bsp_init(0);

    g_beacon.stage = ST_ANALOG;
    RCC_AHB4ENR |= (1u << 0);         /* GPIOA: PA4/PA5/PA6 stay analog */
    led_init();                       /* PA1, same port, dark until a
                                       * host attaches */
    mic_atten_init();                 /* PA3 LOW: mic level */
    dac_init();
    dcblock_init(&g_dcb);
    cs_init(&g_cs);
    g_beacon.adc_ready = (uint32_t)adc_init();
    /* after adc_init: the ADC kernel-clock select is common to all
     * three converters and adc_init owns it (src/temp.h) */
    temp_init();
    ADC_CR |= (1u << 2);              /* prime the first conversion */
    tim6_init();

    g_beacon.stage = ST_RXS;
    g_beacon.rxs_ready = 1u;
    if (OFDM_RX_MODES & 1) {
        g_rxs[0] = rxs_open(MODE_NORMAL, 0);
        if (!g_rxs[0]) g_beacon.rxs_ready = 0u;
    }
    if (OFDM_RX_MODES & 2) {
        g_rxs[1] = rxs_open(MODE_ROBUST, 0);
        if (!g_rxs[1]) g_beacon.rxs_ready = 0u;
    }
    if (OFDM_RX_MODES & 4) {
        g_rxs[2] = rxs_open(MODE_EXTREME, 0);
        if (!g_rxs[2]) g_beacon.rxs_ready = 0u;
    }

    memset(&phy, 0, sizeof(phy));
    phy.build = phy_build;
    phy.receive = phy_recv_unused;
    phy.build_burst = phy_build_burst;
    /* receive_burst stays NULL BY DESIGN, not for want of an
     * implementation: the station only reaches it from phy.receive(),
     * the frame-at-once path that is handed a whole recording, and this
     * firmware never has one. Streamed reception is done where it
     * belongs for a streaming receiver -- burst_advance() above. */
    station_init(&g_st, &phy, 0x5EEDu);
    /* Streamed windows need BOTH of these, and setting only the second
     * gets you nothing: burst ARQ itself is gated on burst_window >= 2
     * (station.c), and a station left at the default runs legacy
     * stop-and-wait, so burst_stream never comes into play. Measured
     * with burst_stream alone: a 6-part file crossed the wire correctly
     * in 68 per-frame transmissions with burst_starts still 0.
     *
     * The host can still turn streaming off with UP_CFG_BURST_STREAM or
     * resize the window with UP_CFG_BURST_WINDOW, and the station falls
     * back by itself if a peer turns out not to follow a stream
     * (ST_SOFF_NOACK). */
    /* Burst windows and streamed windows: ON. They were shipped OFF
     * when every streamed transfer died, and the post-mortem found
     * three real causes, none of them the burst machinery itself:
     * MAX_LLRS=1024 overflowing g_d64 on any frag_size >= 100 (host
     * repro: 0/3 blocks at 1024, 3/3 at the default), carrier sense
     * dead since its ISR hook was never actually inserted, and the
     * station answering block 0's ack request over the peer's live
     * stream (fixed by the walk hold below). With all three fixed the
     * same 1200-byte file crosses byte-exact in ~21 s streamed against
     * ~2 min per-frame, one 8-block stream acking 8 of 11 frags at
     * once. The fallbacks (bitmap ack, ST_SOFF_*) remain for peers and
     * channels that cannot stream.
     *
     * Selective-repeat windows with a bitmap ack: ON. Streaming a whole
     * window behind ONE preamble: OFF, and measured rather than
     * assumed. The transmit half works -- BURST_STREAM reports 8 blocks
     * in one 116448-sample transmission and tx_short confirms every
     * promised sample reached the DAC -- and the receiver detects the
     * stream marker and arms the continuation (burst_starts 2,
     * burst_refused 0). But every continued block then fails to decode
     * (burst_blocks 0, all misses type -3), with the samples present
     * (ring_miss 0) and no capture overrun. Ruled out by measurement:
     * truncated transmit, ring overwrite, arming refusal, the resync
     * step-over (identical with BURST_STREAM_RESYNC 0), and the rung
     * floor (the stream ran at rung 6, NORMAL, above BURST_MIN_RUNG).
     *
     * The one thing this stand has that demoapp does not is two
     * INDEPENDENT sample clocks, and rxs_continue_burst says in its own
     * comment that it does not re-lock on the resync ZC, being "benign
     * ... because an open-loop NORMAL stream was measured to hold far
     * longer than any burst lasts" -- measured where both ends share
     * one clock. That is consistent with what is seen but is NOT
     * demonstrated here, so it is written down as the open question,
     * not as the answer.
     *
     * Left off because the cost is real: the station spends two windows
     * failing, takes the timeouts, and drags the rung down before
     * ST_SOFF_TIMEOUT puts it back on per-frame bursts -- which deliver
     * the file byte-exact. `config burst_stream 1` from the console
     * turns it on for further work.
     *
     * The WINDOW went back to the default for a separate and more
     * serious reason. burst_window = 8 works while the rung holds, and
     * acked 8 of 11 fragments in one bitmap. But frag_size is fixed at
     * engage and uniform for the whole transfer, so when the rung
     * collapses mid-transfer the station keeps sending fragments sized
     * for the rung it engaged at: measured, one transmission of
     * 2693120 samples -- 224 SECONDS of air -- after a window engaged
     * at rung 12 and the link fell back to EXTREME. Nothing recovers
     * from that inside a transfer: the peer cannot reply for four
     * minutes, timers expire, and the transfer stalls having delivered
     * one part. Without the window the same file crossed byte-exact.
     *
     * (That 224-second-frame hazard -- frag_size fixed at engage, rung
     * collapsing mid-transfer -- was itself a symptom: the collapse was
     * driven by the failures above poisoning the controller.) */
    g_st.burst_window = BURST_STREAM_MAX;
    g_st.burst_stream = 1;
    usb_modem_init(&g_modem, &g_st, UID, 0x0200,
                   UP_CAP_LDPC | UP_CAP_EXT_FRAMES | UP_CAP_BCAST
                   | UP_CAP_AUDIO_TAP | UP_CAP_BEACON);
    chanimp_init(&g_chan, ((uint32_t)UID[0] << 24) ^ ((uint32_t)UID[5] << 8) ^ UID[11]);
    g_modem.chan = &g_chan;
    g_modem.ptt = &g_ptt;      /* config ptt_lead / ptt_tail */
    g_modem.rx_input = &g_rx_input;  /* config rx_input */
    g_modem.mic_boost = &g_mic_boost; /* config mic_boost */
    g_modem.mic_gain = &g_mic_gain;   /* config mic_gain */
    g_modem.chirp_req = &g_chirp_req; /* config chirp <ms>: one sweep */
    g_modem.chirp_lo = &g_chirp_lo;
    g_modem.chirp_hi = &g_chirp_hi;
    g_modem.audio_tap = &g_audio_tap; /* config audio_tap <N>: stream rx */
    g_modem.rx_gate = &g_rx_gate;
    g_modem.bc_hold = &g_bc_hold;     /* config rx_gate 0/1 */
    audtap_init(&g_tap, g_cap, CAP_N, g_seam, SEAM_N);
    g_st.diag_cb = usb_modem_diag;
    g_st.diag_ctx = &g_modem;
    g_modem.bcast_cb = bc_cmd;
    g_modem.bcast_ctx = 0;
    g_modem.beacon_cb = ident_cmd;
    g_modem.beacon_ctx = 0;

    tusb_init();
    NVIC_IPR[IRQ_OTG_FS] = 0x80;
    NVIC_ISER[IRQ_OTG_FS >> 5] = 1u << (IRQ_OTG_FS & 31);
    g_beacon.stage = ST_TUSB;

    for (;;) {
        tud_task();
        g_beacon.loops++;
        g_beacon.stage = tud_mounted() ? ST_MOUNTED : ST_LOOP;
        g_beacon.mounted = tud_mounted() ? 1u : 0u;
        g_beacon.ms = g_ms;
        t = now_s();

        if (tud_vendor_available()) {
            uint32_t k = tud_vendor_read(in, sizeof(in));
            g_beacon.rx_bytes += k;
            usb_modem_rx(&g_modem, in, (int)k);
        }
        if (g_mic_boost != g_mic_applied) {     /* config mic_boost */
            g_mic_applied = g_mic_boost;
            mic_atten_apply(g_mic_applied);
        }
        if (g_mic_gain != g_mic_gain_applied) { /* config mic_gain */
            /* 10^(-1/20) in Q15 = 29205.6, applied once per dB: no libm
             * in the image for one conversion. Error < 0.01 dB at -40. */
            int32_t q = 32768, i;
            g_mic_gain_applied = g_mic_gain;
            for (i = 0; i < -g_mic_gain_applied; i++)
                q = (int32_t)(((int64_t)q * 29206 + 16384) >> 15);
            g_mic_q15 = q;
        }

        /* ---- transmit: keep the DAC FIFO fed ---- */
        if (g_txs) {
            tx_fill(256);
            if (txs_faulted())
                g_beacon.tx_faults++;
        } else if (g_chirp_on) {
            tx_fill(256);
        }
        /* ---- a HELD broadcast between its groups (PTT HOLD) ---- */
        if (g_tx_on && g_tx_is_bc && g_bc_holding && !tx_src_live()) {
            if (!g_bc_hold_idle) {
                /* the group just ended: judge it here, the end of
                 * transmission will not see it */
                g_beacon.tx_last_pulled = (uint32_t)g_tx_pulled;
                g_beacon.tx_last_total = (uint32_t)g_tx_total;
                if (g_tx_pulled != g_tx_total && !g_tx_cut && !g_tx_checked)
                    g_beacon.tx_short++;
                g_tx_checked = 1;
                g_bc_hold_idle = g_ms ? g_ms : 1;
            }
            if (!bc_hold_wanted()) {
                g_bc_holding = 0;   /* drain: the normal end follows */
            } else if (bc_group_ready() && bc_open_group() > 0 && g_txs) {
                g_bc_hold_idle = 0;
                g_beacon.tx_frames++;
                g_beacon.bc_tx_groups++;
                g_beacon.bc_tx_ms = g_ms;
                g_bc_held++;
                tx_fill(256);       /* straight after what is queued */
            } else {
                tx_silence();
            }
        }
        if (g_chirp_req > 0 && !g_tx_on && !tx_src_live()) {
            /* `config chirp <ms>`: key one test sweep when the
             * transmitter is idle. Counted as a transmission (it keys
             * PTT, so ptt_keyups and tx_frames stay equal) but NOT a
             * station frame -- its end must not reach
             * station_on_tx_end, which would arm a reply timer. */
            int ms = g_chirp_req;
            char msg[64], *q = msg;
            uint32_t ki = g_beacon.keyups & 3u;
            g_chirp_req = 0;
            g_tx_total = chirp_start(ms);
            g_tx_pulled = 0;
            tx_begin();     /* FIFO, chanimp, PTT tail */
            tx_fill(0);
            g_cap_r = g_cap_w;
            g_beacon.keyup_ms[ki] = g_ms;
            g_beacon.keyup_cs[ki] = g_cs.mean;
            g_beacon.keyup_floor[ki] = (uint32_t)g_cs.floor_;
            g_beacon.keyups++;
            tx_key_up();    /* PTT, then g_tx_on */
            g_tx_is_test = 1;
            g_beacon.tx_frames++;
            q = bc_str(q, "chirp: ");
            q = bc_num(q, g_tx_total / 12);
            q = bc_str(q, " ms, ");
            q = bc_num(q, g_chirp_f1);
            q = bc_str(q, "-");
            q = bc_num(q, g_chirp_f2);
            q = bc_str(q, " Hz linear, mic_gain ");
            q = bc_num(q, g_mic_gain);
            usb_modem_emit(&g_modem, UP_EVT_LOG, msg, (int)(q - msg));
        }
        if (g_tx_on && !tx_src_live() && g_txf_r == g_txf_w) {
            /* every generated sample has left the DAC.
             *
             * phy.build reported g_tx_total to the station WITHOUT
             * rendering it, so nothing else would notice if the
             * generator then produced a different number of samples --
             * the station would believe it transmitted a frame the air
             * never carried. Check it here, where both numbers exist. */
            g_beacon.tx_last_pulled = (uint32_t)g_tx_pulled;
            g_beacon.tx_last_total = (uint32_t)g_tx_total;
            if (g_tx_pulled != g_tx_total && !g_tx_cut && !g_tx_checked)
                g_beacon.tx_short++;
            g_tx_checked = 1;
            g_bc_holding = 0;
            g_tx_on = 0;
            ptt_key_down(&g_ptt);         /* the last sample is out */
            /* Park the DAC at MID-RAIL. The tick only writes the DAC
             * while transmitting, so without this the pin HOLDS the
             * frame's last sample -- anywhere within +-0.9 V -- until
             * the next transmission. The receiver never noticed (bin 0
             * is unused; decoding is DC-blind), but the peer's carrier
             * sense reads mean SQUARE, and a parked DAC 0.83 V off
             * mid-rail puts a constant 2.7e8 on the peer's cs: its
             * floor glues to it, its busy logic lives on a cliff, and
             * the level changes with every frame's final sample --
             * which is why the stand's failures wandered like a loose
             * wire and healed when a frame happened to end near zero.
             * Measured: quiet cs 8.6e4 after a fresh boot (DAC at
             * dac_init's mid-rail), 2.75e8 after the first frame. */
            DAC_OUT(2048);
            g_cap_r = g_cap_w;            /* drop what leaked in */
            {
                /* REARM every active receiver: the capture stream they
                 * see stitches pre-transmission samples to post, and
                 * the detectors false-lock on the seam -- then the
                 * rearm skip blinds them for the seconds that follow.
                 * Chat never noticed (its replies arrive late enough);
                 * the broadcast stats reply arrives in 1-4 s and was
                 * lost two times in three to exactly this (measured:
                 * 22 garbage-header NORMAL events in one run, B's
                 * keyed replies at :06 and :31 never decoded).
                 * Toggling active is the sanctioned rearm: "start
                 * looking from now, not from then". */
                int i3;
                for (i3 = 0; i3 < 3; i3++)
                    if (g_rxs[i3] && rxs_active(g_rxs[i3])) {
                        rxs_set_active(g_rxs[i3], 0);
                        rxs_set_active(g_rxs[i3], 1);
                    }
            }
            if (!g_tx_is_bc && !g_tx_is_test && !g_tx_is_id)
                station_on_tx_end(&g_st, t);
            if (!g_tx_is_id)   /* any keying but an ID is activity */
                ident_note_tx(&g_modem.ident, t);
            if (g_tx_is_bc && g_bc_stat_arm) {
                g_bc_stat_arm = 0;
                /* The reply always rides the NORMAL floor: size the
                 * window for the REAL chain -- the receiver's
                 * end-of-frame commit (~2 s), its keying, the ~1.9 s
                 * reply air, and OUR commit of it (~2 s). The first
                 * 6.4 s window lost the race twice by one and two
                 * seconds: B keyed at :35 against an expiry at :40,
                 * and at :56 against :02. */
                g_bc_stat_wait = g_ms
                    + (uint32_t)(5000.0
                                 + 2000.0
                                   * estimate_air_time(BURST_MIN_RUNG,
                                                       8));
            }
            g_tx_is_bc = 0;
            g_tx_is_test = 0;
            g_tx_is_id = 0;
        }

        /* ---- receive: only when not transmitting (arena, half duplex)
         *
         * One chunk per pass through the loop, not a drain: an
         * acquisition costs far more than a quiet block, and USB has to
         * stay serviced through it. The FIFO is what carries the
         * backlog, and cap_overruns says if it ever was not enough. */
        if (!g_tx_on && g_ms > 500u) {   /* let the analog path settle */
            if (g_cap_r != g_cap_w) {
                int16_t chunk[256];
                uint32_t avail = g_cap_w - g_cap_r;
                int m = avail > 256u ? 256 : (int)avail;
                int k;
                for (k = 0; k < m; k++)
                    chunk[k] = g_cap[(g_cap_r + (uint32_t)k) & (CAP_N - 1)];
                uint32_t t0 = g_ms, dt;
                /* the receive gate: was a carrier up at these samples
                 * (either of the two stamp blocks the chunk touches)? */
                int car = car_bit(g_cap_r)
                          | car_bit(g_cap_r + (uint32_t)m - 1u);
                g_cap_r += (uint32_t)m;
                g_beacon.rx_samples += (uint32_t)m;
                for (i = 0; i < 3; i++) {
                    rxs_event_t ev;
                    if (!g_rxs[i])
                        continue;
                    rxs_set_gate(g_rxs[i], g_rx_gate);
                    rxs_carrier(g_rxs[i], car);
                    if (!rxs_push(g_rxs[i], chunk, m, &ev))
                        continue;
                    g_beacon.ev_n++;
                    if (ev.type != 1)
                        g_beacon.ev_neg++;
                    g_beacon.ev_last = ((uint32_t)i << 24)
                                       | (((uint32_t)ev.type & 0xFFu) << 16)
                                       | (uint32_t)(ev.hdr.typ & 0xFF);
                    g_beacon.ev_last_ms = g_ms;
                    g_beacon.ev_cap_ovr = g_beacon.cap_overruns;
                    {
                        uint32_t k = (g_beacon.ev_n - 1u) & 7u;
                        g_beacon.ev_ring[k][0] = g_ms;
                        g_beacon.ev_ring[k][1] =
                            ((uint32_t)i << 28)
                            | (((uint32_t)ev.type & 0xFu) << 24)
                            | (((uint32_t)ev.hdr.typ & 0xFFu) << 16)
                            | (g_beacon.cap_overruns & 0xFFFFu);
                        g_beacon.ev_ring[k][2] = (uint32_t)ev.start_abs;
                    }
                    if (ev.type == 1 && ev.hdr.typ == PKT_TYP_BEACON) {
                        /* a callsign beacon: public, no link-control
                         * word, not this station's business -- to the
                         * host and nowhere else (not the walks, not the
                         * station, not g_last_rx_mode: a stranger's
                         * beacon must not steer which modes we keep) */
                        char call[BEACON_CALL_MAX + 1], qth[7];
                        int bm, br;
                        g_led_rx_ms = g_ms ? g_ms : 1;
                        if (beacon_unpack(ev.bits, call, qth, &bm) == 0) {
                            br = ladder_rung_of(i, ev.hdr.mod, ev.hdr.spd);
                            usb_modem_beacon_heard(
                                &g_modem, br < 0 ? 0xFF : br,
                                (int)(ev.snr_db * 256.0), bm, call, qth);
                        }
                        continue;
                    }
                    if (ev.type == 1 && ev.hdr.typ == PKT_TYP_BCSTAT) {
                        const uint8_t *b2 = ev.bits;
                        int j2, v2, k2, by[8];
                        if (g_st.my_id && bc_stats_dst()) {
                            uint32_t r2 = 0;
                            for (j2 = 0; j2 < 20; j2++)
                                r2 = (r2 << 1) | (b2[j2] & 1);
                            if ((int)((r2 >> 12) & 0xFF) != bc_stats_dst())
                                continue;   /* not the responder we named */
                        }
                        for (k2 = 0; k2 < 8; k2++) {
                            for (j2 = 0, v2 = 0; j2 < 8; j2++)
                                v2 = (v2 << 1)
                                     | (b2[20 + 8 * k2 + j2] & 1);
                            by[k2] = v2;
                        }
                        {
                            int ok2 = by[0] | (by[1] << 8);
                            int lost2 = by[2] | (by[3] << 8);
                            int want = by[6];
                            char msg[112], *q = msg;
                            q = bc_str(q, "broadcast stats from peer: ");
                            q = bc_num(q, ok2);
                            q = bc_str(q, " ok, ");
                            q = bc_num(q, lost2);
                            q = bc_str(q, " lost, asks rung ");
                            q = bc_num(q, want);
                            if (want >= BURST_MIN_RUNG
                                && want <= g_st.my_max_rung
                                && want != g_bc_rung
                                && g_bc_src_off < g_bc_src_len) {
                                g_bc_block_len =
                                    want < g_bc_rung
                                        ? BC_BLOCK_AIR_SHORT_S
                                        : BC_BLOCK_AIR_S;
                                g_bc_rung = want;
                                q = bc_str(q, " -- re-rung");
                            } else {
                                g_bc_block_len = BC_BLOCK_AIR_S;
                            }
                            usb_modem_emit(&g_modem, UP_EVT_LOG, msg,
                                           (int)(q - msg));
                        }
                        g_bc_stat_wait = 0;   /* window served */
                        continue;
                    }
                    /* broadcast first: BCAST frames are Data-shaped
                     * but carry no link-control word, so they must
                     * never reach the station's reassembler */
                    if (bc_advance(i, &ev))
                        continue;
                    /* every event, decoded or not, moves the burst
                     * walk on: a failed block must still be counted or
                     * the receiver steps out of phase with the sender */
                    burst_advance(i, &ev);
                    if (ev.type != 1)
                        continue;
                    g_beacon.rx_decodes++;
                    g_led_rx_ms = g_ms ? g_ms : 1;
                    g_beacon.last_snr_q8 = (int32_t)(ev.snr_db * 256.0);
                    g_last_rx_mode = i;      /* the index IS the mode */
                    g_last_rx_t = t;
                    station_on_decoded(&g_st, ev.bits, ev.pkt_bits_n,
                                       ev.snr_db,
                                       (double)ev.cfo_word * 12000.0
                                           / 4294967296.0,
                                       0, t);
                }
                dt = g_ms - t0;
                if (dt > g_beacon.push_ms_max)
                    g_beacon.push_ms_max = dt;
            }
        }

        /* ---- the station, at ~1 kHz ---- */
        if ((uint32_t)(g_ms - slow) >= 1u) {
            slow = g_ms;
            if (g_ms <= 500u)
                g_cap_r = g_cap_w;       /* discard the settling transient */
            {
                int i2;
                for (i2 = 0; i2 < 3; i2++)
                    if (g_bc_left[i2] > 0
                        && (int32_t)(g_ms - g_bc_deadline[i2]) > 0)
                        g_bc_left[i2] = 0;
            }
            if (!g_tx_on && g_ms > 1000u && g_cs.mean > g_beacon.cs_peak) {
                g_beacon.cs_peak = g_cs.mean;
                g_beacon.cs_peak_ms = g_ms;
            }
            bc_poll_link();
            if (g_bc_evt_open && g_bc_rx_last_ms
                && (uint32_t)(g_ms - g_bc_rx_last_ms)
                       > (uint32_t)(2.0 * g_bc_hold_s * 1000.0)) {
                g_bc_evt_open = 0;   /* stream died without EOS: the
                                      * next SYNC is a new start */
                g_bc_last_seq = -1;
            }
            /* The abandoned-host timeout counts from the moment the
             * SOURCE RAN DRY, never from the last chunk: at rung 8 the
             * board drains 38 B/s and a healthy host's next chunk is
             * ~27 s out -- the first version timed on chunk gaps and
             * cried "host stopped feeding" three times into a live
             * transfer, truncating and un-truncating as it went. A
             * starved transmitter with more file promised is the ONLY
             * abandoned state. */
            if (!g_bc_complete && g_bc_src_len > 0
                && g_bc_src_off >= g_bc_src_len) {
                if (!g_bc_starve_ms) {
                    g_bc_starve_ms = g_ms ? g_ms : 1;
                } else if ((uint32_t)(g_ms - g_bc_starve_ms)
                           > BC_FEED_TIMEOUT_MS) {
                    static const char m[] =
                        "broadcast: host stopped feeding -- closing the "
                        "stream truncated";
                    g_bc_complete = 1;
                    g_bc_starve_ms = 0;
                    usb_modem_emit(&g_modem, UP_EVT_LOG, m,
                                   (int)sizeof(m) - 1);
                }
            } else {
                g_bc_starve_ms = 0;
            }
            g_modem.bcast_free =
                (uint16_t)(BC_TX_CAP - (g_bc_src_len - g_bc_src_off));
            /* die temperature: one ADC3 pair a second, from the main
             * loop -- ~200 us, and never from the ISR (src/temp.h) */
            if ((int32_t)(g_ms - g_temp_next_ms) >= 0) {
                g_temp_next_ms = g_ms + 1000u;
                g_modem.temp_q8 = (int16_t)temp_read_q8();
            }
            rx_state_tick();
            follow_rung(t);
            /* the cable being plugged in is not a host: the console
             * announces itself with a command, and an unplug takes the
             * indication back down */
            if (g_modem.host_cmds != g_host_cmds_seen) {
                g_host_cmds_seen = g_modem.host_cmds;
                g_host_last_ms = g_ms ? g_ms : 1;
            }
            /* after the command check on purpose: the goodbye is itself
             * a command, and it must win over the liveness it implies */
            if (g_modem.host_disconnects != g_host_disc_seen) {
                g_host_disc_seen = g_modem.host_disconnects;
                g_host_last_ms = 0;
                g_beacon.host_disconnects++;
            }
            g_beacon.chan_samples = g_chan.samples;
            g_beacon.chan_sat = g_chan.sat;
            g_beacon.chan_snr = (uint32_t)g_chan.snr_db;
            g_beacon.ptt_keyups = g_ptt.keyups;
            g_beacon.ptt_cuts = g_ptt.cuts;
            g_beacon.ptt_lead_ms = (uint32_t)ptt_lead_ms(&g_ptt);
            g_beacon.ptt_tail_ms = (uint32_t)ptt_tail_ms(&g_ptt);
            g_beacon.ptt_last_ticks = g_ptt.last_on_ticks;
            g_beacon.rx_input = RX_INPUT_TAG
                                | (g_adc_ch == ADC_CHANNEL_ALT ? 1u : 0u);
            {
                uint32_t cl = RX_COLOUR_TAG;
                int32_t c16 = 0;
                for (i = 0; i < 3; i++)
                    if (g_rxs[i] && rxs_coloured(g_rxs[i], i == 2 ? &c16
                                                                   : 0))
                        cl |= 1u << i;
                c16 /= 4096;          /* Q16 octaves -> 1/16 octave */
                if (c16 < 0)
                    c16 = -c16;
                cl |= (uint32_t)(c16 > 255 ? 255 : c16 < 0 ? 0 : c16) << 8;
                if (g_cs.fm_open)
                    cl |= 1u << 3;
                if (g_cs.quieted)
                    cl |= 1u << 4;
                g_beacon.rx_colour = cl;
            }
            {
                int64_t gated = 0;
                for (i = 0; i < 3; i++)
                    if (g_rxs[i])
                        gated += rxs_gated(g_rxs[i]);
                g_beacon.rx_gate = RX_GATE_TAG | (g_rx_gate ? 1u : 0u)
                                   | ((g_cs.gate_word >> 30) << 1)
                                   | ((uint32_t)car_bit(g_cap_w - 1u) << 3);
                g_beacon.rx_gated = RX_GATED_TAG
                                    | (uint32_t)(gated > 0xFFFFFF ? 0xFFFFFF
                                                                  : gated);
            }
            g_beacon.rx_state = RX_STATE_TAG | (g_rx_open ? 1u : 0u)
                                | ((g_rx_opens & 0xFFu) << 1)
                                | ((g_rx_resets & 0x7Fu) << 9);
            g_beacon.bc_held = BC_HELD_TAG | (g_bc_held & 0xFFFFu);
            g_beacon.rx_dropped = RX_DROPPED_TAG
                                  | (g_rx_dropped > 0xFFFFu ? 0xFFFFu
                                                            : g_rx_dropped);
            g_host_seen = tud_mounted() && g_host_last_ms
                          && (uint32_t)(g_ms - g_host_last_ms) < HOST_ALIVE_MS;
            led_tick();
            /* expire wedged walks (peer died mid-stream: no events) */
            {
                int i2;
                for (i2 = 0; i2 < 3; i2++)
                    if (g_burst_left[i2] > 0
                        && (int32_t)(g_ms - g_burst_deadline[i2]) > 0)
                        g_burst_left[i2] = 0;
            }
            /* A receiver that KNOWS more blocks are coming must not
             * transmit over them. Measured on the stand without this:
             * block 0 of a stream carries the ack request (by design,
             * for peers that cannot stream), B's station answered it
             * ~2 s into A's 9.75 s transmission, key-up dropped B's own
             * capture, and the walk decoded noise at -30 dB -- every
             * streamed burst died this way while A's transmit counters
             * showed a clean carrier. The ack goes out when the walk
             * ends, which is exactly the contract: one ack, after every
             * block of the burst has been processed. */
            if (!g_tx_on && !g_txs
                && !(g_burst_left[0] | g_burst_left[1] | g_burst_left[2])
                && !(g_bc_left[0] | g_bc_left[1] | g_bc_left[2])) {
                int busy_now = cs_busy(&g_cs, g_ms);
                g_cs_busy_seen = busy_now;   /* the LED reads this call */
                if (!g_rx_open)
                    goto station_done;   /* IDLE transmits nothing (the
                                          * RECEIVE STATE); cs_busy above
                                          * still runs, its floor and
                                          * hiss trackers must not stall */
                /* a broadcast heard recently holds this transmitter: the
                 * train has gaps between groups, and keying into one
                 * costs the group (see BC_RX_HOLD_MODE_S) */
                if (g_bc_rx_last_ms
                    && (uint32_t)(g_ms - g_bc_rx_last_ms)
                           < (uint32_t)(g_bc_hold_s * 1000.0))
                    busy_now = 1;
                if (g_bc_stat_due && !g_tx_on && !g_txs) {
                    /* exempt from the bc-rx hold: the sender is
                     * pausing for exactly this frame */
                    uint8_t pl[8], bits[600];
                    int pn, r;
                    int bd = (g_bc_frames - g_bc_frames0)
                             + (g_bc_lost - g_bc_lost0);
                    double lf = bd > 0
                        ? (double)(g_bc_lost - g_bc_lost0) / bd : 0.0;
                    /* The DESIRED rung: SNR-derived on a clean block,
                     * but a LOSSY block anchors on our own last ask,
                     * never on the SNR -- the estimate is measured
                     * only on frames that survived, and the fading
                     * harness read +22 dB inside a -5 dB fade while
                     * 41% of the block died. Severe loss goes straight
                     * to the floor. */
                    for (r = ladder_n() - 1; r > 0; r--)
                        if (g_bc_last_snr >= ladder_sens_db(r) + 2.5)
                            break;
                    if (g_bc_last_ask >= 0) {
                        if (lf > 0.40)
                            r = BURST_MIN_RUNG;
                        else if (lf > 0.25)
                            r = g_bc_last_ask - 4;
                        else if (lf > 0.05)
                            r = g_bc_last_ask - 2;
                    }
                    if (r < 0)
                        r = 0;
                    g_bc_frames0 = g_bc_frames;
                    g_bc_lost0 = g_bc_lost;
                    g_bc_last_ask = r;
                    if (r > g_st.my_max_rung)
                        r = g_st.my_max_rung;
                    pl[0] = (uint8_t)(g_bc_frames & 0xFF);
                    pl[1] = (uint8_t)(g_bc_frames >> 8);
                    pl[2] = (uint8_t)(g_bc_lost & 0xFF);
                    pl[3] = (uint8_t)(g_bc_lost >> 8);
                    {
                        int q8 = (int)(g_bc_last_snr * 256.0);
                        pl[4] = (uint8_t)(q8 & 0xFF);
                        pl[5] = (uint8_t)((q8 >> 8) & 0xFF);
                    }
                    pl[6] = (uint8_t)r;
                    pl[7] = 0;
                    if (r < BURST_MIN_RUNG) {
                        /* A reply the window cannot fit is worse than
                         * none: the first live run keyed a 22-second
                         * EXTREME stats frame into a 5-second window,
                         * the sender resumed groups mid-reply, and the
                         * collision cost the receiver the rest of the
                         * stream (348 frames heard, 497 bytes stored
                         * of 8192). Silence is data too. */
                        g_bc_stat_due = 0;
                        goto station_done;
                    }
                    pn = data_encode(((uint32_t)(g_st.my_id & 0xFF) << 12)
                                         | ((uint32_t)(g_bc_rx_src & 0xFF)
                                            << 4), pl, 8, bits);
                    /* BCSTAT is an addressed type: its header seed names
                     * the broadcaster, so no other station decodes it */
                    packets_set_tx_addr(g_st.my_id ? g_bc_rx_src : 0);
                    {
                        /* transport at the NORMAL floor, always: BPSK
                         * 1/2 decodes at any SNR the stream itself
                         * survives, the ~1.9 s frame fits every
                         * window, and the sender is guaranteed
                         * listening on NORMAL while it broadcasts
                         * there. The DESIRED rung rides inside. */
                        int n2 = phy_build_stream(bits, pn, 1,
                                                  PKT_TYP_BCSTAT,
                                                  BURST_MIN_RUNG, 0,
                                                  TX_FEC_CC);
                        if (n2 > 0 && g_txs) {
                            tx_begin();     /* FIFO, chanimp, PTT tail */
                            tx_fill(0);
                            g_cap_r = g_cap_w;
                            tx_key_up();   /* PTT, then g_tx_on */
                            g_tx_is_bc = 1;   /* not a station frame */
                            g_beacon.tx_frames++;
                            {
                                char msg[56], *q = msg;
                                q = bc_str(q, "stats keyed: asks rung ");
                                q = bc_num(q, r);
                                usb_modem_emit(&g_modem, UP_EVT_LOG, msg,
                                               (int)(q - msg));
                            }
                        } else {
                            char msg[64], *q = msg;
                            q = bc_str(q, "stats keying REFUSED: n=");
                            q = bc_num(q, n2);
                            q = bc_str(q, " r=");
                            q = bc_num(q, r);
                            q = bc_str(q, " txs=");
                            q = bc_num(q, g_txs ? 1 : 0);
                            usb_modem_emit(&g_modem, UP_EVT_LOG, msg,
                                           (int)(q - msg));
                        }
                    }
                    g_bc_stat_due = 0;
                    goto station_done;
                }
                if (g_bc_stat_wait
                    && (int32_t)(g_ms - g_bc_stat_wait) > 0) {
                    /* No reply where one was promised IS the feedback:
                     * the EOB or the reply died in whatever is eating
                     * the stream, or the receiver's SNR fell below the
                     * NORMAL floor and it is correctly silent. Either
                     * way, down -- and re-probe on a short block. The
                     * fading harness (make bcfade) measured this rule:
                     * a -5 dB fade walked 12 -> 10 -> 8 on silence
                     * alone, and delivery rose 32% over fixed-rung. */
                    g_bc_stat_wait = 0;
                    g_bc_block_len = BC_BLOCK_AIR_SHORT_S;
                    if (g_bc_rung > BURST_MIN_RUNG
                        && g_bc_src_off < g_bc_src_len) {
                        char msg[72], *q = msg;
                        g_bc_rung -= 2;
                        if (g_bc_rung < BURST_MIN_RUNG)
                            g_bc_rung = BURST_MIN_RUNG;
                        q = bc_str(q, "broadcast: no stats reply -- "
                                      "stepping down to rung ");
                        q = bc_num(q, g_bc_rung);
                        usb_modem_emit(&g_modem, UP_EVT_LOG, msg,
                                       (int)(q - msg));
                    }
                }
                if (!busy_now && !g_bc_stat_wait
                    && (g_ident_req >= 0 || ident_due(&g_modem.ident, t))
                    && !station_owes_or_awaits(&g_st)) {
                    /* CALLSIGN BEACON. Keyed only when the LINK is
                     * between turns as well as the channel idle: no
                     * reply owed (an ack the peer is timing would wait
                     * up to 23 s behind an EXTREME beacon) and none
                     * awaited (we would key over it). So a bulk sender
                     * identifies right after a bitmap, before its next
                     * window, and a receiver right after its own ack,
                     * which the peer's carrier sense then holds for.
                     * Ahead of broadcast groups: it takes the yield
                     * between two of them. */
                    int r = g_ident_req >= 0 ? g_ident_req
                                             : g_modem.ident.rung;
                    char msg[64], *q = msg;
                    g_ident_req = -1;
                    if (ident_bits(&g_modem.ident, g_ident_bits)
                            == BEACON_BITS
                        && phy_build_stream(g_ident_bits, BEACON_BITS, 1,
                                            PKT_TYP_BEACON, r, 0,
                                            TX_FEC_CC) > 0
                        && g_txs) {
                        uint32_t ki = g_beacon.keyups & 3u;
                        tx_begin();     /* FIFO, chanimp, PTT tail */
                        tx_fill(0);
                        g_cap_r = g_cap_w;
                        g_beacon.keyup_ms[ki] = g_ms;
                        g_beacon.keyup_cs[ki] = g_cs.mean;
                        g_beacon.keyup_floor[ki] = (uint32_t)g_cs.floor_;
                        g_beacon.keyups++;
                        tx_key_up();   /* PTT, then g_tx_on */
                        g_tx_is_id = 1;
                        g_beacon.tx_frames++;
                        ident_note_id(&g_modem.ident, t);
                        q = bc_str(q, "callsign beacon keyed at rung ");
                        q = bc_num(q, r);
                        q = bc_str(q, ", ");
                        q = bc_num(q, g_tx_total / 12000);
                        q = bc_str(q, ".");
                        q = bc_num(q, (g_tx_total / 1200) % 10);
                        q = bc_str(q, " s");
                    } else {
                        g_txs = 0;   /* never leave a generator open */
                        q = bc_str(q, "callsign beacon NOT keyed");
                    }
                    usb_modem_emit(&g_modem, UP_EVT_LOG, msg,
                                   (int)(q - msg));
                    goto station_done;
                }
                if (!busy_now && bc_group_ready()) {
                    /* one GROUP per keying; the yield between groups is
                     * this very carrier-sense gate */
                    if (bc_open_group() > 0 && g_txs) {
                        uint32_t ki = g_beacon.keyups & 3u;
                        tx_begin();     /* FIFO, chanimp, PTT tail */
                        tx_fill(0);
                        g_cap_r = g_cap_w;
                        /* the same key-up record the station path
                         * keeps: a broadcast is a transmission like
                         * any other and its carrier-sense context is
                         * the first thing asked for when a peer hears
                         * nothing */
                        g_beacon.keyup_ms[ki] = g_ms;
                        g_beacon.keyup_cs[ki] = g_cs.mean;
                        g_beacon.keyup_floor[ki] = (uint32_t)g_cs.floor_;
                        g_beacon.keyups++;
                        tx_key_up();   /* PTT, then g_tx_on */
                        g_tx_is_bc = 1;
                        g_beacon.tx_frames++;
                        g_beacon.bc_tx_groups++;
                        g_beacon.bc_tx_ms = g_ms;
                        g_bc_holding = g_bc_hold;   /* PTT HOLD above */
                        g_bc_hold_t0 = g_ms;
                        g_bc_hold_idle = 0;
                    }
                }
                if (g_tx_on)
                    goto station_done;
                if (g_bc_stat_wait)
                    goto station_done;   /* WE opened this listening
                                          * window: the station keying a
                                          * leftover chat frame into it
                                          * defeats the whole exchange */
                int air = station_poll_tx(&g_st, t, busy_now,
                                          (int16_t *)air_dummy,
                                          1 << 24);
                if (air > 0 && g_txs) {
                    /* Fill the FIFO BEFORE the ISR starts draining it.
                     * Arming an empty FIFO underran it every time the
                     * carrier started -- measured 166 underruns across 3
                     * frames, ~55 per frame, i.e. once per transmission
                     * rather than a throughput problem. Each underrun
                     * puts a mid-rail sample on the air. */
                    tx_begin();     /* FIFO, chanimp, PTT tail */
                    tx_fill(0);
                    /* build() opened the generator; start the carrier.
                     * Drop what was captured before now: those samples
                     * pre-date the transmission, and feeding them after
                     * it ends would hand the receiver a stream whose
                     * time order does not match the air. */
                    g_cap_r = g_cap_w;
                    {
                        uint32_t ki = g_beacon.keyups & 3u;
                        g_beacon.keyup_ms[ki] = g_ms;
                        g_beacon.keyup_cs[ki] = g_cs.mean;
                        g_beacon.keyup_floor[ki] = (uint32_t)g_cs.floor_;
                        g_beacon.keyups++;
                    }
                    tx_key_up();   /* PTT, then g_tx_on */
                    g_beacon.tx_frames++;
                    g_beacon.last_rung = g_st.stats.last_rung;
                } else if (g_txs) {
                    /* build() opened a generator but the station did not
                     * transmit after all. Abandoning it here matters: a
                     * generator left open makes `!g_txs` false forever
                     * and the station never transmits again. */
                    g_txs = 0;
                }
            }
station_done:
            {   /* the channel for the status frame (UP_CHAN_*): our key,
                 * a frame being received, and the carrier-sense verdict
                 * the transmit gate last computed -- no second cs_busy()
                 * caller (see led_tick) */
                uint8_t ch = UP_CHAN_VALID;
                int i4;
                if (g_tx_on)
                    ch |= UP_CHAN_TX;
                if (g_rx_open && g_cs_busy_seen)
                    ch |= UP_CHAN_CARRIER;
                for (i4 = 0; i4 < 3; i4++)
                    if (g_burst_left[i4] > 0 || g_bc_left[i4] > 0
                        || rxs_locked(g_rxs[i4]))
                        ch |= UP_CHAN_RX;
                g_modem.chan_state = ch;
            }
            usb_modem_tick(&g_modem, t, t - last_status >= 0.5);
            if (t - last_status >= 0.5)
                last_status = t;
            beacon_flush();
        }

        tap_poll();
        while (tud_vendor_write_available() > 0 &&
               (n = usb_modem_poll(&g_modem, out,
                     (int)(tud_vendor_write_available() < sizeof(out)
                           ? tud_vendor_write_available() : sizeof(out)))) > 0) {
            tud_vendor_write(out, (uint32_t)n);
            tud_vendor_write_flush();
            g_beacon.tx_bytes += (uint32_t)n;
        }
    }
}
