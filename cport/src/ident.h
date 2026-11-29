/* Station identification: the callsign beacon's identity and its timer.
 *
 * Shared by the radio firmware and the demo app (like csense.c), so the
 * policy has one implementation and is tested on the host (test_ident).
 * It decides WHEN an identification is due; the caller decides whether
 * the channel and the link allow keying one now, builds the frame (the
 * article's Beacon, packets.h beacon_pack, typ 0) and reports back with
 * ident_note_id(). Every other keying of this station is reported with
 * ident_note_tx() -- that is what "active" means.
 *
 * Named "ident" in code so it never meets the firmware's JTAG status
 * record, which is also called a beacon.
 *
 * Modes (UP_CFG_BEACON_AUTO):
 *   IDENT_OFF       only on command.
 *   IDENT_ACTIVE    ham-style: a station that transmitted since its last
 *                   identification is due once `every_s` has passed since
 *                   that activity began, or once it has been quiet for
 *                   IDENT_END_QUIET_S (the identification at the end of a
 *                   contact). A silent station never identifies.
 *   IDENT_INTERVAL  a true beacon: every `every_s`, traffic or not.
 * Times are protocol seconds (the caller's clock). */
#ifndef OFDM_IDENT_H
#define OFDM_IDENT_H

#include <stdint.h>

#include "packets.h"

#define IDENT_OFF 0
#define IDENT_ACTIVE 1
#define IDENT_INTERVAL 2

#define IDENT_EVERY_DEFAULT_S 600
#define IDENT_EVERY_MIN_S 60
#define IDENT_EVERY_MAX_S 86400
#define IDENT_END_QUIET_S 60

typedef struct {
    uint8_t packed[(BEACON_BITS + 7) / 8];   /* the 90 bits, MSB first */
    uint8_t set;          /* a callsign and locator are held */
    uint8_t auto_mode;    /* IDENT_OFF / ACTIVE / INTERVAL */
    uint8_t rung;         /* default rung of a beacon (0 = EXTREME) */
    uint32_t every_s;
    double last_id;       /* last identification keyed; <0 = never */
    double act_start;     /* first own keying since then; <0 = none */
    double last_tx;       /* last own keying that was not an ID */
} ident_t;

void ident_init(ident_t *id);

/* Set the identity; 0, or -1 (and unchanged) for an invalid callsign or
 * locator (packets.h beacon_pack's rules). ident_clear forgets it. */
int ident_set(ident_t *id, const char *call, const char *qth);
void ident_clear(ident_t *id);

/* The beacon's packet bits (BEACON_BITS of them); -1 when none is set.
 * ident_text gives the identity back as text (call trimmed). */
int ident_bits(const ident_t *id, uint8_t out[BEACON_BITS]);
int ident_text(const ident_t *id, char call[BEACON_CALL_MAX + 1],
               char qth[7]);

/* Knobs, clamped: mode 0..2, every_s IDENT_EVERY_MIN_S..MAX_S, rung
 * 0..n_rungs-1. Each returns the value it stored. */
int ident_set_auto(ident_t *id, int mode);
int ident_set_every(ident_t *id, int every_s);
int ident_set_rung(ident_t *id, int rung, int n_rungs);

void ident_note_tx(ident_t *id, double t);   /* any own keying but an ID */
void ident_note_id(ident_t *id, double t);   /* an identification keyed */
/* The station stops: activity that has not been identified yet is
 * forgotten, so a later session does not open with a stale ID. */
void ident_forget_activity(ident_t *id);

/* Is an automatic identification due at t? Never without an identity. */
int ident_due(const ident_t *id, double t);

#endif /* OFDM_IDENT_H */
