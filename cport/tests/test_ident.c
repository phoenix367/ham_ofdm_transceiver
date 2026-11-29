/* Station identification policy (src/ident.c): when the callsign beacon
 * is due, in each mode, against the rules in ident.h. */
#include <stdio.h>
#include <string.h>

#include "../src/ident.h"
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

/* first t in [from, to) (0.5 s steps) at which an ID is due; -1 = never */
static double first_due(const ident_t *id, double from, double to)
{
    double t;
    for (t = from; t < to; t += 0.5)
        if (ident_due(id, t))
            return t;
    return -1.0;
}

int main(void)
{
    ident_t id;
    uint8_t b[BEACON_BITS];
    char call[BEACON_CALL_MAX + 1], qth[7];
    double t;
    int k, ok, n_id;

    ident_init(&id);
    check("defaults: off, rung 0, every 600 s, no identity",
          id.auto_mode == IDENT_OFF && id.rung == 0 && id.every_s == 600
          && !id.set && ident_bits(&id, b) < 0);

    ok = ident_set(&id, "r9feu", "lo88ca") == 0 && id.set
         && ident_bits(&id, b) == BEACON_BITS
         && memcmp(b, BCN_BITS_WANT, BEACON_BITS) == 0
         && ident_text(&id, call, qth) == 0 && strcmp(call, "R9FEU") == 0
         && strcmp(qth, "LO88CA") == 0;
    check("identity packs to the article's beacon bits (12-byte store)", ok);
    ok = ident_set(&id, "R9_FEU", "LO88CA") < 0
         && ident_set(&id, "R9FEU", "ZZ00AA") < 0
         && ident_text(&id, call, qth) == 0 && strcmp(call, "R9FEU") == 0;
    check("an invalid identity is refused and the old one kept", ok);

    ok = ident_set_every(&id, 5) == IDENT_EVERY_MIN_S
         && ident_set_every(&id, 1 << 30) == IDENT_EVERY_MAX_S
         && ident_set_auto(&id, 7) == IDENT_INTERVAL
         && ident_set_auto(&id, -1) == IDENT_OFF
         && ident_set_rung(&id, 99, 13) == 12
         && ident_set_rung(&id, -3, 13) == 0;
    check("knobs clamp (every >= 60 s, mode 0..2, rung in the ladder)", ok);

    /* OFF: never due, whatever the activity */
    ident_init(&id);
    ident_set(&id, "R9FEU", "LO88CA");
    ident_note_tx(&id, 10.0);
    check("off: never due", first_due(&id, 0, 5000) < 0);

    /* ACTIVE, silent station: never due */
    ident_init(&id);
    ident_set(&id, "R9FEU", "LO88CA");
    ident_set_auto(&id, IDENT_ACTIVE);
    check("active: a silent station never identifies",
          first_due(&id, 0, 5000) < 0);

    /* ACTIVE, a short chat: three frames, then the end-of-contact ID
     * IDENT_END_QUIET_S after the last one, then nothing */
    ident_note_tx(&id, 100.0);
    ident_note_tx(&id, 130.0);
    ident_note_tx(&id, 150.0);
    t = first_due(&id, 100.0, 5000);
    ok = t == 150.0 + IDENT_END_QUIET_S;
    ident_note_id(&id, t);
    ok &= first_due(&id, t, 5000) < 0;
    check("active: a chat gets one ID 60 s after its last frame", ok);

    /* ACTIVE, a long transfer: a frame every 5 s for 1500 s. IDs at
     * every_s from the activity start (the transfer never pauses 60 s),
     * then the end-of-contact one */
    ident_init(&id);
    ident_set(&id, "R9FEU", "LO88CA");
    ident_set_auto(&id, IDENT_ACTIVE);
    n_id = 0;
    ok = 1;
    for (t = 1000.0; t < 2500.0; t += 0.5) {
        if (ident_due(&id, t)) {
            double want = 1600.0 + 600.0 * n_id;
            ok &= t == want;
            ident_note_id(&id, t);
            n_id++;
        }
        if ((int)(t * 2) % 10 == 0)
            ident_note_tx(&id, t);
    }
    t = first_due(&id, 2500.0, 9000);
    ok &= n_id == 2 && t == 2495.0 + IDENT_END_QUIET_S;
    check("active: a 25-min transfer -> IDs at 600 s, 1200 s and the end",
          ok);

    /* ACTIVE: forgetting the activity (the host left) owes nothing */
    ident_init(&id);
    ident_set(&id, "R9FEU", "LO88CA");
    ident_set_auto(&id, IDENT_ACTIVE);
    ident_note_tx(&id, 10.0);
    ident_forget_activity(&id);
    check("active: forgotten activity is not identified later",
          first_due(&id, 0, 5000) < 0);

    /* INTERVAL: due at once, then every every_s, traffic or not */
    ident_init(&id);
    ident_set(&id, "R9FEU", "LO88CA");
    ident_set_auto(&id, IDENT_INTERVAL);
    ident_set_every(&id, 120);
    ok = first_due(&id, 50.0, 5000) == 50.0;
    ident_note_id(&id, 50.0);
    for (k = 0; k < 5; k++) {
        t = first_due(&id, 50.5 + 120.0 * k, 5000);
        ok &= t == 170.0 + 120.0 * k;
        ident_note_id(&id, t);
    }
    check("interval: due at once, then every 120 s", ok);

    /* no identity: never due in any mode */
    ident_clear(&id);
    ident_note_tx(&id, 3000.0);
    ok = first_due(&id, 0, 9000) < 0;
    ident_set_auto(&id, IDENT_ACTIVE);
    ok &= first_due(&id, 0, 9000) < 0;
    check("no callsign: never due", ok);

    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
