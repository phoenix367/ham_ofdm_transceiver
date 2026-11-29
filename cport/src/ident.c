#include <string.h>

#include "ident.h"

void ident_init(ident_t *id)
{
    memset(id, 0, sizeof(*id));
    id->auto_mode = IDENT_OFF;
    id->rung = 0;
    id->every_s = IDENT_EVERY_DEFAULT_S;
    id->last_id = -1.0;
    id->act_start = -1.0;
    id->last_tx = -1.0;
}

int ident_set(ident_t *id, const char *call, const char *qth)
{
    uint8_t b[BEACON_BITS];
    int i;
    if (beacon_pack(call, qth, BEACON_MODE, b) != BEACON_BITS)
        return -1;
    memset(id->packed, 0, sizeof(id->packed));
    for (i = 0; i < BEACON_BITS; i++)
        if (b[i])
            id->packed[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
    id->set = 1;
    return 0;
}

void ident_clear(ident_t *id)
{
    memset(id->packed, 0, sizeof(id->packed));
    id->set = 0;
}

int ident_bits(const ident_t *id, uint8_t out[BEACON_BITS])
{
    int i;
    if (!id->set)
        return -1;
    for (i = 0; i < BEACON_BITS; i++)
        out[i] = (uint8_t)((id->packed[i >> 3] >> (7 - (i & 7))) & 1);
    return BEACON_BITS;
}

int ident_text(const ident_t *id, char call[BEACON_CALL_MAX + 1],
               char qth[7])
{
    uint8_t b[BEACON_BITS];
    if (ident_bits(id, b) < 0)
        return -1;
    return beacon_unpack(b, call, qth, NULL);
}

int ident_set_auto(ident_t *id, int mode)
{
    if (mode < IDENT_OFF)
        mode = IDENT_OFF;
    if (mode > IDENT_INTERVAL)
        mode = IDENT_INTERVAL;
    id->auto_mode = (uint8_t)mode;
    return mode;
}

int ident_set_every(ident_t *id, int every_s)
{
    if (every_s < IDENT_EVERY_MIN_S)
        every_s = IDENT_EVERY_MIN_S;
    if (every_s > IDENT_EVERY_MAX_S)
        every_s = IDENT_EVERY_MAX_S;
    id->every_s = (uint32_t)every_s;
    return every_s;
}

int ident_set_rung(ident_t *id, int rung, int n_rungs)
{
    if (rung > n_rungs - 1)
        rung = n_rungs - 1;
    if (rung < 0)
        rung = 0;
    id->rung = (uint8_t)rung;
    return rung;
}

void ident_note_tx(ident_t *id, double t)
{
    if (id->act_start < 0)
        id->act_start = t;
    id->last_tx = t;
}

void ident_note_id(ident_t *id, double t)
{
    id->last_id = t;
    id->act_start = -1.0;
}

void ident_forget_activity(ident_t *id)
{
    id->act_start = -1.0;
}

int ident_due(const ident_t *id, double t)
{
    if (!id->set)
        return 0;
    switch (id->auto_mode) {
    case IDENT_ACTIVE:
        if (id->act_start < 0)
            return 0;   /* nothing transmitted since the last ID */
        return t - id->act_start >= (double)id->every_s
               || t - id->last_tx >= (double)IDENT_END_QUIET_S;
    case IDENT_INTERVAL:
        return id->last_id < 0 || t - id->last_id >= (double)id->every_s;
    default:
        return 0;
    }
}
