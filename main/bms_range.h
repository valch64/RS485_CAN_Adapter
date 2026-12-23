#pragma once
/* Highest / lowest cell voltage and temperature of the whole battery. Pure C, used by the RS485 builders and MQTT.
 * Source: 0x373 if it is fresh, otherwise all modules with fresh extended frames (0x18F21n22 / 0x18F21n23).
 * 0x373 is sent only on request (0x305 + 0x307, see chapter 2.4 of the CAN protocol), many batteries never send it. */
#include "bms_data.h"

static inline bool bms_is_fresh(bool valid, int64_t ts, int64_t now, int64_t max_age)
{
    return valid && now - ts <= max_age;
}

/* mV. Returns false (outputs untouched) if there is no fresh data. */
static inline bool bms_cell_range(const bms_data_t *d, int64_t now, int64_t max_age, uint16_t *vmin, uint16_t *vmax)
{
    if (bms_is_fresh(d->mm_valid, d->mm_ms, now, max_age)) { *vmin = d->vmin_mv; *vmax = d->vmax_mv; return true; }
    uint16_t lo = 0xFFFF, hi = 0;
    for (int i = 0; i < BMS_MAX_MODULES; i++) {
        const bms_module_t *m = &d->mod[i];
        if (!bms_is_fresh(m->valid, m->ms, now, max_age)) continue;
        if (m->vmin_mv < lo) lo = m->vmin_mv;
        if (m->vmax_mv > hi) hi = m->vmax_mv;
    }
    if (!hi) return false;
    *vmin = lo; *vmax = hi;
    return true;
}

/* 0.1 K (0 degC = 2731). Returns false (outputs untouched) if there is no fresh data. */
static inline bool bms_temp_range(const bms_data_t *d, int64_t now, int64_t max_age, int32_t *tmin, int32_t *tmax)
{
    if (bms_is_fresh(d->mm_valid, d->mm_ms, now, max_age)) {
        int32_t a = d->tmin_k, b = d->tmax_k;      /* K by the protocol - accept 0.1 K as well */
        if (a < 1000) a *= 10;
        if (b < 1000) b *= 10;
        if (a > 2000 && b >= a) { *tmin = a; *tmax = b; return true; }
    }
    bool ok = false;
    int32_t lo = 0, hi = 0;
    for (int i = 0; i < BMS_MAX_MODULES; i++) {
        const bms_module_t *m = &d->mod[i];
        if (!bms_is_fresh(m->t_valid, m->t_ms, now, max_age)) continue;
        if (!ok || m->tmin_dc < lo) lo = m->tmin_dc;
        if (!ok || m->tmax_dc > hi) hi = m->tmax_dc;
        ok = true;
    }
    if (!ok) return false;
    *tmin = lo + 2731; *tmax = hi + 2731;
    return true;
}
