#pragma once
/* Dyness extended (29-bit) per-module frames. Pure C: shared by the CAN ISR/decoder and the host tests.
 *
 * ID 0x18F21nTT: n = module number (1..15), TT = page. Page 0x22 is the module's cell summary, big-endian:
 *   [0..1] highest cell voltage, mV   [2] its cell index (0-based)
 *   [3..4] lowest  cell voltage, mV   [5] its cell index (0-based)
 * Example: 18F21122#0D99090D7E000000 = module 1, max 3481 mV at cell 9, min 3454 mV at cell 0.
 *
 * Page 0x23 is the temperature summary, big-endian, 0.1 degC with an offset of 400 (derived from logs, matches 0x356):
 *   [0..1] highest temperature  [2] sensor index  [3..4] lowest temperature  [5] sensor index  [6] SOC  [7] SOH
 * Example: 18F21123#0275010271026464 = max 22.9 degC, min 22.5 degC.
 */
#include <stdint.h>
#include <stdbool.h>
#include "bms_data.h"

#define EXT_CELLS_MASK 0x1FFFF0FFu
#define EXT_CELLS_ID   0x18F21022u
#define EXT_TEMPS_ID   0x18F21023u
#define EXT_TEMP_OFFSET 400

/* Module number 1..BMS_MAX_MODULES, or 0 if this is not a cell summary frame. */
__attribute__((always_inline))      /* called from the TWAI ISR, must not end up in flash */
static inline uint8_t ext_cells_module(uint32_t id)
{
    return (id & EXT_CELLS_MASK) == EXT_CELLS_ID ? (uint8_t)((id >> 8) & 0x0F) : 0;
}

/* Same for the temperature summary frame. */
__attribute__((always_inline))
static inline uint8_t ext_temps_module(uint32_t id)
{
    return (id & EXT_CELLS_MASK) == EXT_TEMPS_ID ? (uint8_t)((id >> 8) & 0x0F) : 0;
}

/* Returns false (and leaves *m untouched) if the content is implausible. */
static inline bool ext_cells_parse(const uint8_t *b, uint8_t dlc, int64_t ms, bms_module_t *m)
{
    if (dlc < 6) return false;
    uint16_t vmax = (uint16_t)((b[0] << 8) | b[1]), vmin = (uint16_t)((b[3] << 8) | b[4]);
    if (vmin < 1000 || vmax > 4500 || vmin > vmax || b[2] >= BMS_MAX_CELLS || b[5] >= BMS_MAX_CELLS) return false;
    m->vmax_mv = vmax; m->imax = b[2];
    m->vmin_mv = vmin; m->imin = b[5];
    m->ms = ms; m->valid = true;
    return true;
}

static inline bool ext_temps_parse(const uint8_t *b, uint8_t dlc, int64_t ms, bms_module_t *m)
{
    if (dlc < 6) return false;
    int32_t hi = (b[0] << 8) | b[1], lo = (b[3] << 8) | b[4];
    if (lo == 0 || lo > hi || hi > 1250 + EXT_TEMP_OFFSET) return false;      /* all zeros = no data */
    m->tmax_dc = (int16_t)(hi - EXT_TEMP_OFFSET);
    m->tmin_dc = (int16_t)(lo - EXT_TEMP_OFFSET);
    m->t_ms = ms; m->t_valid = true;
    return true;
}
