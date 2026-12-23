#pragma once
/* Latest battery data decoded from the CAN bus (Pylon LV CAN v2.0 + Dyness vendor frames).
 * Pure C types: shared by the CAN decoder, the RS485 response builders and the host tests. */
#include <stdint.h>
#include <stdbool.h>

#define BMS_MAX_MODULES 15      /* module number is a 4-bit field of the extended CAN ID, 1..15 */
#define BMS_MAX_CELLS   16

/* highest / lowest cell voltage (extended frame 0x18F21n22) and temperature (0x18F21n23) of one module */
typedef struct {
    int64_t  ms;
    uint16_t vmax_mv, vmin_mv;
    uint8_t  imax, imin;            /* cell index, 0-based as sent by the BMS */
    bool     valid;
    bool     t_valid;
    int16_t  tmax_dc, tmin_dc;      /* 0.1 degC */
    int64_t  t_ms;
} bms_module_t;

typedef struct {
    /* 0x351 limits */
    bool     lim_valid;  int64_t lim_ms;
    uint16_t chg_v_dv;               /* 0.1 V */
    int16_t  chg_a_da, dis_a_da;     /* 0.1 A */
    uint16_t dis_v_dv;               /* 0.1 V */
    /* 0x355 */
    bool     soc_valid;  int64_t soc_ms;
    uint16_t soc, soh;               /* % */
    /* 0x356 */
    bool     ana_valid;  int64_t ana_ms;
    uint16_t v_cv;                   /* 0.01 V */
    int16_t  i_da;                   /* 0.1 A, charge = + */
    int16_t  t_dc;                   /* 0.1 degC */
    /* 0x359 */
    bool     alm_valid;  int64_t alm_ms;
    uint8_t  p0, p1, a2, a3, modules;
    char     mfg[3];
    /* 0x35C */
    bool     req_valid;  int64_t req_ms;
    uint8_t  req;
    /* 0x373 */
    bool     mm_valid;   int64_t mm_ms;
    uint16_t vmin_mv, vmax_mv, tmin_k, tmax_k;
    /* static / slow info */
    bool     model_valid;  char model[17];
    bool     fw_valid;     uint16_t fw, fw_cap_ah;
    bool     v70d_valid;   uint16_t cells, temp_sensors, cap_ah_70d, soc_70d;
    bool     cap_valid;    uint32_t cap_ah;          /* 0x379 */
    bool     brand_valid;  char brand[6];
    bool     mod_valid;    uint16_t mod_online, mod_chg_blk, mod_dis_blk, mod_off;   /* 0x372 */
    bms_module_t mod[BMS_MAX_MODULES];               /* [module number - 1] */

    /* CAN link / driver statistics */
    int64_t  last_frame_ms;
    uint32_t frames_std, frames_ext, rx_drops, garbage;
    uint8_t  twai_state;             /* 0 active, 1 passive, 2 bus-off */
    uint32_t twai_rx_err, twai_tx_err, twai_bus_off, twai_bus_err;
} bms_data_t;
