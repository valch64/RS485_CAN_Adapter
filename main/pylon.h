#pragma once
/*
 * Pylon RS485 frame codec + converters between the legacy per-module commands
 * (42h / 92h) and the V3.5 "system" commands (61h / 63h).
 * Pure C, no ESP-IDF dependencies -> can be unit-tested on a PC.
 */
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define PYLON_VER              0x20
#define PYLON_CID1_BATT        0x46
#define PYLON_CID2_ANALOG      0x42   /* legacy: analog data of one module           */
#define PYLON_CID2_LIMITS      0x92   /* legacy: charge/discharge management info    */
#define PYLON_CID2_SYS_ANALOG  0x61   /* V3.5  : system analog data                  */
#define PYLON_CID2_SYS_LIMITS  0x63   /* V3.5  : system charge/discharge management  */

#define PYLON_MAX_FRAME   1024                    /* whole ASCII frame incl. '~' and CR */
#define PYLON_MAX_INFO    (PYLON_MAX_FRAME - 18)
#define PYLON_MAX_CELLS   32
#define PYLON_MAX_TEMPS   8

/* Values the legacy battery cannot provide (taken from the reference log) */
#define PYLON_MODULE_ID    0x0000   /* "module with max/min cell" fields */
#define PYLON_SOH_DEFAULT  100      /* %                                  */

typedef struct {
    uint8_t  ver, adr, cid1, cid2;   /* cid2 of a response = RTN */
    uint16_t info_len;               /* chars */
    char     info[PYLON_MAX_INFO + 1];
} pylon_frame_t;

/* One module, decoded 42h response */
typedef struct {
    uint8_t  cmd;                          /* echoed address / command group */
    uint8_t  cells_n;
    uint16_t cell_mv[PYLON_MAX_CELLS];
    uint8_t  temps_n;
    uint16_t temp_dk[PYLON_MAX_TEMPS];     /* 0.1 K */
    int16_t  current_raw;                  /* raw LSB, charge = +  */
    uint16_t voltage_mv;
    uint32_t remain_mah;
    uint32_t total_mah;
    uint16_t cycles;
    uint8_t  user_p;
} pylon_analog_t;

/* Decoded 92h response */
typedef struct {
    uint16_t chg_v_mv;
    uint16_t dis_v_mv;
    int16_t  chg_a_01;     /* 0.1 A */
    int16_t  dis_a_01;     /* 0.1 A, the battery sends it signed (negative) */
    uint8_t  status;       /* b7 charge en, b6 discharge en, b5 force chg, b4 full chg req */
} pylon_limits_t;

uint16_t pylon_length_field(uint16_t lenid);

/* buf = '~' ... CR. Validates hex, LENGTH/LCHKSUM and CHKSUM. */
bool   pylon_parse(const uint8_t *buf, size_t len, pylon_frame_t *f);
/* returns frame length or 0 on error */
size_t pylon_build(uint8_t *out, size_t cap, uint8_t ver, uint8_t adr,
                   uint8_t cid1, uint8_t cid2, const char *info, size_t info_len);

bool   pylon_parse_analog(const char *info, size_t len, pylon_analog_t *a);
bool   pylon_parse_limits(const char *info, size_t len, pylon_limits_t *l);

/* INFO of a 61h response (98 chars). cur_unit_ma = mA per LSB of the 42h current. */
size_t pylon_build_sys_analog(char *dst, size_t cap, const pylon_analog_t *a, uint16_t cur_unit_ma);
/* INFO of a 63h response (18 chars) */
size_t pylon_build_sys_limits(char *dst, size_t cap, const pylon_limits_t *l);

/* helpers shared with MQTT code */
int    pylon_soc(const pylon_analog_t *a);
