#pragma once
/* Builders of RS485 (Pylon V3.5) response INFO fields from CAN data. Pure C. */
#include <stddef.h>
#include "bms_data.h"

typedef struct {
    int64_t  now_ms;
    uint32_t max_age_ms;        /* data older than this is never reported */
    uint16_t cycles_value;      /* CAN carries no cycle counter */
    bool     fill_missing_temps;/* MOSFET/BMS temperature: copy cell temperature (true) or FFFF placeholder */
    char     dev_name[11];      /* empty -> model name from CAN */
    char     mfg_name[21];
} resp_cfg_t;

/* All return the INFO length in chars, or 0 when the needed CAN data is missing/stale. */
size_t resp_build_60(char *dst, size_t cap, const bms_data_t *d, const resp_cfg_t *c);  /* system info    */
size_t resp_build_61(char *dst, size_t cap, const bms_data_t *d, const resp_cfg_t *c);  /* system analog  */
size_t resp_build_62(char *dst, size_t cap, const bms_data_t *d, const resp_cfg_t *c);  /* system alarms  */
size_t resp_build_63(char *dst, size_t cap, const bms_data_t *d, const resp_cfg_t *c);  /* charge/discharge management */
size_t resp_build_92(char *dst, size_t cap, const bms_data_t *d, const resp_cfg_t *c, uint8_t cmd); /* legacy form of 63h */
