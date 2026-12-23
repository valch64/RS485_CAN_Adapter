#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int64_t  inv_last_ms;                 /* last VALID frame from the inverter */
    uint32_t frames, bad, ignored_cid1, ignored_adr;
    uint32_t r60, r61, r62, r63, r92, r4f, r_other;   /* answered requests per command */
    uint32_t stale, unsupported, ver_err;
} responder_stats_t;

void     responder_start(void);
void     responder_get(responder_stats_t *out);
uint32_t responder_heartbeat(void);
