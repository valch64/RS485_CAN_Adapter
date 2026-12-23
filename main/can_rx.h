#pragma once
#include "bms_data.h"

void     can_rx_start(void);
void     can_rx_get(bms_data_t *out);    /* atomic copy, never blocks */
uint32_t can_rx_heartbeat(void);
