#pragma once
#include <stdbool.h>
#include <stddef.h>

void net_start(void);
bool net_sta_connected(void);
bool net_ap_active(void);
int  net_rssi(void);
void net_get_ip(char *buf, size_t n);      /* STA ip, "" if none */
void net_get_ap_ip(char *buf, size_t n);
