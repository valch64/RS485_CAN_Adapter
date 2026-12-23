#pragma once
#include <stdint.h>
#include "esp_timer.h"
#include "driver/uart.h"

#define FW_VERSION "2.0.0"

/* ---- RS485 towards the INVERTER (we act as the battery / slave) ----
 * Modules WITHOUT auto-direction: DE and RE joined and wired to INV_DE_PIN. -1 = auto-direction module. */
#define INV_UART_NUM   UART_NUM_1
#define INV_TX_PIN     25
#define INV_RX_PIN     26
#define INV_DE_PIN     27

/* ---- CAN towards the BATTERY (external transceiver, 500 kbps, Pylon LV CAN v2.0) ---- */
#define TWAI_TX_GPIO   5
#define TWAI_RX_GPIO   4
#define CAN_BITRATE    500000

/* Hold this pin low for 5 s -> erase Wi-Fi/MQTT settings and access passwords, reboot */
#define RESET_BTN_PIN  0

#if CONFIG_FREERTOS_UNICORE
#define RS485_CORE 0
#define NET_CORE   0
#else
#define RS485_CORE 1
#define NET_CORE   0
#endif

static inline int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

extern char g_reset_info[64];
