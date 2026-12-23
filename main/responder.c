/*
 * RS485 responder (we emulate a Pylon V3.5 battery for the inverter).
 * Everything is answered from the latest CAN data, there is no battery-side RS485 any more.
 *
 *   60h system info        -> name / manufacturer / version / module count / barcodes
 *   61h system analog      -> V, I, SOC, SOH, cell min/max, temperatures
 *   62h system alarms      -> alarm / protection bits from CAN 0x359
 *   63h charge/discharge   -> limits from 0x351 + request flags from 0x35C
 *   92h (legacy 63h)       -> same data with the command byte
 *   4Fh protocol version   -> empty INFO, VER field carries 0x20
 *   64h shutdown and any other command -> RTN 04 "CID2 invalid" (never executed)
 *   wrong VER              -> RTN 01
 * Requests for other ADRs (12, 22, ... groups that do not exist) get no answer, as on a real bus.
 * If the needed CAN data is stale: silence (default) or RTN 91, selectable in the settings.
 */
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "responder.h"
#include "can_rx.h"
#include "pylon.h"
#include "pylon_resp.h"
#include "settings.h"
#include "app_config.h"

static const char *TAG = "resp";
static const settings_t *C = &g_cfg;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static responder_stats_t s_st;
static volatile uint32_t s_hb;
#define CNT(f) (s_st.f++)

/* ------------------------------------------------------------ UART frame receiver */
static uint8_t s_buf[PYLON_MAX_FRAME];
static size_t  s_len;
static bool    s_active, s_done;
static int64_t s_last_byte_ms;
static uint8_t s_chunk[64];
static int     s_cn, s_ci;
static uint8_t s_echo[PYLON_MAX_FRAME];     /* last frame we sent: filters the echo of our own TX */
static size_t  s_echo_len;
static pylon_frame_t s_rq;
static char s_info[PYLON_MAX_INFO + 1];

static inline TickType_t ms2t(int64_t ms) { TickType_t t = pdMS_TO_TICKS(ms); return t ? t : 1; }

static size_t rx_frame(uint32_t timeout_ms)
{
    if (s_done) { s_done = false; s_active = false; s_len = 0; }
    int64_t deadline = now_ms() + timeout_ms;
    for (;;) {
        int64_t now = now_ms();
        if (s_active && (now - s_last_byte_ms) > 250) { s_active = false; s_len = 0; }   /* torn frame */
        if (s_ci >= s_cn) {
            int64_t rem = deadline - now;
            if (rem <= 0) return 0;
            int n = uart_read_bytes(INV_UART_NUM, s_chunk, sizeof s_chunk, ms2t(rem > 20 ? 20 : rem));
            if (n <= 0) continue;
            s_cn = n; s_ci = 0; s_last_byte_ms = now_ms();
        }
        while (s_ci < s_cn) {
            uint8_t c = s_chunk[s_ci++];
            if (c == '~') { s_active = true; s_len = 0; s_buf[s_len++] = c; continue; }
            if (!s_active) continue;
            if (s_len >= sizeof s_buf) { s_active = false; s_len = 0; continue; }
            s_buf[s_len++] = c;
            if (c == '\r') {
                s_active = false;
                if (s_echo_len == s_len && !memcmp(s_echo, s_buf, s_len)) { s_echo_len = 0; s_len = 0; continue; }
                s_done = true;
                return s_len;
            }
        }
    }
}

static void tx_frame(const uint8_t *d, size_t n)
{
    if (n > sizeof s_echo) return;
    vTaskDelay(pdMS_TO_TICKS(2));                 /* turnaround: let the inverter switch to receive */
    memcpy(s_echo, d, n);
    s_echo_len = n;
    uart_write_bytes(INV_UART_NUM, (const char *)d, n);
    uart_wait_tx_done(INV_UART_NUM, pdMS_TO_TICKS(1000));
}

static void reply(const pylon_frame_t *rq, uint8_t rtn, const char *info, size_t n)
{
    uint8_t out[PYLON_MAX_FRAME];
    size_t l = pylon_build(out, sizeof out, rq->ver, rq->adr, PYLON_CID1_BATT, rtn, info, n);
    if (l) tx_frame(out, l);
}

/* ------------------------------------------------------------ request handling */
static void handle(size_t len)
{
    if (!pylon_parse(s_buf, len, &s_rq)) { CNT(bad); return; }
    int64_t t = now_ms();
    portENTER_CRITICAL(&s_mux);
    s_st.inv_last_ms = t;
    portEXIT_CRITICAL(&s_mux);
    CNT(frames);

    const pylon_frame_t *rq = &s_rq;
    if (rq->cid1 != PYLON_CID1_BATT) { CNT(ignored_cid1); return; }
    if (rq->adr != C->master_adr)    { CNT(ignored_adr);  return; }
    if (rq->ver != PYLON_VER)        { CNT(ver_err); reply(rq, 0x01, "", 0); return; }

    static bms_data_t d;
    can_rx_get(&d);
    resp_cfg_t rc = {
        .now_ms = now_ms(),
        .max_age_ms = C->data_max_age_ms,
        .cycles_value = C->cycles_value,
        .fill_missing_temps = C->fill_temps != 0,
    };
    snprintf(rc.dev_name, sizeof rc.dev_name, "%s", C->dev_name);
    snprintf(rc.mfg_name, sizeof rc.mfg_name, "%s", C->mfg_name);

    size_t n = 0;
    switch (rq->cid2) {
    case 0x60: n = resp_build_60(s_info, sizeof s_info, &d, &rc); if (n) CNT(r60); break;
    case 0x61: n = resp_build_61(s_info, sizeof s_info, &d, &rc); if (n) CNT(r61); break;
    case 0x62: n = resp_build_62(s_info, sizeof s_info, &d, &rc); if (n) CNT(r62); break;
    case 0x63: n = resp_build_63(s_info, sizeof s_info, &d, &rc); if (n) CNT(r63); break;
    case 0x92: {
        uint8_t cmd = C->master_adr;
        if (rq->info_len >= 2) {                      /* echo the command byte of the request */
            unsigned v;
            char h[3] = { rq->info[0], rq->info[1], 0 };
            if (sscanf(h, "%2x", &v) == 1) cmd = (uint8_t)v;
        }
        n = resp_build_92(s_info, sizeof s_info, &d, &rc, cmd);
        if (n) CNT(r92);
        break;
    }
    case 0x4F:
        reply(rq, 0x00, "", 0); CNT(r4f);
        return;
    default:
        CNT(unsupported);
        reply(rq, 0x04, "", 0);
        return;
    }

    if (n) { reply(rq, 0x00, s_info, n); return; }
    CNT(stale);                                        /* no fresh CAN data: never send stale values */
    if (C->stale_reply) reply(rq, 0x91, "", 0);
}

static void resp_task(void *arg)
{
    esp_task_wdt_add(NULL);
    ESP_LOGI(TAG, "RS485 responder on core %d, ADR 0x%02X", xPortGetCoreID(), C->master_adr);
    for (;;) {
        esp_task_wdt_reset();
        s_hb++;
        size_t n = rx_frame(200);
        if (n) handle(n);
    }
}

void responder_start(void)
{
    s_st.inv_last_ms = now_ms();                      /* loss timer starts at boot */
    uart_config_t cfg = {
        .baud_rate = (int)C->inv_baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(INV_UART_NUM, 2048, 2048, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(INV_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(INV_UART_NUM, INV_TX_PIN, INV_RX_PIN,
                                 INV_DE_PIN >= 0 ? INV_DE_PIN : UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    if (INV_DE_PIN >= 0) ESP_ERROR_CHECK(uart_set_mode(INV_UART_NUM, UART_MODE_RS485_HALF_DUPLEX));
    xTaskCreatePinnedToCore(resp_task, "rs485", 6144, NULL, 10, NULL, RS485_CORE);
}

void responder_get(responder_stats_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_mux);
}

uint32_t responder_heartbeat(void) { return s_hb; }
