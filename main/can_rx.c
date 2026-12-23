/*
 * CAN side: ESP32 TWAI (new driver, same API as CAN_logger.c) + decoder of standard 11-bit frames.
 * ISR callback -> queue -> decoder task -> bms_data_t (spinlock protected snapshot).
 * Extended 29-bit frames: only the per-module cell and temperature summaries (can_ext.h) are decoded, the rest is counted and
 * dropped in the ISR.
 * The node is NOT listen-only: the BMS frames must be ACKed by us (no inverter on the CAN bus).
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "can_rx.h"
#include "can_ext.h"
#include "app_config.h"

static const char *TAG = "can";

typedef struct {
    uint32_t id;
    int64_t  ts;
    uint8_t  dlc;
    uint8_t  module;       /* 0 = standard frame, else extended summary frame of this module */
    uint8_t  data[8];
} cf_t;

static QueueHandle_t s_q;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bms_data_t s_d;
static volatile uint32_t s_hb;
static volatile uint32_t s_ext, s_drops;
static bool s_got370;

/* ------------------------------------------------------------ decoder (sanity limits as in CAN_logger.c) */
static void decode(uint32_t id, const uint8_t *p, uint8_t dlc, int64_t ms)
{
    uint8_t b[8] = { 0 };
    memcpy(b, p, dlc);

    portENTER_CRITICAL(&s_mux);
    s_d.frames_std++;
    s_d.last_frame_ms = ms;

    switch (id) {
    case 0x351: {
        if (dlc < 8) break;
        uint16_t vchg = (uint16_t)(b[0] | (b[1] << 8));
        int16_t  ichg = (int16_t)(b[2] | (b[3] << 8));
        int16_t  idis = (int16_t)(b[4] | (b[5] << 8));
        uint16_t vdis = (uint16_t)(b[6] | (b[7] << 8));
        if (vchg < 400 || vchg > 800 || vdis < 400 || vdis > 800 ||
            ichg < -3000 || ichg > 3000 || idis < -3000 || idis > 3000) { s_d.garbage++; break; }
        s_d.chg_v_dv = vchg; s_d.chg_a_da = ichg; s_d.dis_a_da = idis; s_d.dis_v_dv = vdis;
        s_d.lim_valid = true; s_d.lim_ms = ms;
        break;
    }
    case 0x355: {
        if (dlc < 4) break;
        uint16_t soc = (uint16_t)(b[0] | (b[1] << 8)), soh = (uint16_t)(b[2] | (b[3] << 8));
        if (soc > 100 || soh > 100) { s_d.garbage++; break; }
        s_d.soc = soc; s_d.soh = soh; s_d.soc_valid = true; s_d.soc_ms = ms;
        break;
    }
    case 0x356: {
        if (dlc < 6) break;
        uint16_t v = (uint16_t)(b[0] | (b[1] << 8));
        int16_t  i = (int16_t)(b[2] | (b[3] << 8));
        int16_t  t = (int16_t)(b[4] | (b[5] << 8));
        if (v < 4000 || v > 8000 || i < -3000 || i > 3000 || t < -400 || t > 1250) { s_d.garbage++; break; }
        s_d.v_cv = v; s_d.i_da = i; s_d.t_dc = t; s_d.ana_valid = true; s_d.ana_ms = ms;
        break;
    }
    case 0x359:
        if (dlc < 7) break;
        s_d.p0 = b[0]; s_d.p1 = b[1]; s_d.a2 = b[2]; s_d.a3 = b[3];
        s_d.modules = b[4]; s_d.mfg[0] = (char)b[5]; s_d.mfg[1] = (char)b[6]; s_d.mfg[2] = 0;
        s_d.alm_valid = true; s_d.alm_ms = ms;
        break;
    case 0x35C:
        if (dlc < 1) break;
        s_d.req = b[0]; s_d.req_valid = true; s_d.req_ms = ms;
        break;
    case 0x373:
        if (dlc < 8) break;
        s_d.vmin_mv = (uint16_t)(b[0] | (b[1] << 8));
        s_d.vmax_mv = (uint16_t)(b[2] | (b[3] << 8));
        s_d.tmin_k  = (uint16_t)(b[4] | (b[5] << 8));
        s_d.tmax_k  = (uint16_t)(b[6] | (b[7] << 8));
        s_d.mm_valid = (s_d.vmin_mv >= 1000 && s_d.vmax_mv <= 4500 && s_d.vmin_mv <= s_d.vmax_mv);
        s_d.mm_ms = ms;
        break;
    case 0x35E:
        if (dlc < 5) break;
        memcpy(s_d.brand, b, 5); s_d.brand[5] = 0; s_d.brand_valid = true;
        break;
    case 0x370:
        if (dlc < 8) break;
        memcpy(s_d.model, b, 8); s_got370 = true;
        break;
    case 0x371:
        if (dlc < 8 || !s_got370) break;
        memcpy(s_d.model + 8, b, 8); s_d.model[16] = 0; s_d.model_valid = true;
        break;
    case 0x35F:
        if (dlc < 8) break;
        s_d.fw = (uint16_t)(b[2] | (b[3] << 8)); s_d.fw_cap_ah = (uint16_t)(b[4] | (b[5] << 8));
        s_d.fw_valid = true;
        break;
    case 0x70D:
        if (dlc < 8) break;
        s_d.soc_70d = (uint16_t)(b[0] | (b[1] << 8));
        s_d.cells = (uint16_t)(b[2] | (b[3] << 8));
        s_d.temp_sensors = (uint16_t)(b[4] | (b[5] << 8));
        s_d.cap_ah_70d = (uint16_t)(b[6] | (b[7] << 8));
        s_d.v70d_valid = true;
        break;
    case 0x379:
        if (dlc < 4) break;
        s_d.cap_ah = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
        s_d.cap_valid = true;
        break;
    case 0x372:
        if (dlc < 8) break;
        s_d.mod_online  = (uint16_t)(b[0] | (b[1] << 8));
        s_d.mod_chg_blk = (uint16_t)(b[2] | (b[3] << 8));
        s_d.mod_dis_blk = (uint16_t)(b[4] | (b[5] << 8));
        s_d.mod_off     = (uint16_t)(b[6] | (b[7] << 8));
        s_d.mod_valid = true;
        break;
    default:
        break;
    }
    portEXIT_CRITICAL(&s_mux);
}

/* Deliberately does not touch last_frame_ms: link loss detection stays based on the standard frames,
 * which are the ones the inverter answers are built from. */
static void decode_ext(uint32_t id, uint8_t module, const uint8_t *p, uint8_t dlc, int64_t ms)
{
    portENTER_CRITICAL(&s_mux);
    bms_module_t *m = &s_d.mod[module - 1];
    bool ok = ext_temps_module(id) ? ext_temps_parse(p, dlc, ms, m) : ext_cells_parse(p, dlc, ms, m);
    if (!ok) s_d.garbage++;
    portEXIT_CRITICAL(&s_mux);
}

static void decode_any(const cf_t *f)
{
    if (f->module) decode_ext(f->id, f->module, f->data, f->dlc, f->ts);
    else           decode(f->id, f->data, f->dlc, f->ts);
}

/* ------------------------------------------------------------ TWAI */
static bool twai_rx_cb(twai_node_handle_t handle, const twai_rx_done_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    uint8_t buf[8] = { 0 };
    twai_frame_t fr = { .buffer = buf, .buffer_len = sizeof buf };

    if (twai_node_receive_from_isr(handle, &fr) == ESP_OK && !fr.header.rtr) {
        cf_t f = { 0 };
        if (fr.header.ide) {
            s_ext++;
            f.module = ext_cells_module(fr.header.id);
            if (!f.module) f.module = ext_temps_module(fr.header.id);
            if (!f.module) return false;                       /* other extended: counted only */
        }
        f.id  = fr.header.id;
        f.dlc = fr.header.dlc > 8 ? 8 : (uint8_t)fr.header.dlc;
        f.ts  = esp_timer_get_time() / 1000;
        memcpy(f.data, fr.buffer, f.dlc);
        if (xQueueSendFromISR(s_q, &f, &woken) != pdTRUE) s_drops++;
    }
    return woken == pdTRUE;
}

static twai_node_handle_t twai_init_node(void)
{
    twai_node_handle_t h = NULL;
    twai_onchip_node_config_t cfg = {
        .io_cfg.tx = TWAI_TX_GPIO,
        .io_cfg.rx = TWAI_RX_GPIO,
        .bit_timing.bitrate = CAN_BITRATE,
        .tx_queue_depth = 5,
        .flags.enable_listen_only = false,       /* we must ACK the BMS frames */
    };
    esp_err_t err = twai_new_node_onchip(&cfg, &h);
    if (err != ESP_OK) { ESP_LOGE(TAG, "twai_new_node_onchip: %s", esp_err_to_name(err)); return NULL; }
    twai_event_callbacks_t cbs = { .on_rx_done = twai_rx_cb };
    err = twai_node_register_event_callbacks(h, &cbs, NULL);
    if (err != ESP_OK) { ESP_LOGE(TAG, "register callbacks: %s", esp_err_to_name(err)); return NULL; }
    err = twai_node_enable(h);
    if (err != ESP_OK) { ESP_LOGE(TAG, "twai_node_enable: %s", esp_err_to_name(err)); return NULL; }
    ESP_LOGI(TAG, "TWAI up: TX=GPIO%d RX=GPIO%d %d bps", TWAI_TX_GPIO, TWAI_RX_GPIO, CAN_BITRATE);
    return h;
}

static void check_status(twai_node_handle_t node)
{
    static int64_t last;
    int64_t now = now_ms();
    if (now - last < 1000) return;
    last = now;

    twai_node_status_t st;
    twai_node_record_t rec;
    if (twai_node_get_info(node, &st, &rec) != ESP_OK) return;

    bool bus_off = (st.state == TWAI_ERROR_BUS_OFF);
    portENTER_CRITICAL(&s_mux);
    s_d.twai_state = bus_off ? 2 : (st.state == TWAI_ERROR_PASSIVE ? 1 : 0);
    s_d.twai_rx_err = st.rx_error_count;
    s_d.twai_tx_err = st.tx_error_count;
    s_d.twai_bus_err = rec.bus_err_num;
    s_d.frames_ext = s_ext;
    s_d.rx_drops = s_drops;
    if (bus_off) s_d.twai_bus_off++;
    portEXIT_CRITICAL(&s_mux);

    if (bus_off) { ESP_LOGW(TAG, "bus-off, recovering"); twai_node_recover(node); }
}

static void can_task(void *arg)
{
    twai_node_handle_t node = (twai_node_handle_t)arg;
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        s_hb++;
        cf_t f;
        if (xQueueReceive(s_q, &f, pdMS_TO_TICKS(250)) == pdTRUE) {
            do { decode_any(&f); } while (xQueueReceive(s_q, &f, 0) == pdTRUE);
        }
        check_status(node);
    }
}

void can_rx_start(void)
{
    s_d.last_frame_ms = now_ms();                 /* loss timers start at boot */
    s_q = xQueueCreate(128, sizeof(cf_t));
    twai_node_handle_t node = twai_init_node();
    if (!s_q || !node) { ESP_LOGE(TAG, "CAN init failed - no battery data will be available"); return; }
    xTaskCreatePinnedToCore(can_task, "can_rx", 4096, node, 8, NULL, NET_CORE);
}

void can_rx_get(bms_data_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_d;
    portEXIT_CRITICAL(&s_mux);
}

uint32_t can_rx_heartbeat(void) { return s_hb; }
