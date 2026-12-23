#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_ota_ops.h"
#include "esp_task_wdt.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "app_config.h"
#include "settings.h"
#include "can_rx.h"
#include "responder.h"
#include "net.h"
#include "web.h"
#include "mqtt_ha.h"

static const char *TAG = "main";
char g_reset_info[64];

static void reboot(const char *why)
{
    ESP_LOGE(TAG, "REBOOT: %s", why);
    settings_set_reboot_reason(why);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
}

static const char *rst_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:  return "poweron";
    case ESP_RST_SW:       return "software";
    case ESP_RST_PANIC:    return "panic";
    case ESP_RST_INT_WDT:  return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT:      return "wdt";
    case ESP_RST_BROWNOUT: return "brownout";
    default:               return "other";
    }
}

void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    settings_load();

    char why[40];
    settings_take_reboot_reason(why, sizeof why);
    snprintf(g_reset_info, sizeof g_reset_info, "%s%s%s", rst_name(esp_reset_reason()), why[0] ? ": " : "", why);
    ESP_LOGI(TAG, "fw %s, last reset: %s", FW_VERSION, g_reset_info);

    /* CAN + RS485 first: the adapter must work even if Wi-Fi/MQTT never come up */
    can_rx_start();
    responder_start();
    net_start();
    web_start();
    mqtt_ha_start();

    gpio_config_t io = { .pin_bit_mask = 1ULL << RESET_BTN_PIN, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&io);

    esp_task_wdt_add(NULL);
    int64_t boot = now_ms();
    uint32_t last_hb = responder_heartbeat();
    int64_t hb_ms = boot;
    bool marked = false;
    int btn = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_task_wdt_reset();
        int64_t now = now_ms();

        /* 1. RS485 task alive? (the task WDT also covers this, this gives a readable reason) */
        uint32_t hb = responder_heartbeat();
        if (hb != last_hb) { last_hb = hb; hb_ms = now; }
        else if (now - hb_ms > 15000) reboot("rs485 responder hang");

        /* 2. link loss for a long time -> reboot */
        static bms_data_t d;
        responder_stats_t r;
        can_rx_get(&d);
        responder_get(&r);
        if (g_cfg.can_loss_reboot_s && now - d.last_frame_ms > (int64_t)g_cfg.can_loss_reboot_s * 1000)
            reboot("CAN silent");
        if (g_cfg.inv_loss_reboot_s && now - r.inv_last_ms > (int64_t)g_cfg.inv_loss_reboot_s * 1000)
            reboot("inverter RS485 silent");

        /* 3. new firmware is confirmed only after it has run stably for 30 s */
        if (!marked && now - boot > 30000) {
            esp_ota_mark_app_valid_cancel_rollback();
            marked = true;
        }

        /* 4. BOOT button held 5 s -> forget Wi-Fi/MQTT settings */
        if (gpio_get_level(RESET_BTN_PIN) == 0) {
            if (++btn >= 5) { settings_erase_net(); reboot("net settings reset by button"); }
        } else btn = 0;
    }
}
