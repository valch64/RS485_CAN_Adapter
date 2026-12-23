#include <string.h>
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "settings.h"

#define MAGIC 0xC0DE0003u
#define NS    "conv"

static const char *TAG = "settings";
settings_t g_cfg;

void settings_defaults(settings_t *s)
{
    memset(s, 0, sizeof *s);
    s->magic = MAGIC;
    strcpy(s->hostname, "pylon-conv");
    strcpy(s->mqtt_base, "pylon_conv");
    strcpy(s->ap_pass, "pylon1234");
    strcpy(s->web_user, "admin");
    strcpy(s->web_pass, "admin");
    s->mqtt_enabled     = 0;
    s->inv_baud         = 9600;
    s->master_adr       = 0x02;
    s->stale_reply      = 0;
    s->fill_temps       = 1;
    s->data_max_age_ms  = 10000;
    s->cycles_value     = 0;
    s->mqtt_interval_s  = 5;
    s->can_loss_reboot_s = 300;
    s->inv_loss_reboot_s = 600;
    strcpy(s->mfg_name, "Pylon");
}

void settings_load(void)
{
    settings_defaults(&g_cfg);
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READONLY, &h) != ESP_OK) return;
    settings_t tmp;
    size_t len = sizeof tmp;
    if (nvs_get_blob(h, "cfg", &tmp, &len) == ESP_OK && len == sizeof tmp && tmp.magic == MAGIC) {
        g_cfg = tmp;
    } else {
        ESP_LOGW(TAG, "no valid settings in NVS, using defaults");
    }
    nvs_close(h);
}

int settings_save(const settings_t *s)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) return -1;
    int rc = (nvs_set_blob(h, "cfg", s, sizeof *s) == ESP_OK && nvs_commit(h) == ESP_OK) ? 0 : -1;
    nvs_close(h);
    return rc;
}

void settings_erase_net(void)
{
    settings_t s = g_cfg;
    s.wifi_ssid[0] = 0;
    s.wifi_pass[0] = 0;
    s.mqtt_uri[0] = 0;
    s.mqtt_user[0] = 0;
    s.mqtt_pass[0] = 0;
    s.mqtt_enabled = 0;
    strcpy(s.ap_pass, "pylon1234");     /* button reset also restores access defaults */
    strcpy(s.web_user, "admin");
    strcpy(s.web_pass, "admin");
    settings_save(&s);
}

void settings_set_reboot_reason(const char *why)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, "rr", why);
    nvs_commit(h);
    nvs_close(h);
}

void settings_take_reboot_reason(char *buf, size_t n)
{
    buf[0] = 0;
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) return;
    size_t len = n;
    if (nvs_get_str(h, "rr", buf, &len) != ESP_OK) buf[0] = 0;
    nvs_erase_key(h, "rr");
    nvs_commit(h);
    nvs_close(h);
}
