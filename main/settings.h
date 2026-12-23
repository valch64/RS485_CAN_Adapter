#pragma once
#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint32_t magic;

    char     wifi_ssid[33];
    char     wifi_pass[65];
    char     hostname[32];
    char     ap_pass[65];      /* WPA2 password of the config AP (8..63 chars) */
    char     web_user[32];     /* HTTP Basic auth of the config page / OTA */
    char     web_pass[64];     /* empty = no auth */

    uint8_t  mqtt_enabled;
    char     mqtt_uri[96];     /* mqtt://host:1883 */
    char     mqtt_user[48];
    char     mqtt_pass[64];
    char     mqtt_base[48];    /* topic prefix */

    uint32_t inv_baud;
    uint8_t  master_adr;        /* 0x02 = master of group 0 */
    uint8_t  stale_reply;       /* CAN data stale: 0 = stay silent, 1 = answer RTN 0x91 */
    uint8_t  fill_temps;        /* MOSFET/BMS temperature missing in CAN: 1 = copy cell temp, 0 = FFFF */
    uint16_t data_max_age_ms;   /* CAN data older than this is never sent to the inverter */
    uint16_t cycles_value;      /* cycle counter reported to the inverter (CAN has none) */
    uint16_t mqtt_interval_s;
    uint16_t can_loss_reboot_s; /* reboot if no CAN frame for this long; 0 = off */
    uint16_t inv_loss_reboot_s; /* reboot if no valid inverter frame for this long; 0 = off */
    char     dev_name[11];      /* 60h device name; empty = model name from CAN */
    char     mfg_name[21];      /* 60h manufacturer name */
} settings_t;

extern settings_t g_cfg;      /* read-only after settings_load(); changes need reboot */

void settings_load(void);
int  settings_save(const settings_t *s);
void settings_defaults(settings_t *s);
void settings_erase_net(void);

void settings_set_reboot_reason(const char *why);
void settings_take_reboot_reason(char *buf, size_t n);   /* reads and clears */
