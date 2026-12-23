/*
 * Wi-Fi manager.
 *  - no credentials          -> AP "PylonConv-XXXX" (WPA2) + captive DNS, STA idle
 *  - credentials, connected  -> STA only (AP is switched off 15 s after the link is up)
 *  - credentials, link lost  -> keeps retrying; after 30 s the AP + captive DNS come back
 * Runs in its own low-priority task on core 0, never touches the RS485 task.
 */
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "lwip/sockets.h"
#include "net.h"
#include "settings.h"
#include "app_config.h"

static const char *TAG = "net";

static esp_netif_t *s_sta, *s_ap;
static volatile bool s_connected, s_ap_on;
static int64_t s_disc_since, s_conn_since, s_last_try;
static char s_ap_ssid[24];

/* ---------------------------------------------------------------- captive DNS */
static volatile bool s_dns_run;
static TaskHandle_t s_dns_task;

static void dns_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) { s_dns_task = NULL; vTaskDelete(NULL); return; }
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(53), .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (bind(sock, (struct sockaddr *)&a, sizeof a) < 0) {
        close(sock); s_dns_task = NULL; vTaskDelete(NULL); return;
    }
    struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);

    uint8_t ip[4] = { 192, 168, 4, 1 };
    esp_netif_ip_info_t info;
    if (s_ap && esp_netif_get_ip_info(s_ap, &info) == ESP_OK) memcpy(ip, &info.ip.addr, 4);

    uint8_t buf[320];
    while (s_dns_run) {
        struct sockaddr_in from; socklen_t fl = sizeof from;
        int n = recvfrom(sock, buf, sizeof buf - 16, 0, (struct sockaddr *)&from, &fl);
        if (n < 12 || (buf[2] & 0x80)) continue;                 /* not a query */
        int p = 12;
        while (p < n && buf[p]) p += buf[p] + 1;                 /* skip QNAME labels */
        p += 1 + 4;                                              /* root + QTYPE + QCLASS */
        if (p > n) continue;
        uint16_t qtype = (uint16_t)((buf[p - 4] << 8) | buf[p - 3]);
        buf[2] = 0x81; buf[3] = 0x80;                            /* response, RD, RA */
        buf[4] = 0; buf[5] = 1;                                  /* QDCOUNT */
        buf[6] = 0; buf[7] = (qtype == 1) ? 1 : 0;               /* ANCOUNT: only A gets an answer */
        buf[8] = buf[9] = buf[10] = buf[11] = 0;
        int len = p;
        if (qtype == 1) {
            static const uint8_t hdr[] = { 0xC0, 0x0C, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4 };
            memcpy(buf + len, hdr, sizeof hdr); len += sizeof hdr;
            memcpy(buf + len, ip, 4); len += 4;
        }
        sendto(sock, buf, len, 0, (struct sockaddr *)&from, fl);
    }
    close(sock);
    s_dns_task = NULL;
    vTaskDelete(NULL);
}

static void dns_start(void)
{
    s_dns_run = true;
    if (!s_dns_task) xTaskCreatePinnedToCore(dns_task, "dns", 3072, NULL, 3, &s_dns_task, NET_CORE);
}

static void dns_stop(void) { s_dns_run = false; }

/* ---------------------------------------------------------------- AP / STA control */
static bool has_creds(void) { return g_cfg.wifi_ssid[0] != 0; }

static void ap_up(void)
{
    if (s_ap_on) return;
    wifi_config_t ap = { 0 };
    snprintf((char *)ap.ap.ssid, sizeof ap.ap.ssid, "%s", s_ap_ssid);
    ap.ap.ssid_len = (uint8_t)strlen(s_ap_ssid);
    ap.ap.channel = 1;
    size_t pl = strnlen(g_cfg.ap_pass, 63);
    if (pl >= 8) {
        memcpy(ap.ap.password, g_cfg.ap_pass, pl);
        ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    } else {
        ap.ap.authmode = WIFI_AUTH_OPEN;       /* only if the password was cleared by hand */
    }
    ap.ap.max_connection = 4;
    esp_wifi_set_mode(WIFI_MODE_APSTA);
    esp_wifi_set_config(WIFI_IF_AP, &ap);
    dns_start();
    s_ap_on = true;
    ESP_LOGW(TAG, "config AP '%s' up (http://192.168.4.1/)", s_ap_ssid);
}

static void ap_down(void)
{
    if (!s_ap_on) return;
    dns_stop();
    esp_wifi_set_mode(WIFI_MODE_STA);
    s_ap_on = false;
    ESP_LOGI(TAG, "config AP down");
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        /* failed connect attempts raise this event too: only a real link loss may restart the AP timer */
        if (s_connected) s_disc_since = now_ms();
        s_connected = false;
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        s_connected = true;
        s_conn_since = now_ms();
        ESP_LOGI(TAG, "got IP");
    }
}

static void net_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        int64_t now = now_ms();
        if (!has_creds()) { ap_up(); continue; }
        if (s_connected) {
            if (s_ap_on && now - s_conn_since > 15000) ap_down();
        } else {
            if (now - s_last_try > 5000) { esp_wifi_connect(); s_last_try = now; }   /* errors ignored: already connecting */
            if (!s_ap_on && now - s_disc_since > 30000) ap_up();
        }
    }
}

void net_start(void)
{
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_ap_ssid, sizeof s_ap_ssid, "PylonConv-%02X%02X", mac[4], mac[5]);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_sta = esp_netif_create_default_wifi_sta();
    s_ap  = esp_netif_create_default_wifi_ap();
    esp_netif_set_hostname(s_sta, g_cfg.hostname);

    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&ic));
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));

    wifi_config_t sta = { 0 };
    memcpy(sta.sta.ssid, g_cfg.wifi_ssid, strnlen(g_cfg.wifi_ssid, sizeof sta.sta.ssid));
    memcpy(sta.sta.password, g_cfg.wifi_pass, strnlen(g_cfg.wifi_pass, sizeof sta.sta.password - 1));
    sta.sta.pmf_cfg.capable = true;
    sta.sta.pmf_cfg.required = false;

    s_disc_since = s_last_try = now_ms();
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);
    if (has_creds()) esp_wifi_connect();
    else ap_up();

    xTaskCreatePinnedToCore(net_task, "net", 4096, NULL, 4, NULL, NET_CORE);
}

bool net_sta_connected(void) { return s_connected; }
bool net_ap_active(void)     { return s_ap_on; }

int net_rssi(void)
{
    wifi_ap_record_t r;
    return (s_connected && esp_wifi_sta_get_ap_info(&r) == ESP_OK) ? r.rssi : 0;
}

static void ip_str(esp_netif_t *n, char *buf, size_t sz)
{
    esp_netif_ip_info_t i;
    buf[0] = 0;
    if (n && esp_netif_get_ip_info(n, &i) == ESP_OK && i.ip.addr)
        snprintf(buf, sz, IPSTR, IP2STR(&i.ip));
}

void net_get_ip(char *buf, size_t n)    { ip_str(s_connected ? s_sta : NULL, buf, n); }
void net_get_ap_ip(char *buf, size_t n) { ip_str(s_ap, buf, n); }
