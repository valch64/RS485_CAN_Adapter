#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_log.h"
#include "esp_system.h"
#include "web.h"
#include "net.h"
#include "can_rx.h"
#include "responder.h"
#include "pylon_resp.h"
#include "settings.h"
#include "app_config.h"
#include "mqtt_ha.h"

static const char *TAG = "web";

/* ------------------------------------------------------------ helpers */
static void send_fmt(httpd_req_t *req, const char *fmt, ...)
{
    char b[1024];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (n > 0) httpd_resp_send_chunk(req, b, n < (int)sizeof b ? n : (int)sizeof b - 1);
}

static void esc(char *d, size_t cap, const char *s)
{
    size_t o = 0;
    for (; *s && o + 8 < cap; s++) {
        switch (*s) {
        case '<':  o += (size_t)snprintf(d + o, cap - o, "&lt;");   break;
        case '>':  o += (size_t)snprintf(d + o, cap - o, "&gt;");   break;
        case '&':  o += (size_t)snprintf(d + o, cap - o, "&amp;");  break;
        case '\'': o += (size_t)snprintf(d + o, cap - o, "&#39;");  break;
        case '"':  o += (size_t)snprintf(d + o, cap - o, "&quot;"); break;
        default:   d[o++] = *s;
        }
    }
    d[o] = 0;
}

static void field(httpd_req_t *req, const char *label, const char *name, const char *type,
                  const char *val, const char *ph)
{
    char e[700], p[160];
    esc(e, sizeof e, val);
    esc(p, sizeof p, ph);
    send_fmt(req, "<label>%s<input name='%s' type='%s' value='%s' placeholder='%s'></label>",
             label, name, type, e, p);
}

static void field_u(httpd_req_t *req, const char *label, const char *name, unsigned v)
{
    char s[16];
    snprintf(s, sizeof s, "%u", v);
    field(req, label, name, "number", s, "");
}

static int hexd(char c) { return isdigit((unsigned char)c) ? c - '0' : (tolower((unsigned char)c) - 'a' + 10); }

static bool form_get(const char *body, const char *key, char *out, size_t cap)
{
    size_t kl = strlen(key);
    const char *p = body;
    while (p && *p) {
        if (!strncmp(p, key, kl) && p[kl] == '=') {
            p += kl + 1;
            size_t o = 0;
            while (*p && *p != '&' && o + 1 < cap) {
                if (*p == '+') out[o++] = ' ';
                else if (*p == '%' && isxdigit((unsigned char)p[1]) && isxdigit((unsigned char)p[2])) {
                    out[o++] = (char)(hexd(p[1]) * 16 + hexd(p[2]));
                    p += 2;
                } else out[o++] = *p;
                p++;
            }
            out[o] = 0;
            return true;
        }
        p = strchr(p, '&');
        if (p) p++;
    }
    return false;
}

static void cpy(char *dst, size_t cap, const char *src)
{
    strncpy(dst, src, cap - 1);
    dst[cap - 1] = 0;
}

static void cpy_safe_id(char *dst, size_t cap, const char *src)   /* hostname / mqtt base: [A-Za-z0-9_-/] */
{
    size_t o = 0;
    for (; *src && o + 1 < cap; src++)
        dst[o++] = (isalnum((unsigned char)*src) || *src == '_' || *src == '-' || *src == '/') ? *src : '_';
    dst[o] = 0;
}

/* ---- HTTP Basic auth ---- */
static int b64v(char c)
{
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

static size_t b64dec(const char *s, char *out, size_t cap)
{
    uint32_t acc = 0;
    int bits = 0;
    size_t o = 0;
    for (; *s && *s != '='; s++) {
        int v = b64v(*s);
        if (v < 0) return 0;
        acc = (acc << 6) | (uint32_t)v;
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            if (o + 1 >= cap) return 0;
            out[o++] = (char)((acc >> bits) & 0xFF);
        }
    }
    out[o] = 0;
    return o;
}

static bool auth(httpd_req_t *req)
{
    if (!g_cfg.web_pass[0]) return true;
    char h[200], dec[140], exp[140];
    if (httpd_req_get_hdr_value_str(req, "Authorization", h, sizeof h) == ESP_OK &&
        !strncmp(h, "Basic ", 6) && b64dec(h + 6, dec, sizeof dec)) {
        snprintf(exp, sizeof exp, "%s:%s", g_cfg.web_user, g_cfg.web_pass);
        if (!strcmp(dec, exp)) return true;
    }
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"Pylon converter\"");
    httpd_resp_set_hdr(req, "Connection", "close");
    httpd_resp_send(req, "Unauthorized", HTTPD_RESP_USE_STRLEN);
    return false;
}

static unsigned num(const char *body, const char *key, unsigned def, unsigned lo, unsigned hi)
{
    char t[16];
    if (!form_get(body, key, t, sizeof t) || !t[0]) return def;
    unsigned long v = strtoul(t, NULL, 0);
    return v < lo ? lo : (v > hi ? hi : (unsigned)v);
}

static void reboot_later(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(800));
    esp_restart();
}

/* ------------------------------------------------------------ pages */
static const char PAGE_HEAD[] =
"<!doctype html><html><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'><title>Pylon converter</title>"
"<style>body{font-family:sans-serif;max-width:640px;margin:1em auto;padding:0 1em}"
"label{display:block;margin:.5em 0;font-size:.9em}input{display:block;width:100%;box-sizing:border-box;padding:.4em}"
"input[type=checkbox]{display:inline;width:auto}fieldset{margin:1em 0}button{padding:.6em 1.2em}"
"#st{background:#eef;padding:.6em;border-radius:6px;font-family:monospace;font-size:.85em;white-space:pre-wrap}"
"@media(prefers-color-scheme:dark){body{background:#111;color:#ddd}#st{background:#223}input{background:#222;color:#ddd;border:1px solid #555}}"
"</style></head><body><h2>Pylon V3.5 &#8644; legacy converter</h2><div id='st'>...</div>";

static const char PAGE_TAIL[] =
"<fieldset><legend>OTA (.bin)</legend><input type='file' id='f' accept='.bin'>"
"<p><button type='button' onclick='ota()'>Загрузить прошивку</button> "
"<progress id='p' value='0' max='100'></progress> <span id='m'></span></p></fieldset>"
"<form method='post' action='/reboot'><button>Перезагрузить</button></form>"
"<script>"
"function ota(){var f=document.getElementById('f').files[0];if(!f)return;var x=new XMLHttpRequest();"
"x.open('POST','/ota');x.upload.onprogress=function(e){document.getElementById('p').value=100*e.loaded/e.total};"
"x.onload=function(){document.getElementById('m').textContent=x.responseText+' (перезагрузка)'};"
"x.onerror=function(){document.getElementById('m').textContent='ошибка'};x.send(f)}"
"function u(){fetch('/status').then(function(r){return r.json()}).then(function(j){"
"document.getElementById('st').textContent="
"'FW '+j.fw+'  uptime '+j.up+'s  reset: '+j.rst+'\\n'"
"+'IP '+j.ip+'  RSSI '+j.rssi+'  MQTT '+(j.mqtt?'ok':'-')+'  AP '+(j.ap?'on':'off')+'\\n'"
"+'inverter frame age: '+j.inv_age+' ms   CAN frame age: '+j.can_age+' ms   CAN: '+j.can+'\\n'"
"+(j.valid?('V '+j.v+'  I '+j.i+'  SOC '+j.soc+'%\\n'):'no battery data yet\\n')"
"+'60h:'+j.r60+' 61h:'+j.r61+' 62h:'+j.r62+' 63h:'+j.r63+' 92h:'+j.r92+' other:'+j.unsup+' stale:'+j.stale+' bad:'+j.bad+' ign:'+j.ign"
"}).catch(function(){})}setInterval(u,2000);u();"
"</script></body></html>";

static esp_err_t root_get(httpd_req_t *req)
{
    if (!auth(req)) return ESP_OK;
    const settings_t *c = &g_cfg;
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_send_chunk(req, PAGE_HEAD, HTTPD_RESP_USE_STRLEN);
    send_fmt(req, "<form method='post' action='/save'>");

    send_fmt(req, "<fieldset><legend>Wi-Fi</legend>");
    field(req, "SSID", "ssid", "text", c->wifi_ssid, "");
    field(req, "Пароль", "wpass", "password", "", c->wifi_pass[0] ? "(не менять)" : "");
    field(req, "Имя хоста", "host", "text", c->hostname, "");
    field(req, "Пароль точки доступа (8-63 символа)", "appass", "password", "", "(не менять)");
    send_fmt(req, "</fieldset><fieldset><legend>Доступ к странице настроек</legend>");
    field(req, "Логин", "wuser", "text", c->web_user, "");
    field(req, "Пароль", "wpw", "password", "", "(не менять)");
    send_fmt(req, "</fieldset><fieldset><legend>MQTT / Home Assistant</legend>");
    send_fmt(req, "<label><input type='checkbox' name='mq_en' value='1'%s> включить</label>", c->mqtt_enabled ? " checked" : "");
    field(req, "URI брокера", "mq_uri", "text", c->mqtt_uri, "mqtt://192.168.1.10:1883");
    field(req, "Пользователь", "mq_user", "text", c->mqtt_user, "");
    field(req, "Пароль", "mq_pass", "password", "", c->mqtt_pass[0] ? "(не менять)" : "");
    field(req, "Базовый топик", "mq_base", "text", c->mqtt_base, "");
    field_u(req, "Период публикации, с", "mint", c->mqtt_interval_s);

    send_fmt(req, "</fieldset><fieldset><legend>RS485 (инвертор)</legend>");
    field_u(req, "Скорость", "ibaud", c->inv_baud);
    field_u(req, "ADR мастера (десятичное, 2 = 0x02)", "adr", c->master_adr);
    field_u(req, "Макс. возраст данных CAN, мс (старше не отдаём инвертору)", "age", c->data_max_age_ms);
    send_fmt(req, "<label><input type='checkbox' name='stale' value='1'%s> при устаревших данных отвечать кодом ошибки 0x91 (иначе молчать)</label>", c->stale_reply ? " checked" : "");
    send_fmt(req, "<label><input type='checkbox' name='filltemp' value='1'%s> температуру MOSFET/BMS брать равной температуре ячеек (иначе FFFF)</label>", c->fill_temps ? " checked" : "");
    field_u(req, "Счётчик циклов для инвертора (в CAN его нет)", "cyc", c->cycles_value);
    field(req, "Имя устройства (60h, пусто = модель из CAN)", "dname", "text", c->dev_name, "");
    field(req, "Производитель (60h)", "mname", "text", c->mfg_name, "");

    send_fmt(req, "</fieldset><fieldset><legend>Перезагрузка при потере связи</legend>");
    field_u(req, "Нет кадров CAN, с (0 = выкл)", "bloss", c->can_loss_reboot_s);
    field_u(req, "Нет запросов от инвертора, с (0 = выкл)", "iloss", c->inv_loss_reboot_s);
    send_fmt(req, "</fieldset><button>Сохранить и перезагрузить</button></form>");

    httpd_resp_send_chunk(req, PAGE_TAIL, HTTPD_RESP_USE_STRLEN);
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t status_get(httpd_req_t *req)
{
    if (!auth(req)) return ESP_OK;
    static bms_data_t d;
    responder_stats_t r;
    can_rx_get(&d);
    responder_get(&r);
    int64_t now = now_ms();
    char ip[16];
    net_get_ip(ip, sizeof ip);
    char rst[96];
    esc(rst, sizeof rst, g_reset_info);
    static const char *CS[] = { "active", "passive", "bus-off" };

    char b[900];
    int n = snprintf(b, sizeof b,
        "{\"fw\":\"%s\",\"up\":%lld,\"ip\":\"%s\",\"rssi\":%d,\"mqtt\":%d,\"ap\":%d,\"rst\":\"%s\","
        "\"inv_age\":%lld,\"can_age\":%lld,\"can\":\"%s\",\"valid\":%d,\"v\":%.2f,\"i\":%.1f,\"soc\":%d,"
        "\"r60\":%u,\"r61\":%u,\"r62\":%u,\"r63\":%u,\"r92\":%u,\"unsup\":%u,\"stale\":%u,\"bad\":%u,\"ign\":%u}",
        FW_VERSION, (long long)(now / 1000), ip, net_rssi(), mqtt_ha_connected(), net_ap_active(), rst,
        (long long)(now - r.inv_last_ms), (long long)(now - d.last_frame_ms), CS[d.twai_state > 2 ? 0 : d.twai_state],
        d.ana_valid, d.ana_valid ? d.v_cv / 100.0 : 0.0, d.ana_valid ? d.i_da / 10.0 : 0.0, d.soc_valid ? d.soc : 0,
        (unsigned)r.r60, (unsigned)r.r61, (unsigned)r.r62, (unsigned)r.r63, (unsigned)r.r92,
        (unsigned)r.unsupported, (unsigned)r.stale, (unsigned)r.bad, (unsigned)(r.ignored_adr + r.ignored_cid1));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, b, n);
    return ESP_OK;
}

static esp_err_t save_post(httpd_req_t *req)
{
    if (!auth(req)) return ESP_OK;
    if (req->content_len == 0 || req->content_len > 2047) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad length");
        return ESP_FAIL;
    }
    char *body = malloc(req->content_len + 1);
    if (!body) { httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "oom"); return ESP_FAIL; }
    size_t got = 0;
    while (got < req->content_len) {
        int r = httpd_req_recv(req, body + got, req->content_len - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0) { free(body); return ESP_FAIL; }
        got += (size_t)r;
    }
    body[got] = 0;

    settings_t n = g_cfg;
    char t[100];
    if (form_get(body, "ssid", t, sizeof t)) cpy(n.wifi_ssid, sizeof n.wifi_ssid, t);
    if (form_get(body, "wpass", t, sizeof t) && t[0]) cpy(n.wifi_pass, sizeof n.wifi_pass, t);
    if (form_get(body, "host", t, sizeof t) && t[0]) cpy_safe_id(n.hostname, sizeof n.hostname, t);
    if (form_get(body, "appass", t, sizeof t) && t[0]) {
        if (strlen(t) < 8 || strlen(t) > 63) {
            free(body);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "AP password must be 8..63 chars");
            return ESP_FAIL;
        }
        cpy(n.ap_pass, sizeof n.ap_pass, t);
    }
    if (form_get(body, "wuser", t, sizeof t) && t[0]) cpy(n.web_user, sizeof n.web_user, t);
    if (form_get(body, "wpw", t, sizeof t) && t[0]) cpy(n.web_pass, sizeof n.web_pass, t);
    n.mqtt_enabled = form_get(body, "mq_en", t, sizeof t) ? 1 : 0;
    if (form_get(body, "mq_uri", t, sizeof t)) cpy(n.mqtt_uri, sizeof n.mqtt_uri, t);
    if (form_get(body, "mq_user", t, sizeof t)) cpy(n.mqtt_user, sizeof n.mqtt_user, t);
    if (form_get(body, "mq_pass", t, sizeof t) && t[0]) cpy(n.mqtt_pass, sizeof n.mqtt_pass, t);
    if (form_get(body, "mq_base", t, sizeof t) && t[0]) cpy_safe_id(n.mqtt_base, sizeof n.mqtt_base, t);
    n.mqtt_interval_s    = (uint16_t)num(body, "mint", n.mqtt_interval_s, 1, 3600);
    n.inv_baud           = num(body, "ibaud", n.inv_baud, 1200, 230400);
    n.master_adr         = (uint8_t)num(body, "adr", n.master_adr, 1, 254);
    n.data_max_age_ms    = (uint16_t)num(body, "age", n.data_max_age_ms, 500, 60000);
    n.stale_reply        = form_get(body, "stale", t, sizeof t) ? 1 : 0;
    n.fill_temps         = form_get(body, "filltemp", t, sizeof t) ? 1 : 0;
    n.cycles_value       = (uint16_t)num(body, "cyc", n.cycles_value, 0, 65535);
    if (form_get(body, "dname", t, sizeof t)) cpy(n.dev_name, sizeof n.dev_name, t);
    if (form_get(body, "mname", t, sizeof t)) cpy(n.mfg_name, sizeof n.mfg_name, t);
    n.can_loss_reboot_s  = (uint16_t)num(body, "bloss", n.can_loss_reboot_s, 0, 65535);
    n.inv_loss_reboot_s  = (uint16_t)num(body, "iloss", n.inv_loss_reboot_s, 0, 65535);
    free(body);

    if (settings_save(&n) != 0) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "NVS write failed");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_sendstr(req, "<meta charset='utf-8'>Сохранено. Перезагрузка...");
    xTaskCreate(reboot_later, "rbt", 2048, NULL, 5, NULL);
    return ESP_OK;
}

static esp_err_t reboot_post(httpd_req_t *req)
{
    if (!auth(req)) return ESP_OK;
    httpd_resp_sendstr(req, "<meta charset='utf-8'>Перезагрузка...");
    xTaskCreate(reboot_later, "rbt", 2048, NULL, 5, NULL);
    return ESP_OK;
}

static esp_err_t ota_post(httpd_req_t *req)
{
    if (!auth(req)) return ESP_OK;
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    esp_ota_handle_t h;
    if (!part || req->content_len == 0 ||
        esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota begin failed");
        return ESP_FAIL;
    }
    char *buf = malloc(1024);
    if (!buf) { esp_ota_abort(h); httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "oom"); return ESP_FAIL; }

    size_t remaining = req->content_len;
    int tmo = 0;
    bool ok = true;
    while (remaining > 0) {
        int r = httpd_req_recv(req, buf, remaining > 1024 ? 1024 : remaining);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) { if (++tmo > 10) { ok = false; break; } continue; }
        tmo = 0;
        if (r <= 0 || esp_ota_write(h, buf, (size_t)r) != ESP_OK) { ok = false; break; }
        remaining -= (size_t)r;
    }
    free(buf);
    if (!ok) { esp_ota_abort(h); httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota write failed"); return ESP_FAIL; }
    if (esp_ota_end(h) != ESP_OK || esp_ota_set_boot_partition(part) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "image invalid");
        return ESP_FAIL;
    }
    ESP_LOGW(TAG, "OTA ok -> %s, rebooting", part->label);
    httpd_resp_sendstr(req, "OK");
    xTaskCreate(reboot_later, "rbt", 2048, NULL, 5, NULL);
    return ESP_OK;
}

/* Captive portal: any unknown URL asked with a foreign Host header is redirected to our page */
static esp_err_t portal_get(httpd_req_t *req)
{
    char host[64] = "";
    httpd_req_get_hdr_value_str(req, "Host", host, sizeof host);
    char ap[16], sta[16];
    net_get_ap_ip(ap, sizeof ap);
    net_get_ip(sta, sizeof sta);
    bool ours = !host[0] ||
                (ap[0]  && !strncmp(host, ap,  strlen(ap))) ||
                (sta[0] && !strncmp(host, sta, strlen(sta))) ||
                !strncmp(host, g_cfg.hostname, strlen(g_cfg.hostname));
    if (ours) { httpd_resp_send_404(req); return ESP_OK; }
    char url[48];
    snprintf(url, sizeof url, "http://%s/", ap[0] ? ap : "192.168.4.1");
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", url);
    httpd_resp_send(req, "", 0);
    return ESP_OK;
}

void web_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.max_uri_handlers = 10;
    cfg.max_open_sockets = 5;
    cfg.stack_size = 8192;
    cfg.lru_purge_enable = true;
    cfg.core_id = NET_CORE;

    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &cfg) != ESP_OK) { ESP_LOGE(TAG, "httpd start failed"); return; }

    static const httpd_uri_t uris[] = {
        { .uri = "/",       .method = HTTP_GET,  .handler = root_get },
        { .uri = "/status", .method = HTTP_GET,  .handler = status_get },
        { .uri = "/save",   .method = HTTP_POST, .handler = save_post },
        { .uri = "/ota",    .method = HTTP_POST, .handler = ota_post },
        { .uri = "/reboot", .method = HTTP_POST, .handler = reboot_post },
        { .uri = "/*",      .method = HTTP_GET,  .handler = portal_get },   /* must stay last */
    };
    for (size_t i = 0; i < sizeof uris / sizeof uris[0]; i++) httpd_register_uri_handler(srv, &uris[i]);
}
