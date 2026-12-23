/*
 * MQTT + Home Assistant MQTT discovery.
 *
 * Topics (base = settings "mqtt_base"):
 *   <base>/status      online/offline   (retained, LWT)         - device alive
 *   <base>/bat_status  online/offline   (retained)              - CAN data fresh (<30 s)
 *   <base>/state       JSON with battery data
 *   <base>/module/<n>  JSON with the highest/lowest cell of module n (1..15), cells are numbered from 1:
 *                      {"cmax":3.481,"cmax_n":10,"cmin":3.454,"cmin_n":1,"cdelta":27}
 *   <base>/diag        JSON with converter diagnostics
 *
 * Runs in its own task. All publishing uses the non-blocking esp_mqtt_client_enqueue(),
 * and it only reads a snapshot of the CAN data and responder stats, so it can never delay the RS485 task.
 */
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "mqtt_client.h"
#include "mqtt_ha.h"
#include "can_rx.h"
#include "bms_range.h"
#include "responder.h"
#include "net.h"
#include "settings.h"
#include "app_config.h"

static const char *TAG = "mqtt";

#define BAT_FRESH_MS 30000

static esp_mqtt_client_handle_t s_cli;
static volatile bool s_connected, s_need_online, s_need_disc;
static char s_node[24];
static char t_status[96], t_bat[96], t_state[96], t_diag[96];
static char s_dev[320];
static char s_pl[1024];
static char s_state[1536];

enum { F_BIN = 1, F_DIAG = 2, F_OFF = 4, F_BAT = 8 };

typedef struct {
    const char *id, *name, *unit, *dcls, *scls, *tpl;
    uint8_t flags;
} ent_t;

/* ---- battery entities (topic <base>/state), all from CAN ---- */
static const ent_t BAT_ENTS[] = {
    { "v",      "Voltage",               "V",  "voltage",  "measurement", "{{ value_json.v }}",      F_BAT },
    { "i",      "Current",               "A",  "current",  "measurement", "{{ value_json.i }}",      F_BAT },
    { "p",      "Power",                 "W",  "power",    "measurement", "{{ value_json.p }}",      F_BAT },
    { "soc",    "State of charge",       "%",  "battery",  "measurement", "{{ value_json.soc }}",    F_BAT },
    { "soh",    "State of health",       "%",  NULL,       "measurement", "{{ value_json.soh }}",    F_BAT },
    { "rem",    "Remaining capacity",    "Ah", NULL,       "measurement", "{{ value_json.rem }}",    F_BAT },
    { "cap",    "Total capacity",        "Ah", NULL,       "measurement", "{{ value_json.cap }}",    F_BAT | F_DIAG },
    { "tavg",   "Cell temperature avg",  "\xC2\xB0""C", "temperature", "measurement", "{{ value_json.tavg }}", F_BAT },
    { "tmin",   "Cell temperature min",  "\xC2\xB0""C", "temperature", "measurement", "{{ value_json.tmin }}", F_BAT },
    { "tmax",   "Cell temperature max",  "\xC2\xB0""C", "temperature", "measurement", "{{ value_json.tmax }}", F_BAT },
    { "cmax",   "Cell voltage max",      "V",  "voltage",  "measurement", "{{ value_json.cmax }}",   F_BAT },
    { "cmin",   "Cell voltage min",      "V",  "voltage",  "measurement", "{{ value_json.cmin }}",   F_BAT },
    { "cdelta", "Cell voltage delta",    "mV", "voltage",  "measurement", "{{ value_json.cdelta }}", F_BAT },
    { "chg_v",  "Charge voltage limit",  "V",  "voltage",  "measurement", "{{ value_json.chg_v }}", F_BAT },
    { "dis_v",  "Discharge voltage limit","V", "voltage",  "measurement", "{{ value_json.dis_v }}", F_BAT },
    { "chg_a",  "Charge current limit",  "A",  "current",  "measurement", "{{ value_json.chg_a }}", F_BAT },
    { "dis_a",  "Discharge current limit","A", "current",  "measurement", "{{ value_json.dis_a }}", F_BAT },
    { "chg_en", "Charge enabled",        NULL, NULL,       NULL,          "{{ value_json.chg_en }}", F_BAT | F_BIN },
    { "dis_en", "Discharge enabled",     NULL, NULL,       NULL,          "{{ value_json.dis_en }}", F_BAT | F_BIN },
    { "force",  "Charge immediately",    NULL, NULL,       NULL,          "{{ value_json.force }}",  F_BAT | F_BIN },
    { "full",   "Full charge request",   NULL, NULL,       NULL,          "{{ value_json.full }}",   F_BAT | F_BIN },
    { "prot",   "Protection",            NULL, NULL,       NULL,          "{{ value_json.prot }}",   F_BAT },
    { "alm",    "Alarm",                 NULL, NULL,       NULL,          "{{ value_json.alm }}",    F_BAT },
    { "mods",   "Modules",               NULL, NULL,       "measurement", "{{ value_json.mods }}",   F_BAT | F_DIAG },
    { "model",  "Model",                 NULL, NULL,       NULL,          "{{ value_json.model }}",  F_BAT | F_DIAG },
    { "fw",     "BMS firmware",          NULL, NULL,       NULL,          "{{ value_json.fw }}",     F_BAT | F_DIAG },
};

/* ---- diagnostics (topic <base>/diag) ---- */
static const ent_t DIAG_ENTS[] = {
    { "inv_link", "Inverter link",   NULL, "connectivity", NULL,   "{{ value_json.inv_link }}", F_DIAG | F_BIN },
    { "can_link", "CAN link",        NULL, "connectivity", NULL,   "{{ value_json.can_link }}", F_DIAG | F_BIN },
    { "up",       "Uptime",          "s",  "duration", "total_increasing", "{{ value_json.up }}", F_DIAG },
    { "rssi",     "Wi-Fi RSSI",      "dBm","signal_strength", "measurement", "{{ value_json.rssi }}", F_DIAG },
    { "heap",     "Free heap",       "B",  NULL, "measurement", "{{ value_json.heap }}",  F_DIAG },
    { "rst",      "Last reset",      NULL, NULL, NULL,          "{{ value_json.rst }}",   F_DIAG },
    { "age",      "CAN frame age",   "ms", NULL, "measurement", "{{ value_json.age }}",   F_DIAG },
    { "canst",    "CAN bus state",   NULL, NULL, NULL,          "{{ value_json.canst }}", F_DIAG },
    { "canerr",   "CAN bus errors",  NULL, NULL, "total_increasing", "{{ value_json.canerr }}", F_DIAG },
    { "r61",      "Answered 61h",    NULL, NULL, "total_increasing", "{{ value_json.r61 }}", F_DIAG },
    { "r63",      "Answered 63h",    NULL, NULL, "total_increasing", "{{ value_json.r63 }}", F_DIAG },
    { "rall",     "RS485 requests",  NULL, NULL, "total_increasing", "{{ value_json.rall }}", F_DIAG },
    { "stale",    "Not answered (stale data)", NULL, NULL, "total_increasing", "{{ value_json.stale }}", F_DIAG },
    { "bad",      "Bad frames",      NULL, NULL, "total_increasing", "{{ value_json.bad }}", F_DIAG },
};

/* ---- per-module entities (topic <base>/module/<n>), announced when the module is first seen on CAN ---- */
static const ent_t MOD_ENTS[] = {
    { "cmax",   "cell voltage max",   "V",  "voltage", "measurement", "{{ value_json.cmax }}",   F_BAT },
    { "cmax_n", "max voltage cell",   NULL, NULL,      NULL,          "{{ value_json.cmax_n }}", F_BAT },
    { "cmin",   "cell voltage min",   "V",  "voltage", "measurement", "{{ value_json.cmin }}",   F_BAT },
    { "cmin_n", "min voltage cell",   NULL, NULL,      NULL,          "{{ value_json.cmin_n }}", F_BAT },
    { "cdelta", "cell voltage delta", "mV", "voltage", "measurement", "{{ value_json.cdelta }}", F_BAT },
};

/* ---------------------------------------------------------------- helpers */
static int pub(const char *topic, const char *payload, int qos, int retain)
{
    return esp_mqtt_client_enqueue(s_cli, topic, payload, 0, qos, retain, true);
}

static void build_dev(void)
{
    char ip[16];
    net_get_ip(ip, sizeof ip);
    snprintf(s_dev, sizeof s_dev,
        "{\"ids\":[\"%s\"],\"name\":\"%s\",\"mf\":\"DIY\",\"mdl\":\"Pylon V3.5 to legacy RS485 converter\","
        "\"sw\":\"%s\"%s%s%s}",
        s_node, g_cfg.hostname, FW_VERSION,
        ip[0] ? ",\"cu\":\"http://" : "", ip, ip[0] ? "/\"" : "");
}

/* expire_s: entity becomes unavailable if not updated for this long, 0 = never */
static void disc(const ent_t *e, const char *st, unsigned expire_s)
{
    char topic[128], extra[320];
    int o = 0;
    extra[0] = 0;
    if (e->unit) o += snprintf(extra + o, sizeof extra - o, ",\"unit_of_meas\":\"%s\"", e->unit);
    if (e->dcls) o += snprintf(extra + o, sizeof extra - o, ",\"dev_cla\":\"%s\"", e->dcls);
    if (e->scls) o += snprintf(extra + o, sizeof extra - o, ",\"stat_cla\":\"%s\"", e->scls);
    if (e->flags & F_DIAG) o += snprintf(extra + o, sizeof extra - o, ",\"ent_cat\":\"diagnostic\"");
    if (e->flags & F_OFF) o += snprintf(extra + o, sizeof extra - o, ",\"en\":false");
    if (e->flags & F_BIN) o += snprintf(extra + o, sizeof extra - o, ",\"pl_on\":\"ON\",\"pl_off\":\"OFF\"");
    if (expire_s) o += snprintf(extra + o, sizeof extra - o, ",\"exp_aft\":%u", expire_s);
    (void)o;

    const char *comp = (e->flags & F_BIN) ? "binary_sensor" : "sensor";
    snprintf(topic, sizeof topic, "homeassistant/%s/%s/%s/config", comp, s_node, e->id);
    snprintf(s_pl, sizeof s_pl,
        "{\"name\":\"%s\",\"uniq_id\":\"%s_%s\",\"stat_t\":\"%s\",\"val_tpl\":\"%s\",\"has_entity_name\":true%s,"
        "\"avty\":[{\"t\":\"%s\"}%s%s%s],\"avty_mode\":\"all\",\"dev\":%s}",
        e->name, s_node, e->id, st, e->tpl, extra,
        t_status,
        (e->flags & F_BAT) ? ",{\"t\":\"" : "", (e->flags & F_BAT) ? t_bat : "", (e->flags & F_BAT) ? "\"}" : "",
        s_dev);
    pub(topic, s_pl, 1, 1);
    vTaskDelay(pdMS_TO_TICKS(15));       /* do not flood the outbox */
}

static void discovery_all(void)
{
    build_dev();
    for (size_t i = 0; i < sizeof DIAG_ENTS / sizeof DIAG_ENTS[0]; i++) disc(&DIAG_ENTS[i], t_diag, 0);
    for (size_t i = 0; i < sizeof BAT_ENTS / sizeof BAT_ENTS[0]; i++) disc(&BAT_ENTS[i], t_state, 0);
}

static void module_topic(char *t, size_t cap, int n) { snprintf(t, cap, "%s/module/%d", g_cfg.mqtt_base, n); }

static void discovery_module(int n)
{
    char topic[96], id[16], name[40];
    module_topic(topic, sizeof topic, n);
    /* a module can drop off the bus while the rest of the battery stays online */
    unsigned expire = g_cfg.mqtt_interval_s * 3u + BAT_FRESH_MS / 1000;
    for (size_t i = 0; i < sizeof MOD_ENTS / sizeof MOD_ENTS[0]; i++) {
        ent_t e = MOD_ENTS[i];
        snprintf(id, sizeof id, "m%d_%s", n, MOD_ENTS[i].id);
        snprintf(name, sizeof name, "Module %d %s", n, MOD_ENTS[i].name);
        e.id = id;
        e.name = name;
        disc(&e, topic, expire);
    }
}

/* *announced: bit n-1 = discovery of module n already sent on this connection */
static void publish_modules(const bms_data_t *d, uint16_t *announced)
{
    int64_t now = now_ms();
    for (int n = 1; n <= BMS_MAX_MODULES; n++) {
        const bms_module_t *m = &d->mod[n - 1];
        if (!m->valid || now - m->ms >= BAT_FRESH_MS) continue;
        if (!(*announced & (1u << (n - 1)))) {
            discovery_module(n);
            *announced |= (uint16_t)(1u << (n - 1));
        }
        char topic[96], pl[128];
        module_topic(topic, sizeof topic, n);
        snprintf(pl, sizeof pl, "{\"cmax\":%.3f,\"cmax_n\":%d,\"cmin\":%.3f,\"cmin_n\":%d,\"cdelta\":%d}",
                 m->vmax_mv / 1000.0, m->imax + 1, m->vmin_mv / 1000.0, m->imin + 1, m->vmax_mv - m->vmin_mv);
        pub(topic, pl, 0, 0);
    }
}

static void publish_state(const bms_data_t *d)
{
    float v = d->v_cv / 100.0f, i = d->i_da / 10.0f;
    uint32_t cap = d->cap_valid ? d->cap_ah : (d->fw_valid ? d->fw_cap_ah : (d->v70d_valid ? d->cap_ah_70d : 0));
    size_t o = 0;
#define AP(...) do { if (o < sizeof s_state) o += (size_t)snprintf(s_state + o, sizeof s_state - o, __VA_ARGS__); } while (0)
    AP("{\"v\":%.2f,\"i\":%.1f,\"p\":%.0f,\"soc\":%u,\"soh\":%u,\"tavg\":%.1f,\"cap\":%lu,\"rem\":%.1f",
       v, i, v * i, d->soc, d->soh, d->t_dc / 10.0, (unsigned long)cap, cap * d->soc / 100.0);
    int64_t now = now_ms();
    uint16_t cmin, cmax;
    int32_t tmin, tmax;
    if (bms_cell_range(d, now, BAT_FRESH_MS, &cmin, &cmax))
        AP(",\"cmax\":%.3f,\"cmin\":%.3f,\"cdelta\":%u", cmax / 1000.0, cmin / 1000.0, (unsigned)(cmax - cmin));
    if (bms_temp_range(d, now, BAT_FRESH_MS, &tmin, &tmax))
        AP(",\"tmin\":%.1f,\"tmax\":%.1f", (tmin - 2731) / 10.0, (tmax - 2731) / 10.0);
    if (d->lim_valid) {
        int da = d->dis_a_da < 0 ? -d->dis_a_da : d->dis_a_da;
        AP(",\"chg_v\":%.1f,\"dis_v\":%.1f,\"chg_a\":%.1f,\"dis_a\":%.1f",
           d->chg_v_dv / 10.0, d->dis_v_dv / 10.0, d->chg_a_da / 10.0, da / 10.0);
    }
    if (d->req_valid) {
        AP(",\"chg_en\":\"%s\",\"dis_en\":\"%s\",\"force\":\"%s\",\"full\":\"%s\"",
           (d->req & 0x80) ? "ON" : "OFF", (d->req & 0x40) ? "ON" : "OFF",
           (d->req & 0x30) ? "ON" : "OFF", (d->req & 0x08) ? "ON" : "OFF");
    }
    if (d->alm_valid) {
        char pr[48] = "", al[48] = "";
        size_t po = 0, ao = 0;
#define ADDF(buf, off, txt) do { off += (size_t)snprintf(buf + off, sizeof buf - off, "%s%s", off ? " " : "", txt); } while (0)
        if (d->p0 & 0x02) ADDF(pr, po, "OV");
        if (d->p0 & 0x04) ADDF(pr, po, "UV");
        if (d->p0 & 0x08) ADDF(pr, po, "OT");
        if (d->p0 & 0x10) ADDF(pr, po, "UT");
        if (d->p0 & 0x80) ADDF(pr, po, "DIS_OC");
        if (d->p1 & 0x01) ADDF(pr, po, "CHG_OC");
        if (d->p1 & 0x08) ADDF(pr, po, "SYS_ERR");
        if (d->a2 & 0x02) ADDF(al, ao, "HV");
        if (d->a2 & 0x04) ADDF(al, ao, "LV");
        if (d->a2 & 0x08) ADDF(al, ao, "HT");
        if (d->a2 & 0x10) ADDF(al, ao, "LT");
        if (d->a2 & 0x80) ADDF(al, ao, "DIS_HC");
        if (d->a3 & 0x01) ADDF(al, ao, "CHG_HC");
        if (d->a3 & 0x08) ADDF(al, ao, "SLAVE_OFF");
#undef ADDF
        AP(",\"prot\":\"%s\",\"alm\":\"%s\",\"mods\":%u", po ? pr : "none", ao ? al : "none", d->modules);
    }
    if (d->model_valid) {
        char m[17];
        size_t k = 0;
        for (; k < 16 && d->model[k]; k++) m[k] = (d->model[k] >= 0x20 && d->model[k] < 0x7F && d->model[k] != '"' && d->model[k] != '\\') ? d->model[k] : '_';
        m[k] = 0;
        AP(",\"model\":\"%s\"", m);
    }
    if (d->fw_valid) AP(",\"fw\":%u", d->fw);
    AP("}");
#undef AP
    pub(t_state, s_state, 0, 0);
}

static void publish_diag(const bms_data_t *d, const responder_stats_t *r, bool can_ok)
{
    int64_t now = now_ms();
    bool inv_ok = (now - r->inv_last_ms) < 60000 && r->frames > 0;
    char rst[96], *q = rst;
    for (const char *p = g_reset_info; *p && q < rst + sizeof rst - 1; p++) *q++ = (*p == '"' || *p == '\\') ? '_' : *p;
    *q = 0;
    static const char *CS[] = { "active", "passive", "bus-off" };
    snprintf(s_state, sizeof s_state,
        "{\"inv_link\":\"%s\",\"can_link\":\"%s\",\"up\":%lld,\"rssi\":%d,\"heap\":%u,\"rst\":\"%s\",\"age\":%lld,"
        "\"canst\":\"%s\",\"canerr\":%u,\"r61\":%u,\"r63\":%u,\"rall\":%u,\"stale\":%u,\"bad\":%u}",
        inv_ok ? "ON" : "OFF", can_ok ? "ON" : "OFF", (long long)(now / 1000), net_rssi(),
        (unsigned)esp_get_free_heap_size(), rst, (long long)(now - d->last_frame_ms),
        CS[d->twai_state > 2 ? 0 : d->twai_state], (unsigned)d->twai_bus_err,
        (unsigned)r->r61, (unsigned)r->r63, (unsigned)r->frames, (unsigned)r->stale, (unsigned)(r->bad + d->garbage));
    pub(t_diag, s_state, 0, 0);
}

/* ---------------------------------------------------------------- client */
static void on_mqtt(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (id == MQTT_EVENT_CONNECTED) {
        s_connected = true;
        s_need_online = s_need_disc = true;
        ESP_LOGI(TAG, "connected");
    } else if (id == MQTT_EVENT_DISCONNECTED) {
        s_connected = false;
        ESP_LOGW(TAG, "disconnected");
    }
}

static void mqtt_task(void *arg)
{
    while (!net_sta_connected()) vTaskDelay(pdMS_TO_TICKS(1000));

    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = g_cfg.mqtt_uri,
        .credentials.username = g_cfg.mqtt_user[0] ? g_cfg.mqtt_user : NULL,
        .credentials.authentication.password = g_cfg.mqtt_pass[0] ? g_cfg.mqtt_pass : NULL,
        .credentials.client_id = s_node,
        .session.keepalive = 30,
        .session.last_will = { .topic = t_status, .msg = "offline", .msg_len = 7, .qos = 1, .retain = 1 },
        .network.reconnect_timeout_ms = 10000,
        .buffer.size = 2048,
        .buffer.out_size = 2048,
        .task.priority = 5,
    };
    s_cli = esp_mqtt_client_init(&cfg);
    if (!s_cli) { ESP_LOGE(TAG, "init failed"); vTaskDelete(NULL); return; }
    esp_mqtt_client_register_event(s_cli, ESP_EVENT_ANY_ID, on_mqtt, NULL);
    esp_mqtt_client_start(s_cli);

    int last_bat = -1;
    uint16_t mod_announced = 0;
    int64_t last_state = 0, last_diag = 0;
    static bms_data_t d;
    responder_stats_t rs;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(500));
        if (!s_connected) continue;

        if (s_need_online) { pub(t_status, "online", 1, 1); s_need_online = false; last_bat = -1; }
        if (s_need_disc)   { s_need_disc = false; mod_announced = 0; discovery_all(); }

        can_rx_get(&d);
        responder_get(&rs);
        int64_t now = now_ms();
        bool can_ok = (now - d.last_frame_ms) < BAT_FRESH_MS;
        bool bat_ok = can_ok && d.ana_valid && d.soc_valid && (now - d.ana_ms) < BAT_FRESH_MS;

        if ((int)bat_ok != last_bat) {
            pub(t_bat, bat_ok ? "online" : "offline", 1, 1);
            last_bat = bat_ok;
        }
        /* never publish stale battery data: only while the CAN data is fresh */
        if (bat_ok && now - last_state >= (int64_t)g_cfg.mqtt_interval_s * 1000) {
            publish_state(&d);
            publish_modules(&d, &mod_announced);
            last_state = now;
        }
        if (now - last_diag >= 30000) { publish_diag(&d, &rs, can_ok); last_diag = now; }
    }
}

bool mqtt_ha_connected(void) { return s_connected; }

void mqtt_ha_start(void)
{
    if (!g_cfg.mqtt_enabled || !g_cfg.mqtt_uri[0]) { ESP_LOGI(TAG, "MQTT disabled"); return; }
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(s_node, sizeof s_node, "pylonconv_%02x%02x%02x", mac[3], mac[4], mac[5]);
    snprintf(t_status, sizeof t_status, "%s/status", g_cfg.mqtt_base);
    snprintf(t_bat,    sizeof t_bat,    "%s/bat_status", g_cfg.mqtt_base);
    snprintf(t_state,  sizeof t_state,  "%s/state", g_cfg.mqtt_base);
    snprintf(t_diag,   sizeof t_diag,   "%s/diag", g_cfg.mqtt_base);
    xTaskCreatePinnedToCore(mqtt_task, "mqtt_pub", 6144, NULL, 4, NULL, NET_CORE);
}
