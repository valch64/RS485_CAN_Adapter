#include "pylon_resp.h"
#include "bms_range.h"
#include <string.h>
#include <stdio.h>

static const char HEXD[] = "0123456789ABCDEF";
#define PYLON_MODULE_ID 0x0000

static void put_hex(char *p, uint32_t v, int digits)
{
    for (int i = digits - 1; i >= 0; i--) { p[i] = HEXD[v & 0xF]; v >>= 4; }
}
#define W(v, n) do { put_hex(p, (uint32_t)(v), (n)); p += (n); } while (0)

static bool fresh(bool valid, int64_t ts, const resp_cfg_t *c)
{
    return bms_is_fresh(valid, ts, c->now_ms, c->max_age_ms);
}

/* ASCII string -> fixed number of bytes, zero padded, written as hex text */
static char *put_ascii(char *p, const char *s, int bytes)
{
    int n = 0;
    for (; s && s[n] && n < bytes; n++) {
        unsigned char ch = (unsigned char)s[n];
        put_hex(p + 2 * n, (ch >= 0x20 && ch < 0x7F) ? ch : '_', 2);
    }
    for (int i = n; i < bytes; i++) put_hex(p + 2 * i, 0, 2);
    return p + 2 * bytes;
}

/* 61h: Vtot(2,mV) I(2,0.1A) SOC(1) cycAvg(2) cycMax(2) SOHavg(1) SOHmin(1)
 *      cellVmax(2) mod(2) cellVmin(2) mod(2)  then cell/MOSFET/BMS temperature groups:
 *      avg(2) max(2) mod(2) min(2) mod(2), temperatures in 0.1 K */
size_t resp_build_61(char *dst, size_t cap, const bms_data_t *d, const resp_cfg_t *c)
{
    if (cap < 98 || !fresh(d->ana_valid, d->ana_ms, c) || !fresh(d->soc_valid, d->soc_ms, c)) return 0;

    uint16_t vtot = (uint16_t)((uint32_t)d->v_cv * 10u);

    uint16_t vmax, vmin;
    if (!bms_cell_range(d, c->now_ms, c->max_age_ms, &vmin, &vmax)) {   /* no cell data: average cell */
        unsigned n = (d->v70d_valid && d->cells) ? d->cells : 15;
        vmax = vmin = (uint16_t)(vtot / n);
    }

    int32_t avg = (int32_t)d->t_dc + 2731;
    if (avg < 0) avg = 0;
    int32_t tmax = avg, tmin = avg;
    bms_temp_range(d, c->now_ms, c->max_age_ms, &tmin, &tmax);
    if (tmax < avg) tmax = avg;
    if (tmin > avg) tmin = avg;

    uint16_t soh = d->soh > 100 ? 100 : d->soh;
    char *p = dst;
    W(vtot, 4);
    W((uint16_t)d->i_da, 4);
    W(d->soc, 2);
    W(c->cycles_value, 4);
    W(c->cycles_value, 4);
    W(soh, 2);
    W(soh, 2);
    W(vmax, 4); W(PYLON_MODULE_ID, 4);
    W(vmin, 4); W(PYLON_MODULE_ID, 4);
    W(avg, 4);  W(tmax, 4); W(PYLON_MODULE_ID, 4); W(tmin, 4); W(PYLON_MODULE_ID, 4);   /* cells */
    for (int g = 0; g < 2; g++) {                                                       /* MOSFET, BMS */
        if (c->fill_missing_temps) { W(avg, 4); W(avg, 4); W(PYLON_MODULE_ID, 4); W(avg, 4); W(PYLON_MODULE_ID, 4); }
        else                       { W(0xFFFF, 4); W(0xFFFF, 4); W(PYLON_MODULE_ID, 4); W(0xFFFF, 4); W(PYLON_MODULE_ID, 4); }
    }
    return (size_t)(p - dst);
}

/* 62h: alarm1, alarm2, protect1, protect2 (CAN 0x359: p0,p1 protection; a2,a3 alarm) */
size_t resp_build_62(char *dst, size_t cap, const bms_data_t *d, const resp_cfg_t *c)
{
    if (cap < 8 || !fresh(d->alm_valid, d->alm_ms, c)) return 0;
    uint8_t al1 = 0, al2 = 0, pr1 = 0, pr2 = 0;

    if (d->a2 & 0x02) al1 |= 0x20;   /* cell over-voltage  */
    if (d->a2 & 0x04) al1 |= 0x10;   /* cell under-voltage */
    if (d->a2 & 0x08) al1 |= 0x08;   /* cell high temp     */
    if (d->a2 & 0x10) al1 |= 0x04;   /* cell low temp      */
    if (d->a3 & 0x01) al2 |= 0x40;   /* charge over-current alarm    */
    if (d->a2 & 0x80) al2 |= 0x20;   /* discharge over-current alarm */
    if (d->a3 & 0x08) al2 |= 0x10;   /* internal communication error */

    if (d->p0 & 0x02) pr1 |= 0x20;   /* cell OV */
    if (d->p0 & 0x04) pr1 |= 0x10;   /* cell UV */
    if (d->p0 & 0x08) pr1 |= 0x08;   /* cell OT */
    if (d->p0 & 0x10) pr1 |= 0x04;   /* cell UT */
    if (d->p1 & 0x01) pr2 |= 0x40;   /* charge OC */
    if (d->p0 & 0x80) pr2 |= 0x20;   /* discharge OC */
    if (d->p1 & 0x08) pr2 |= 0x08;   /* system fault */

    char *p = dst;
    W(al1, 2); W(al2, 2); W(pr1, 2); W(pr2, 2);
    return (size_t)(p - dst);
}

/* 63h: chgV(2,mV) disV(2,mV) chgI(2,0.1A) disI(2,0.1A) status(1) */
size_t resp_build_63(char *dst, size_t cap, const bms_data_t *d, const resp_cfg_t *c)
{
    if (cap < 18 || !fresh(d->lim_valid, d->lim_ms, c) || !fresh(d->req_valid, d->req_ms, c)) return 0;
    int16_t ichg = d->chg_a_da < 0 ? 0 : d->chg_a_da;
    int16_t idis = d->dis_a_da < 0 ? (int16_t)-d->dis_a_da : d->dis_a_da;
    uint8_t st = 0;
    if (d->req & 0x80) st |= 0x80;   /* charge enable    */
    if (d->req & 0x40) st |= 0x40;   /* discharge enable */
    if (d->req & 0x30) st |= 0x20;   /* force charge     */
    if (d->req & 0x08) st |= 0x10;   /* full charge request */
    char *p = dst;
    W((uint32_t)d->chg_v_dv * 100u, 4);
    W((uint32_t)d->dis_v_dv * 100u, 4);
    W(ichg, 4);
    W(idis, 4);
    W(st, 2);
    return (size_t)(p - dst);
}

size_t resp_build_92(char *dst, size_t cap, const bms_data_t *d, const resp_cfg_t *c, uint8_t cmd)
{
    if (cap < 20) return 0;
    size_t n = resp_build_63(dst + 2, cap - 2, d, c);
    if (!n) return 0;
    put_hex(dst, cmd, 2);
    return n + 2;
}

/* 60h: name(10) manufacturer(20) software version(2) N(1) N x barcode(16), all ASCII-in-hex */
size_t resp_build_60(char *dst, size_t cap, const bms_data_t *d, const resp_cfg_t *c)
{
    unsigned n = 1;
    if (d->alm_valid && d->modules) n = d->modules;
    else if (d->mod_valid && d->mod_online) n = d->mod_online;
    if (n > 16) n = 16;
    if (cap < 66 + 32 * n) return 0;

    char *p = dst;
    p = put_ascii(p, c->dev_name[0] ? c->dev_name : (d->model_valid ? d->model : "Dyness"), 10);
    p = put_ascii(p, c->mfg_name[0] ? c->mfg_name : "Pylon", 20);
    W(d->fw_valid ? d->fw : 0, 4);
    W(n, 2);
    for (unsigned i = 0; i < n; i++) {
        char code[17];
        snprintf(code, sizeof code, "DYNESS%010u", i + 1);
        p = put_ascii(p, code, 16);
    }
    return (size_t)(p - dst);
}
