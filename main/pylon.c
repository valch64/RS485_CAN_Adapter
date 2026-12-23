#include "pylon.h"
#include <string.h>

static const char HEXD[] = "0123456789ABCDEF";

static int hv(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool hex_n(const uint8_t *p, int digits, uint32_t *v)
{
    uint32_t r = 0;
    for (int i = 0; i < digits; i++) {
        int d = hv((char)p[i]);
        if (d < 0) return false;
        r = (r << 4) | (uint32_t)d;
    }
    *v = r;
    return true;
}

static void put_hex(char *p, uint32_t v, int digits)
{
    for (int i = digits - 1; i >= 0; i--) {
        p[i] = HEXD[v & 0xF];
        v >>= 4;
    }
}

uint16_t pylon_length_field(uint16_t lenid)
{
    lenid &= 0x0FFF;
    uint8_t sum = (uint8_t)(((lenid >> 8) & 0xF) + ((lenid >> 4) & 0xF) + (lenid & 0xF));
    uint8_t l = (uint8_t)(((uint8_t)(~(sum & 0xF)) + 1) & 0xF);
    return (uint16_t)((l << 12) | lenid);
}

static uint16_t chksum(const uint8_t *p, size_t n)
{
    uint32_t s = 0;
    while (n--) s += *p++;
    return (uint16_t)(~s + 1);
}

bool pylon_parse(const uint8_t *buf, size_t len, pylon_frame_t *f)
{
    uint32_t v;
    if (len < 18 || len > PYLON_MAX_FRAME || buf[0] != '~' || buf[len - 1] != '\r') return false;
    if (!hex_n(buf + 1, 2, &v)) return false;
    f->ver = (uint8_t)v;
    if (!hex_n(buf + 3, 2, &v)) return false;
    f->adr = (uint8_t)v;
    if (!hex_n(buf + 5, 2, &v)) return false;
    f->cid1 = (uint8_t)v;
    if (!hex_n(buf + 7, 2, &v)) return false;
    f->cid2 = (uint8_t)v;
    if (!hex_n(buf + 9, 4, &v)) return false;
    uint16_t lenid = (uint16_t)(v & 0x0FFF);
    if (pylon_length_field(lenid) != (uint16_t)v) return false;
    if (len != 18u + lenid) return false;
    uint32_t chk;
    if (!hex_n(buf + len - 5, 4, &chk)) return false;
    if (chksum(buf + 1, len - 6) != chk) return false;
    memcpy(f->info, buf + 13, lenid);
    f->info[lenid] = 0;
    f->info_len = lenid;
    return true;
}

size_t pylon_build(uint8_t *out, size_t cap, uint8_t ver, uint8_t adr,
                   uint8_t cid1, uint8_t cid2, const char *info, size_t info_len)
{
    if (info_len > PYLON_MAX_INFO || cap < 18 + info_len) return 0;
    size_t i = 0;
    out[i++] = '~';
    put_hex((char *)out + i, ver, 2);  i += 2;
    put_hex((char *)out + i, adr, 2);  i += 2;
    put_hex((char *)out + i, cid1, 2); i += 2;
    put_hex((char *)out + i, cid2, 2); i += 2;
    put_hex((char *)out + i, pylon_length_field((uint16_t)info_len), 4); i += 4;
    if (info_len) memcpy(out + i, info, info_len);
    i += info_len;
    put_hex((char *)out + i, chksum(out + 1, i - 1), 4); i += 4;
    out[i++] = '\r';
    return i;
}

/* ---------- INFO field reader ---------- */
typedef struct { const char *p, *end; bool err; } hr_t;

static uint32_t hr(hr_t *r, int bytes)
{
    uint32_t v = 0;
    if (r->err || (r->end - r->p) < bytes * 2) { r->err = true; return 0; }
    for (int i = 0; i < bytes * 2; i++) {
        int d = hv(r->p[i]);
        if (d < 0) { r->err = true; return 0; }
        v = (v << 4) | (uint32_t)d;
    }
    r->p += bytes * 2;
    return v;
}

/*
 * 42h response INFO:
 * DATAFLAG(1) CMD(1) Ncell(1) cell_mV(2*N) Ntemp(1) temp_0.1K(2*M)
 * current(2,s) voltage_mV(2) remain_mAh(2) P(1) total_mAh(2) cycles(2)
 * [P>=4: remain(3) total(3)]
 */
bool pylon_parse_analog(const char *info, size_t len, pylon_analog_t *a)
{
    hr_t r = { info, info + len, false };
    memset(a, 0, sizeof *a);
    (void)hr(&r, 1);
    a->cmd = (uint8_t)hr(&r, 1);
    a->cells_n = (uint8_t)hr(&r, 1);
    if (r.err || a->cells_n == 0 || a->cells_n > PYLON_MAX_CELLS) return false;
    for (int i = 0; i < a->cells_n; i++) a->cell_mv[i] = (uint16_t)hr(&r, 2);
    a->temps_n = (uint8_t)hr(&r, 1);
    if (r.err || a->temps_n > PYLON_MAX_TEMPS) return false;
    for (int i = 0; i < a->temps_n; i++) a->temp_dk[i] = (uint16_t)hr(&r, 2);
    a->current_raw = (int16_t)hr(&r, 2);
    a->voltage_mv  = (uint16_t)hr(&r, 2);
    a->remain_mah  = hr(&r, 2);
    a->user_p      = (uint8_t)hr(&r, 1);
    a->total_mah   = hr(&r, 2);
    a->cycles      = (uint16_t)hr(&r, 2);
    if (r.err) return false;
    if (a->user_p >= 4 && (r.end - r.p) >= 12) {      /* batteries > 65 Ah */
        a->remain_mah = hr(&r, 3);
        a->total_mah  = hr(&r, 3);
        if (r.err) return false;
    }
    return true;
}

/* 92h response INFO: CMD(1) chgV(2) disV(2) chgA(2) disA(2) status(1) */
bool pylon_parse_limits(const char *info, size_t len, pylon_limits_t *l)
{
    hr_t r = { info, info + len, false };
    (void)hr(&r, 1);
    l->chg_v_mv = (uint16_t)hr(&r, 2);
    l->dis_v_mv = (uint16_t)hr(&r, 2);
    l->chg_a_01 = (int16_t)hr(&r, 2);
    l->dis_a_01 = (int16_t)hr(&r, 2);
    l->status   = (uint8_t)hr(&r, 1);
    return !r.err;
}

int pylon_soc(const pylon_analog_t *a)
{
    if (!a->total_mah) return 0;
    uint64_t s = ((uint64_t)a->remain_mah * 100u + a->total_mah / 2) / a->total_mah;
    return s > 100 ? 100 : (int)s;
}

static void tstat(const uint16_t *t, int n, uint16_t *avg, uint16_t *mx, uint16_t *mn)
{
    if (n <= 0) { *avg = *mx = *mn = 0xFFFF; return; }   /* "FF" placeholder = not available */
    uint32_t s = 0; uint16_t hi = 0, lo = 0xFFFF;
    for (int i = 0; i < n; i++) {
        s += t[i];
        if (t[i] > hi) hi = t[i];
        if (t[i] < lo) lo = t[i];
    }
    *avg = (uint16_t)((s + (uint32_t)n / 2) / (uint32_t)n);
    *mx = hi; *mn = lo;
}

/*
 * 61h INFO (49 bytes), layout verified against the reference log:
 *  Vtotal(2,mV) Isys(2,0.1A) SOC(1) cycAvg(2) cycMax(2) SOHavg(1) SOHmin(1)
 *  cellVmax(2) mod(2) cellVmin(2) mod(2)
 *  cellT avg,max,mod,min,mod  | MOSFET avg,max,mod,min,mod | BMS avg,max,mod,min,mod
 * Legacy temperature order (as in the log): [0]=BMS [1]=MOSFET [2..]=cells
 */
size_t pylon_build_sys_analog(char *dst, size_t cap, const pylon_analog_t *a, uint16_t cur_unit_ma)
{
    if (cap < 98) return 0;
    if (!cur_unit_ma) cur_unit_ma = 10;

    uint16_t vmax = 0, vmin = 0xFFFF;
    for (int i = 0; i < a->cells_n; i++) {
        if (a->cell_mv[i] > vmax) vmax = a->cell_mv[i];
        if (a->cell_mv[i] < vmin) vmin = a->cell_mv[i];
    }
    if (!a->cells_n) vmin = 0;

    /* 61h current LSB = 100 mA, round half away from zero */
    int32_t num = (int32_t)a->current_raw * (int32_t)cur_unit_ma;
    int32_t cur = (num >= 0) ? (num + 50) / 100 : -((-num + 50) / 100);

    uint16_t c_avg, c_max, c_min;
    if (a->temps_n >= 3) tstat(a->temp_dk + 2, a->temps_n - 2, &c_avg, &c_max, &c_min);
    else                 tstat(a->temp_dk, a->temps_n, &c_avg, &c_max, &c_min);
    uint16_t mos = a->temps_n >= 2 ? a->temp_dk[1] : 0xFFFF;
    uint16_t bms = a->temps_n >= 1 ? a->temp_dk[0] : 0xFFFF;

    char *p = dst;
#define W(v, n) do { put_hex(p, (uint32_t)(v), (n)); p += (n); } while (0)
    W(a->voltage_mv, 4);
    W((uint16_t)cur, 4);
    W(pylon_soc(a), 2);
    W(a->cycles, 4);
    W(a->cycles, 4);
    W(PYLON_SOH_DEFAULT, 2);
    W(PYLON_SOH_DEFAULT, 2);
    W(vmax, 4); W(PYLON_MODULE_ID, 4);
    W(vmin, 4); W(PYLON_MODULE_ID, 4);
    W(c_avg, 4); W(c_max, 4); W(PYLON_MODULE_ID, 4); W(c_min, 4); W(PYLON_MODULE_ID, 4);
    W(mos, 4);   W(mos, 4);   W(PYLON_MODULE_ID, 4); W(mos, 4);   W(PYLON_MODULE_ID, 4);
    W(bms, 4);   W(bms, 4);   W(PYLON_MODULE_ID, 4); W(bms, 4);   W(PYLON_MODULE_ID, 4);
#undef W
    return (size_t)(p - dst);
}

size_t pylon_build_sys_limits(char *dst, size_t cap, const pylon_limits_t *l)
{
    if (cap < 18) return 0;
    char *p = dst;
#define W(v, n) do { put_hex(p, (uint32_t)(v), (n)); p += (n); } while (0)
    W(l->chg_v_mv, 4);
    W(l->dis_v_mv, 4);
    W((uint16_t)l->chg_a_01, 4);
    W((uint16_t)l->dis_a_01, 4);
    W(l->status, 2);
#undef W
    return (size_t)(p - dst);
}
