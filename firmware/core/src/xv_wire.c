#include "xv_wire.h"
#include <string.h>
#include <math.h>

uint16_t xv_crc16_dxl(uint16_t crc, const uint8_t *d, size_t n) {   /* poly 0x8005, init 0, MSB first */
    while (n--) { crc ^= (uint16_t)(*d++ << 8); for (int i = 0; i < 8; i++) crc = (uint16_t)(crc & 0x8000 ? (crc << 1) ^ 0x8005 : crc << 1); }
    return crc;
}
size_t xv_dxl_build(uint8_t *o, size_t cap, uint8_t id, uint8_t inst, const uint8_t *par, size_t n) {
    if (cap < 10 + n + n/3) return 0;
    size_t k = 0;
    o[k++] = 0xFF; o[k++] = 0xFF; o[k++] = 0xFD; o[k++] = 0x00; o[k++] = id; k += 2; o[k++] = inst;
    for (size_t i = 0; i < n; i++) {
        o[k++] = par[i];
        if (o[k-1] == 0xFD && o[k-2] == 0xFF && o[k-3] == 0xFF) o[k++] = 0xFD;   /* byte stuffing */
    }
    uint16_t len = (uint16_t)(k - 7 + 2);
    o[5] = (uint8_t)len; o[6] = (uint8_t)(len >> 8);
    uint16_t crc = xv_crc16_dxl(0, o, k);
    o[k++] = (uint8_t)crc; o[k++] = (uint8_t)(crc >> 8);
    return k;
}
static void drop(xv_dxl_rx_t *rx, uint16_t k) { memmove(rx->buf, rx->buf + k, rx->n - k); rx->n = (uint16_t)(rx->n - k); }
bool xv_dxl_feed(xv_dxl_rx_t *rx, uint8_t b, xv_dxl_status_t *st) {
    static const uint8_t H[4] = {0xFF, 0xFF, 0xFD, 0x00};
    if (rx->n >= sizeof rx->buf) rx->n = 0;
    rx->buf[rx->n++] = b;
    for (;;) {
        uint16_t m = rx->n < 4 ? rx->n : 4;
        if (memcmp(rx->buf, H, m) != 0) { drop(rx, 1); if (!rx->n) return false; continue; }
        if (rx->n < 7) return false;
        uint16_t len = (uint16_t)(rx->buf[5] | rx->buf[6] << 8), tot = (uint16_t)(len + 7);
        if (len < 4 || tot > sizeof rx->buf) { drop(rx, 1); continue; }
        if (rx->n < tot) return false;
        uint16_t crc = (uint16_t)(rx->buf[tot-2] | rx->buf[tot-1] << 8);
        if (crc != xv_crc16_dxl(0, rx->buf, tot - 2u)) { drop(rx, 1); continue; }
        if (rx->buf[7] != XV_DXL_STATUS) { drop(rx, tot); return false; }        /* our own echo */
        /* remove stuffing in place */
        uint16_t w = 9;
        for (uint16_t i = 9; i < tot - 2; i++) {
            rx->buf[w++] = rx->buf[i];
            if (rx->buf[i] == 0xFD && rx->buf[i-1] == 0xFF && rx->buf[i-2] == 0xFF && i + 1 < tot - 2 && rx->buf[i+1] == 0xFD) i++;
        }
        st->id = rx->buf[4]; st->error = rx->buf[8]; st->data = &rx->buf[9]; st->len = (uint16_t)(w - 9);
        rx->n = 0;
        return true;
    }
}

static uint32_t enc(float v, float m, int bits) {
    float k = (float)((1u << (bits - 1)) - 1); v = v > m ? m : (v < -m ? -m : v);
    return (uint32_t)((int32_t)lroundf(v / m * k) + (int32_t)k);
}
static float dec(uint32_t u, float m, int bits) { float k = (float)((1u << (bits - 1)) - 1); return ((float)u - k) / k * m; }
#define KP_MAX 5000.f
#define KD_MAX 100.f
/* q:16  qd:12  kp:12  kd:12  tau:12 */
static void put(uint8_t d[8], uint32_t q, uint32_t v, uint32_t p, uint32_t k, uint32_t t) {
    d[0] = (uint8_t)(q >> 8); d[1] = (uint8_t)q; d[2] = (uint8_t)(v >> 4); d[3] = (uint8_t)(v << 4 | p >> 8);
    d[4] = (uint8_t)p; d[5] = (uint8_t)(k >> 4); d[6] = (uint8_t)(k << 4 | t >> 8); d[7] = (uint8_t)t;
}
void xv_can_pack_cmd(uint8_t d[8], const xv_joint_cmd_t *c, const xv_joint_range_t *r) {
    float kp = c->kp < 0 ? 0 : (c->kp > KP_MAX ? KP_MAX : c->kp), kd = c->kd < 0 ? 0 : (c->kd > KD_MAX ? KD_MAX : c->kd);
    put(d, enc(c->q, r->q_max, 16), enc(c->qd, r->qd_max, 12), (uint32_t)lroundf(kp / KP_MAX * 4095), (uint32_t)lroundf(kd / KD_MAX * 4095), enc(c->tau, r->tau_max, 12));
}
void xv_can_unpack_cmd(const uint8_t d[8], xv_joint_cmd_t *c, const xv_joint_range_t *r) {
    c->q = dec((uint32_t)d[0] << 8 | d[1], r->q_max, 16); c->qd = dec((uint32_t)d[2] << 4 | d[3] >> 4, r->qd_max, 12);
    c->kp = ((uint32_t)(d[3] & 15) << 8 | d[4]) * KP_MAX / 4095; c->kd = ((uint32_t)d[5] << 4 | d[6] >> 4) * KD_MAX / 4095;
    c->tau = dec((uint32_t)(d[6] & 15) << 8 | d[7], r->tau_max, 12);
}
void xv_can_pack_status(uint8_t d[8], const xv_joint_status_t *s, const xv_joint_range_t *r) {
    float t = s->temp < 0 ? 0 : (s->temp > 255 ? 255 : s->temp);
    uint32_t q = enc(s->q, r->q_max, 16), v = enc(s->qd, r->qd_max, 16), a = enc(s->tau, r->tau_max, 16);
    d[0] = (uint8_t)(q >> 8); d[1] = (uint8_t)q; d[2] = (uint8_t)(v >> 8); d[3] = (uint8_t)v; d[4] = (uint8_t)(a >> 8); d[5] = (uint8_t)a;
    d[6] = (uint8_t)lroundf(t); d[7] = s->flags;
}
void xv_can_unpack_status(const uint8_t d[8], xv_joint_status_t *s, const xv_joint_range_t *r) {
    s->q = dec((uint32_t)d[0] << 8 | d[1], r->q_max, 16); s->qd = dec((uint32_t)d[2] << 8 | d[3], r->qd_max, 16);
    s->tau = dec((uint32_t)d[4] << 8 | d[5], r->tau_max, 16); s->temp = d[6]; s->flags = d[7];
}

uint16_t xv_crc16_ccitt(const uint8_t *d, size_t n) {
    uint16_t c = 0xFFFF;
    while (n--) { c ^= (uint16_t)(*d++ << 8); for (int i = 0; i < 8; i++) c = (uint16_t)(c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1); }
    return c;
}
size_t xv_link_encode(uint8_t *o, size_t cap, uint8_t type, uint8_t seq, const void *p, size_t n) {
    uint8_t raw[XV_LINK_MAX + 4];
    if (n > XV_LINK_MAX - 4u || cap < n + 4 + (n + 4)/254 + 2) return 0;
    raw[0] = type; raw[1] = seq; if (n) memcpy(raw + 2, p, n);
    uint16_t crc = xv_crc16_ccitt(raw, n + 2);
    raw[n+2] = (uint8_t)crc; raw[n+3] = (uint8_t)(crc >> 8);
    size_t w = 1, code = 0; uint8_t run = 1;
    for (size_t i = 0; i < n + 4; i++) {
        if (raw[i]) { o[w++] = raw[i]; run++; }
        if (!raw[i] || run == 0xFF) { o[code] = run; code = w++; run = 1; }
    }
    o[code] = run; o[w++] = 0;
    return w;
}
bool xv_link_feed(xv_link_rx_t *rx, uint8_t b, xv_link_msg_t *m) {
    if (b) { if (rx->n < sizeof rx->buf) rx->buf[rx->n++] = b; else rx->overflow = true; return false; }
    uint16_t n = rx->n, w = 0, i = 0; bool ovf = rx->overflow;
    rx->n = 0; rx->overflow = false;
    if (!n) return false;
    if (ovf) { rx->bad++; return false; }
    while (i < n) {
        uint8_t code = rx->buf[i++];
        for (uint8_t k = 1; k < code; k++) { if (i >= n) { rx->bad++; return false; } rx->buf[w++] = rx->buf[i++]; }
        if (code != 0xFF && i < n) rx->buf[w++] = 0;
    }
    if (w < 4 || xv_crc16_ccitt(rx->buf, w - 2u) != (uint16_t)(rx->buf[w-2] | rx->buf[w-1] << 8)) { rx->bad++; return false; }
    m->type = rx->buf[0]; m->seq = rx->buf[1]; m->data = rx->buf + 2; m->len = (uint16_t)(w - 4);
    return true;
}
