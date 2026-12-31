#include "xv_app.h"
#include <string.h>
_Static_assert(sizeof(xv_telemetry_t) <= XV_LINK_MAX - 4, "telemetry must fit one link frame");

void xv_app_init(xv_app_t *a, const xv_config_t *c) { memset(a, 0, sizeof *a); xv_robot_init(&a->robot, c); a->tel_ms = 50; }
void xv_app_control(xv_app_t *a, float dt) { xv_hal_read(&a->s); xv_robot_step(&a->robot, &a->s, &a->o, dt); xv_hal_write(&a->o); }

static int16_t i16(float v) { return (int16_t)lroundf(xv_clamp(v, -32767.f, 32767.f)); }
static uint16_t u16(float v) { return (uint16_t)lroundf(xv_clamp(v, 0.f, 65535.f)); }
_Static_assert(XV_WIRE_NJ == XV_NJ && sizeof(xv_telemetry_t) <= XV_LINK_MAX - 4, "telemetry frame");
static uint8_t percent(const xv_robot_t *r) {
    static const float V[] = {3.10f, 3.45f, 3.60f, 3.70f, 3.80f, 3.95f, 4.15f}, P[] = {0, 8, 25, 45, 60, 80, 100};
    float v = r->vbat_f / (float)r->c->cells;
    for (int i = 0; i < 6; i++) if (v < V[i+1]) return (uint8_t)(v <= V[i] ? P[i] : xv_lerp(P[i], P[i+1], (v - V[i]) / (V[i+1] - V[i])));
    return 100;
}
void xv_app_telemetry(const xv_app_t *a, xv_telemetry_t *t) {
    const xv_robot_t *r = &a->robot; const xv_sensors_t *s = &a->s;
    memset(t, 0, sizeof *t);
    t->t_ms = xv_hal_millis(); t->state = (uint8_t)r->state; t->battery_pct = percent(r); t->faults = r->faults;
    for (int i = 0; i < XV_NJ; i++) {
        t->q_mrad[i] = i16(s->q[i] * 1000); t->tau_mnm_s[i] = i16(s->torque[i] / r->c->tau_stall[i] * 1000);
        t->drag_pm5[i] = (int8_t)lroundf(xv_clamp(r->drag[i] * 200.f, -127.f, 127.f));
        t->temp_c[i] = (uint8_t)xv_clamp(s->temp[i], 0, 255);
    }
    t->roll_mrad = i16(r->ahrs.roll * 1000); t->pitch_mrad = i16(r->ahrs.pitch * 1000); t->yaw_mrad = i16(r->ahrs.yaw * 1000);
    t->vbat_mv = u16(s->vbat * 1000); t->ibat_ma = u16(s->ibat * 1000);
    t->force_dn[0] = u16(r->load[0] * 10); t->force_dn[1] = u16(r->load[1] * 10);
    t->vx_mm_s = r->state == XV_WALK ? i16(r->cmd_f[0] * 1000) : (r->state == XV_JUMP || r->state == XV_RUN ? i16(r->dyn.v0[0] * 1000) : 0); t->alt_mm = r->state == XV_JUMP || r->state == XV_RUN ? u16(r->dyn.alt * 1000) : 0; t->holding = r->hold.ph != XV_H_NONE; t->steps = r->gait.steps; t->falls = (uint16_t)r->falls; t->tof_mm = u16(s->tof_mm);
}
static void send(xv_app_t *a, uint8_t type, const void *p, size_t n) {
    uint8_t f[XV_LINK_MAX + 16]; size_t k = xv_link_encode(f, sizeof f, type, a->seq++, p, n);
    if (k) xv_hal_link_write(f, (int)k);
}
void xv_app_link(xv_app_t *a) {
    uint8_t b[128]; int n; xv_link_msg_t m;
    while ((n = xv_hal_link_read(b, sizeof b)) > 0)
        for (int i = 0; i < n; i++) if (xv_link_feed(&a->rx, b[i], &m)) {
            a->t_rx = xv_hal_millis(); a->linked = true;
            if (m.type == XV_LK_COMMAND && m.len == sizeof(xv_command_t)) {
                xv_command_t c; memcpy(&c, m.data, sizeof c);
                uint8_t ack[2] = {m.seq, (uint8_t)xv_robot_command(&a->robot, (xv_cmd_t)c.cmd, c.a, c.b, c.c)};
                send(a, XV_LK_ACK, ack, 2);
            } else if (m.type == XV_LK_VERSION) send(a, XV_LK_VERSION, XV_FW_VERSION, sizeof XV_FW_VERSION);
        }
    uint32_t t = xv_hal_millis();
    if (t - a->t_tel >= a->tel_ms) { a->t_tel = t; xv_telemetry_t tel; xv_app_telemetry(a, &tel); send(a, XV_LK_TELEMETRY, &tel, sizeof tel); }
}
