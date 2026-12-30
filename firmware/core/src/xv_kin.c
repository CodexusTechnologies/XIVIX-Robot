#include "xv_kin.h"

void xv_leg_fk(const xv_config_t *c, int side, const float q[6], xv_v3 *p, xv_m3 *R) {
    xv_m3 a = xv_rz(q[0]), b = xv_rx(q[1]), h = xv_ry(q[2]), k = xv_ry(q[3]), t = xv_ry(q[4]), r = xv_rx(q[5]);
    xv_m3 m = xv_mul(&a, &b); m = xv_mul(&m, &h);
    xv_v3 d = xv_mulv(&m, (xv_v3){0, 0, -c->thigh});
    p->x = d.x; p->y = side * c->hip_y + d.y; p->z = d.z;
    m = xv_mul(&m, &k);
    d = xv_mulv(&m, (xv_v3){0, 0, -c->shin});
    p->x += d.x; p->y += d.y; p->z += d.z;
    m = xv_mul(&m, &t); *R = xv_mul(&m, &r);
}

bool xv_leg_ik(const xv_config_t *c, int side, xv_v3 p, const xv_m3 *R, float q[6]) {
    const float A = c->thigh, B = c->shin;
    bool ok = true;
    xv_v3 hip = {0, side * c->hip_y, 0};
    xv_v3 r = xv_tmulv(R, xv_sub(hip, p));          /* hip seen from the ankle, foot axes */
    float C = sqrtf(r.x*r.x + r.y*r.y + r.z*r.z);
    const float cmax = (A + B) * 0.9995f, cmin = 0.35f * (A + B);
    if (C > cmax) { float k = cmax / C; r.x *= k; r.y *= k; r.z *= k; C = cmax; ok = false; }
    if (C < cmin) { ok = false; if (C < 1e-6f) { r.x = 0; r.y = 0; r.z = cmin; } else { float k = cmin / C; r.x *= k; r.y *= k; r.z *= k; } C = cmin; }
    q[3] = XV_PI - acosf(xv_clamp((A*A + B*B - C*C) / (2*A*B), -1.f, 1.f));
    float alpha = asinf(xv_clamp(A * sinf(XV_PI - q[3]) / C, -1.f, 1.f));
    if (A*A > B*B + C*C) alpha = XV_PI - alpha;     /* obtuse angle at the ankle */
    q[5] = atan2f(r.y, r.z);
    if (q[5] > XV_PI/2) q[5] -= XV_PI; else if (q[5] < -XV_PI/2) q[5] += XV_PI;
    float sgn = r.z >= 0 ? 1.f : -1.f;
    q[4] = -atan2f(r.x, sgn * sqrtf(r.y*r.y + r.z*r.z)) - alpha;
    xv_m3 a = xv_rx(-q[5]), b = xv_ry(-(q[4] + q[3]));
    xv_m3 m = xv_mul(R, &a); m = xv_mul(&m, &b);    /* = Rz(yaw) Rx(roll) Ry(pitch) */
    q[0] = atan2f(-m.m[0][1], m.m[1][1]);
    float cz = cosf(q[0]), sz = sinf(q[0]);
    q[1] = atan2f(m.m[2][1], -m.m[0][1]*sz + m.m[1][1]*cz);
    q[2] = atan2f(-m.m[2][0], m.m[2][2]);
    return ok;
}
