#include "xv_ahrs.h"
#include <string.h>

static void euler(xv_ahrs_t *f) {
    const float w = f->q[0], x = f->q[1], y = f->q[2], z = f->q[3];
    f->roll  = atan2f(2*(w*x + y*z), 1 - 2*(x*x + y*y));
    f->pitch = asinf(xv_clamp(2*(w*y - z*x), -1.f, 1.f));
    f->yaw   = atan2f(2*(w*z + x*y), 1 - 2*(y*y + z*z));
}

void xv_ahrs_init(xv_ahrs_t *f, float beta) {
    memset(f, 0, sizeof *f);
    f->q[0] = 1.f; f->beta = beta; f->acc_lp.z = XV_G;
}

bool xv_ahrs_calibrate(xv_ahrs_t *f, xv_v3 a, xv_v3 g, int n) {
    float an = sqrtf(a.x*a.x + a.y*a.y + a.z*a.z), gn = sqrtf(g.x*g.x + g.y*g.y + g.z*g.z);
    if (fabsf(an - XV_G) > 1.5f || gn > 0.35f || isnan(an) || isnan(gn)) { f->n_cal = 0; f->sum = (xv_v3){0,0,0}; return false; }
    f->sum.x += g.x; f->sum.y += g.y; f->sum.z += g.z;
    if (++f->n_cal < n) return false;
    f->bias = (xv_v3){f->sum.x / f->n_cal, f->sum.y / f->n_cal, f->sum.z / f->n_cal};
    f->n_cal = 0; f->sum = (xv_v3){0,0,0};
    xv_ahrs_align(f, a);
    return true;
}

void xv_ahrs_align(xv_ahrs_t *f, xv_v3 a) {
    float r = atan2f(a.y, a.z), p = atan2f(-a.x, sqrtf(a.y*a.y + a.z*a.z));
    float cr = cosf(r/2), sr = sinf(r/2), cp = cosf(p/2), sp = sinf(p/2);
    f->q[0] = cr*cp; f->q[1] = sr*cp; f->q[2] = cr*sp; f->q[3] = -sr*sp;
    f->acc_lp = a;
    euler(f);
}

void xv_ahrs_update(xv_ahrs_t *f, xv_v3 a, xv_v3 g, float dt) {
    if (isnan(a.x + a.y + a.z + g.x + g.y + g.z)) return;
    g.x -= f->bias.x; g.y -= f->bias.y; g.z -= f->bias.z;
    const float kl = dt / (dt + 0.004f);
    f->gyro.x += kl * (g.x - f->gyro.x); f->gyro.y += kl * (g.y - f->gyro.y); f->gyro.z += kl * (g.z - f->gyro.z);
    const float ka = dt / (dt + 0.02f);
    f->acc_lp.x += ka * (a.x - f->acc_lp.x); f->acc_lp.y += ka * (a.y - f->acc_lp.y); f->acc_lp.z += ka * (a.z - f->acc_lp.z);
    a = f->acc_lp;
    float *q = f->q, w = q[0], x = q[1], y = q[2], z = q[3];
    float d0 = 0.5f*(-x*g.x - y*g.y - z*g.z), d1 = 0.5f*(w*g.x + y*g.z - z*g.y);
    float d2 = 0.5f*(w*g.y - x*g.z + z*g.x), d3 = 0.5f*(w*g.z + x*g.y - y*g.x);
    float n = sqrtf(a.x*a.x + a.y*a.y + a.z*a.z);
    /* trust gravity only when the measured magnitude looks like gravity */
    float trust = 1.f - fabsf(n - XV_G) / (0.35f * XV_G);
    if (trust > 0.f && n > 1e-3f) {
        a.x /= n; a.y /= n; a.z /= n;
        float f1 = 2*(x*z - w*y) - a.x, f2 = 2*(w*x + y*z) - a.y, f3 = 1 - 2*(x*x + y*y) - a.z;
        float s0 = -2*y*f1 + 2*x*f2, s1 = 2*z*f1 + 2*w*f2 - 4*x*f3;
        float s2 = -2*w*f1 + 2*z*f2 - 4*y*f3, s3 = 2*x*f1 + 2*y*f2;
        float sn = sqrtf(s0*s0 + s1*s1 + s2*s2 + s3*s3);
        if (sn > 1e-6f) {
            /* step proportional to the error near convergence, so the filter does not chatter */
            float e = sqrtf(f1*f1 + f2*f2 + f3*f3), b = f->beta * trust * xv_clamp(e / 0.05f, 0.f, 1.f) / sn;
            d0 -= b*s0; d1 -= b*s1; d2 -= b*s2; d3 -= b*s3;
        }
    }
    w += d0*dt; x += d1*dt; y += d2*dt; z += d3*dt;
    n = 1.f / sqrtf(w*w + x*x + y*y + z*z);
    q[0] = w*n; q[1] = x*n; q[2] = y*n; q[3] = z*n;
    euler(f);
}
