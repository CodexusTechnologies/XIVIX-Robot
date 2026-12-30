/* Small fixed-size float maths, no heap, no dependencies. */
#ifndef XV_MATH_H
#define XV_MATH_H
#include <math.h>
#include <stdbool.h>
#define XV_PI 3.14159265358979f
#define XV_G  9.81f
typedef struct { float x, y, z; } xv_v3;
typedef struct { float m[3][3]; } xv_m3;

static inline float xv_clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float xv_lerp(float a, float b, float t) { return a + (b - a) * t; }
static inline float xv_smooth(float t) { t = xv_clamp(t, 0.f, 1.f); return t*t*t*(10.f + t*(-15.f + 6.f*t)); }
static inline float xv_wrap(float a) { while (a > XV_PI) a -= 2*XV_PI; while (a < -XV_PI) a += 2*XV_PI; return a; }
static inline xv_v3 xv_sub(xv_v3 a, xv_v3 b) { xv_v3 r = {a.x-b.x, a.y-b.y, a.z-b.z}; return r; }
static inline xv_v3 xv_mulv(const xv_m3 *a, xv_v3 v) {
    xv_v3 r = { a->m[0][0]*v.x + a->m[0][1]*v.y + a->m[0][2]*v.z,
                a->m[1][0]*v.x + a->m[1][1]*v.y + a->m[1][2]*v.z,
                a->m[2][0]*v.x + a->m[2][1]*v.y + a->m[2][2]*v.z };
    return r;
}
static inline xv_v3 xv_tmulv(const xv_m3 *a, xv_v3 v) {
    xv_v3 r = { a->m[0][0]*v.x + a->m[1][0]*v.y + a->m[2][0]*v.z,
                a->m[0][1]*v.x + a->m[1][1]*v.y + a->m[2][1]*v.z,
                a->m[0][2]*v.x + a->m[1][2]*v.y + a->m[2][2]*v.z };
    return r;
}
xv_m3 xv_mul(const xv_m3 *a, const xv_m3 *b);
xv_m3 xv_tmul(const xv_m3 *a, const xv_m3 *b); /* a^T * b */
xv_m3 xv_rx(float a);
xv_m3 xv_ry(float a);
xv_m3 xv_rz(float a);
#endif
