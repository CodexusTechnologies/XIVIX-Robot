#include "xv_math.h"
xv_m3 xv_mul(const xv_m3 *a, const xv_m3 *b) {
    xv_m3 r;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++)
        r.m[i][j] = a->m[i][0]*b->m[0][j] + a->m[i][1]*b->m[1][j] + a->m[i][2]*b->m[2][j];
    return r;
}
xv_m3 xv_tmul(const xv_m3 *a, const xv_m3 *b) {
    xv_m3 r;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++)
        r.m[i][j] = a->m[0][i]*b->m[0][j] + a->m[1][i]*b->m[1][j] + a->m[2][i]*b->m[2][j];
    return r;
}
xv_m3 xv_rx(float a) { float c = cosf(a), s = sinf(a); xv_m3 r = {{{1,0,0},{0,c,-s},{0,s,c}}}; return r; }
xv_m3 xv_ry(float a) { float c = cosf(a), s = sinf(a); xv_m3 r = {{{c,0,s},{0,1,0},{-s,0,c}}}; return r; }
xv_m3 xv_rz(float a) { float c = cosf(a), s = sinf(a); xv_m3 r = {{{c,-s,0},{s,c,0},{0,0,1}}}; return r; }
