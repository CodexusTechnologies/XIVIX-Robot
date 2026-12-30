#include "xv_gesture.h"
#include <string.h>
/* degrees: L sh pitch, roll, yaw, elbow | R sh pitch, roll, yaw, elbow | head yaw, pitch | L, R wrist (left out = 0) */
typedef struct { float t; int16_t a[XV_UPPER]; int8_t squat, sway; } key_t_;
#define REST 6,7,0,-20, 6,-7,0,-20, 0,0
static const key_t_ WAVE[] = {
    {0.0f,{REST},0,0}, {0.7f,{6,7,0,-20, -150,-16,0,-40, -12,-5},0,0}, {1.0f,{6,7,0,-20, -150,-24,0,-40, -12,-5},0,0},
    {1.3f,{6,7,0,-20, -150,-4,0,-40, -12,-5},0,0}, {1.6f,{6,7,0,-20, -150,-24,0,-40, -12,-5},0,0},
    {1.9f,{6,7,0,-20, -150,-4,0,-40, -12,-5},0,0}, {2.7f,{REST},0,0} };
/* palms together, fingers up, in front of the chest, with a small bow of the head */
static const key_t_ AYUBOWAN[] = {
    {0.0f,{REST},0,0}, {1.0f,{-66,-3,-88,-85, -66,3,88,-85, 0,0, 80,-80},0,0}, {1.7f,{-66,-3,-88,-85, -66,3,88,-85, 0,24, 80,-80},12,0},
    {2.7f,{-66,-3,-88,-85, -66,3,88,-85, 0,24, 80,-80},12,0}, {3.4f,{-66,-3,-88,-85, -66,3,88,-85, 0,0, 80,-80},0,0}, {4.4f,{REST},0,0} };
static const key_t_ NOD[] = {
    {0.0f,{REST},0,0}, {0.3f,{6,7,0,-20, 6,-7,0,-20, 0,20},0,0}, {0.6f,{6,7,0,-20, 6,-7,0,-20, 0,-8},0,0},
    {0.9f,{6,7,0,-20, 6,-7,0,-20, 0,20},0,0}, {1.3f,{REST},0,0} };
static const key_t_ SHAKE[] = {
    {0.0f,{REST},0,0}, {0.3f,{6,7,0,-20, 6,-7,0,-20, 28,0},0,0}, {0.75f,{6,7,0,-20, 6,-7,0,-20, -28,0},0,0},
    {1.2f,{6,7,0,-20, 6,-7,0,-20, 28,0},0,0}, {1.6f,{REST},0,0} };
static const key_t_ POINT[] = {
    {0.0f,{REST},0,0}, {0.8f,{6,7,0,-20, -88,-6,0,-3, 0,0},0,0}, {2.0f,{6,7,0,-20, -88,-6,0,-3, 0,0},0,0}, {2.8f,{REST},0,0} };
static const key_t_ CELEBRATE[] = {
    {0.0f,{REST},0,0}, {1.1f,{-160,20,0,-15, -160,-20,0,-15, 0,-15},0,0}, {1.6f,{-140,27,0,-60, -140,-27,0,-60, 0,-15},35,0},
    {2.1f,{-160,20,0,-15, -160,-20,0,-15, 0,-15},0,0}, {2.6f,{-140,27,0,-60, -140,-27,0,-60, 0,-15},35,0},
    {3.1f,{-160,20,0,-15, -160,-20,0,-15, 0,-15},0,0}, {4.3f,{REST},0,0} };
static const key_t_ SQUAT[] = {
    {0.0f,{REST},0,0}, {1.2f,{-70,7,0,-10, -70,-7,0,-10, 0,0},100,0}, {1.8f,{-70,7,0,-10, -70,-7,0,-10, 0,0},100,0}, {3.0f,{REST},0,0} };
static const key_t_ DANCE[] = {
    {0.0f,{REST},0,0}, {0.8f,{-30,60,0,-80, -30,-20,0,-60, 15,0},30,60}, {1.5f,{-30,20,0,-60, -30,-60,0,-80, -15,0},30,-60},
    {2.2f,{-30,60,0,-80, -30,-20,0,-60, 15,0},30,60}, {2.9f,{-30,20,0,-60, -30,-60,0,-80, -15,0},30,-60},
    {3.9f,{-150,25,0,-20, 6,-7,0,-20, 20,-10},0,40}, {4.9f,{6,7,0,-20, -150,-25,0,-20, -20,-10},0,-40},
    {5.9f,{-150,25,0,-20, -150,-25,0,-20, 0,-10},30,0}, {7.2f,{REST},0,0} };
#define G(n, k) {n, k, sizeof(k)/sizeof(k[0])}
static const struct { const char *name; const key_t_ *k; int n; } LIB[XV_G_COUNT] = {
    G("wave", WAVE), G("ayubowan", AYUBOWAN), G("nod", NOD), G("shake", SHAKE), G("point", POINT),
    G("celebrate", CELEBRATE), G("squat", SQUAT), G("dance", DANCE) };

const char *xv_gesture_name(int id) { return id >= 0 && id < XV_G_COUNT ? LIB[id].name : "none"; }
int xv_gesture_find(const char *n) { for (int i = 0; i < XV_G_COUNT; i++) if (!strcmp(n, LIB[i].name)) return i; return -1; }
float xv_gesture_duration(int id) { return id >= 0 && id < XV_G_COUNT ? LIB[id].k[LIB[id].n-1].t : 0.f; }

static void conv(const key_t_ *a, const key_t_ *b, float u, xv_gesture_pose_t *o) {
    for (int i = 0; i < XV_UPPER; i++) o->upper[i] = xv_lerp(a->a[i], b->a[i], u) * (XV_PI/180.f);
    o->squat = xv_lerp(a->squat, b->squat, u) * 0.01f; o->sway = xv_lerp(a->sway, b->sway, u) * 0.01f;
}
void xv_gesture_rest(xv_gesture_pose_t *o) { conv(&WAVE[0], &WAVE[0], 0, o); }
bool xv_gesture_sample(int id, float t, xv_gesture_pose_t *o) {
    if (id < 0 || id >= XV_G_COUNT) { xv_gesture_rest(o); return false; }
    const key_t_ *k = LIB[id].k; int n = LIB[id].n;
    if (t >= k[n-1].t) { conv(&k[n-1], &k[n-1], 0, o); return false; }
    int i = 0; while (i < n-2 && t >= k[i+1].t) i++;
    conv(&k[i], &k[i+1], xv_smooth((t - k[i].t) / (k[i+1].t - k[i].t)), o);
    return true;
}
