#include "xv_gait.h"
#include <string.h>

static xv_pose2 compose(xv_pose2 a, float x, float y, float yaw) {
    float c = cosf(a.yaw), s = sinf(a.yaw);
    return (xv_pose2){a.x + c*x - s*y, a.y + s*x + c*y, xv_wrap(a.yaw + yaw)};
}
/* ZMP goal under a foot: slightly toward the foot centre from the ankle. */
static void foot_zmp(const xv_config_t *c, const xv_pose2 *f, float *x, float *y) {
    xv_pose2 p = compose(*f, c->foot_cx * 0.35f, 0, 0); *x = p.x; *y = p.y;
}
static void centre_zmp(const xv_gait_t *g, xv_step_t *e) {
    float ax, ay, bx, by;
    foot_zmp(g->c, &e->foot[0], &ax, &ay); foot_zmp(g->c, &e->foot[1], &bx, &by);
    e->zx = 0.5f*(ax + bx); e->zy = 0.5f*(ay + by);
}
static bool moving(const xv_gait_t *g) {
    return g->want;
}
/* Plan the entry that follows `p`. `sup` is the last single-support side. */
static void plan_next(const xv_gait_t *g, const xv_step_t *p, int8_t *last, bool *closing, xv_step_t *n) {
    const xv_config_t *c = g->c;
    *n = *p;
    bool go = moving(g);
    /* when stopping, take one extra step to bring the feet level, then settle on both */
    if (!go && (*closing || *last == 0)) { n->support = 0; centre_zmp(g, n); *last = 0; return; }
    int8_t sup = *last ? (int8_t)-*last : (int8_t)(g->cmd[1] > 0 || (g->cmd[1] == 0 && g->cmd[2] > 0) ? -1 : 1);
    int si = sup > 0 ? 0 : 1, sw = 1 - si;
    float dx = 0, dy = 0, dw = 0;
    if (go) {
        dx = xv_clamp(g->cmd[0] * c->step_time, -c->max_dx * 0.6f, c->max_dx);
        dy = xv_clamp(g->cmd[1] * c->step_time * 2, -c->max_dy, c->max_dy);
        dw = xv_clamp(g->cmd[2] * c->step_time * 2, -c->max_dyaw, c->max_dyaw);
        /* sideways and turning motion is taken by the leg that can move outward */
        if (dy * sup > 0) dy = 0;
        if (dw * sup > 0) dw = 0;
    } else *closing = true;
    n->support = sup;
    n->foot[sw] = compose(n->foot[si], dx, -sup * c->foot_sep + dy, dw);
    foot_zmp(c, &n->foot[si], &n->zx, &n->zy);
    *last = sup;
}
static void replan(xv_gait_t *g) {
    int8_t last = g->q[0].support;
    bool closing = false;
    if (last && !g->want) {
        /* already level? then the active step was the closing step */
        const xv_pose2 *l = &g->q[0].foot[0], *r = &g->q[0].foot[1];
        float dx = cosf(l->yaw)*(r->x - l->x) + sinf(l->yaw)*(r->y - l->y);
        closing = fabsf(dx) < 0.02f * g->c->max_dx && fabsf(xv_wrap(l->yaw - r->yaw)) < 0.01f;
    }
    for (int i = 1; i < XV_QN; i++) plan_next(g, &g->q[i-1], &last, &closing, &g->q[i]);
}
void xv_gait_reset(xv_gait_t *g, const xv_config_t *c) {
    memset(g, 0, sizeof *g);
    g->c = c;
    for (int i = 0; i < 2; i++) { g->q[0].foot[i].y = (i ? -0.5f : 0.5f) * c->foot_sep; g->from[i] = g->q[0].foot[i]; }
    centre_zmp(g, &g->q[0]);
    g->com[0] = g->pz[0] = g->zmp[0] = g->q[0].zx; g->com[1] = g->pz[1] = g->zmp[1] = g->q[0].zy;
    replan(g);
}
void xv_gait_command(xv_gait_t *g, float vx, float vy, float wz) {
    g->cmd[0] = vx; g->cmd[1] = vy; g->cmd[2] = wz;
    g->want = fabsf(vx) + fabsf(vy) + fabsf(wz) > 1e-6f;
}
bool xv_gait_active(const xv_gait_t *g) {
    if (g->want || g->q[0].support) return true;
    float v = fabsf(g->vel[0]) + fabsf(g->vel[1]), e = fabsf(g->com[0] - g->q[0].zx) + fabsf(g->com[1] - g->q[0].zy);
    return v > 0.05f * g->c->foot_sep || e > 0.05f * g->c->foot_sep;
}
void xv_gait_adjust(xv_gait_t *g, float dx, float dy) { g->adj[0] = dx; g->adj[1] = dy; }

static void zmp_at(const xv_gait_t *g, float t, float *x, float *y) {
    const float T = g->c->step_time, D = T * g->c->ds_ratio;
    int i = (int)(t / T);
    if (i > XV_QN - 1) i = XV_QN - 1;
    float tl = t - i*T, px = i ? g->q[i-1].zx : g->pz[0], py = i ? g->q[i-1].zy : g->pz[1];
    float k = tl < D ? tl / D : 1.f;
    *x = xv_lerp(px, g->q[i].zx, k); *y = xv_lerp(py, g->q[i].zy, k);
}
static void preview(xv_gait_t *g) {
    const xv_config_t *c = g->c;
    float zx, zy, ux = 0, uy = 0;
    zmp_at(g, g->t, &zx, &zy);
    g->esum[0] += g->zmp[0] - zx; g->esum[1] += g->zmp[1] - zy;
    for (int i = 0; i < c->n_preview; i++) {
        float x, y;
        zmp_at(g, g->t + (i + 1) * c->dt_gait, &x, &y);
        ux += c->kp[i] * x; uy += c->kp[i] * y;
    }
    g->jerk[0] = ux - c->ki*g->esum[0] - c->kx[0]*g->com[0] - c->kx[1]*g->vel[0] - c->kx[2]*g->acc[0];
    g->jerk[1] = uy - c->ki*g->esum[1] - c->kx[0]*g->com[1] - c->kx[1]*g->vel[1] - c->kx[2]*g->acc[1];
}
void xv_gait_step(xv_gait_t *g, float dt, xv_gait_out_t *o) {
    const xv_config_t *c = g->c;
    const float T = c->step_time, D = T * c->ds_ratio;
    if (g->tick <= 0.f) { preview(g); g->tick += c->dt_gait; }
    g->tick -= dt;
    for (int k = 0; k < 2; k++) {
        g->com[k] += dt*(g->vel[k] + dt*(0.5f*g->acc[k] + dt*g->jerk[k]/6));
        g->vel[k] += dt*(g->acc[k] + 0.5f*dt*g->jerk[k]);
        g->acc[k] += dt*g->jerk[k];
        g->zmp[k] = g->com[k] - c->com_z / XV_G * g->acc[k];
    }
    g->t += dt;
    if (g->t >= T) {
        g->t -= T;
        if (g->q[0].support) {
            g->steps++;
            if (g->adj[0] != 0.f || g->adj[1] != 0.f) {      /* the foot really landed here: re-anchor the plan */
                xv_pose2 *f = &g->q[0].foot[g->q[0].support > 0 ? 1 : 0];
                f->x += g->adj[0]; f->y += g->adj[1];
                replan(g);
            }
        }
        g->from[0] = g->q[0].foot[0]; g->from[1] = g->q[0].foot[1];
        g->pz[0] = g->q[0].zx; g->pz[1] = g->q[0].zy;
        g->yaw0 = g->yaw;
        memmove(&g->q[0], &g->q[1], sizeof(xv_step_t) * (XV_QN - 1));
        g->adj[0] = g->adj[1] = 0;
        replan(g);
    }
    const xv_step_t *e = &g->q[0];
    float yt = e->foot[0].yaw + 0.5f * xv_wrap(e->foot[1].yaw - e->foot[0].yaw);
    g->yaw = g->yaw0 + xv_wrap(yt - g->yaw0) * xv_smooth(g->t / T);
    o->support = e->support; o->phase = g->t / T; o->yaw = g->yaw;
    float sp = xv_clamp((g->t - D) / (T - D), 0.f, 1.f);
    for (int i = 0; i < 2; i++) {
        bool swing = e->support && ((e->support > 0) == (i == 1));
        if (swing) {
            float k = xv_smooth(sp / 0.94f);        /* arrive over the target just before touchdown */
            xv_pose2 b = e->foot[i];
            b.x += g->adj[0]; b.y += g->adj[1];
            o->foot[i].x = xv_lerp(g->from[i].x, b.x, k);
            o->foot[i].y = xv_lerp(g->from[i].y, b.y, k);
            o->fyaw[i] = g->from[i].yaw + xv_wrap(b.yaw - g->from[i].yaw) * k;
            float h = sinf(XV_PI * sp);
            o->foot[i].z = c->step_height * h * h;
        } else {
            o->foot[i] = (xv_v3){g->from[i].x, g->from[i].y, 0}; o->fyaw[i] = g->from[i].yaw;
        }
    }
    for (int k = 0; k < 2; k++) { o->com[k] = g->com[k]; o->vel[k] = g->vel[k]; o->zmp[k] = g->zmp[k]; }
}
