#include "xv_robot.h"
#include "xv_kin.h"
#include <string.h>

/* Foot poses are planned in a level frame that sits at the trunk origin and faces the heading. */
static void leg(xv_robot_t *r, int i, xv_v3 p, float fyaw, float toe, float pitch, float roll) {
    const xv_config_t *c = r->c;
    /* lift the ankle around the toe edge when the sole pitches down */
    float xt = c->foot_cx + 0.42f * c->foot_l, st = sinf(toe), ct = cosf(toe), ha = c->ankle_h, dx = xt * (1 - ct) + ha * st, dz = xt * st + ha * (ct - 1);
    p.x += cosf(fyaw) * dx; p.y += sinf(fyaw) * dx; p.z += dz;
    xv_m3 rr = xv_rx(roll), rp = xv_ry(pitch), T = xv_mul(&rp, &rr), a = xv_rz(fyaw), b = xv_ry(toe), F = xv_mul(&a, &b), R = xv_tmul(&T, &F);
    float q[6]; xv_leg_ik(c, i ? -1 : 1, xv_tmulv(&T, p), &R, q); memcpy(&r->q_ref[i*6], q, sizeof q);
}
static void arms(xv_robot_t *r, float l, float rr, float elbow, float spread, float dt) {
    float k = dt / (dt + 0.02f), w = 0.12f + spread, t[XV_UPPER] = {l, w, 0, elbow, rr, -w, 0, elbow, 0, 0, 0, 0};
    for (int i = 0; i < XV_UPPER; i++) r->q_ref[12+i] += k * (t[i] - r->q_ref[12+i]);
}
float xv_dyn_flight_time(const xv_robot_t *r) { return r->dyn.peak_air; }
static void next(xv_dyn_t *d, xv_dyn_phase_t p) { d->ph = p; d->t = 0; }

bool xv_dyn_start(xv_robot_t *r, int skill) {
    xv_dyn_t *d = &r->dyn; const xv_config_t *c = r->c;
    if (skill < 0 || skill >= XV_S_COUNT) return false;
    memset(d, 0, sizeof *d); d->skill = skill; next(d, XV_D_CROUCH);
    d->drop0 = r->drop; d->yaw_ref = r->ahrs.yaw; d->sup = 0;
    for (int i = 0; i < 2; i++) { d->pf[i][0] = c->com_x - 0.35f * c->foot_cx; d->pf[i][1] = (i ? -0.5f : 0.5f) * c->foot_sep; d->pf[i][2] = c->ankle_h - (c->hip_z - r->drop); }
    return true;
}

/* Backflip: play the planned whole-body motion up to touchdown. Near the end the legs are turned by whatever the body
 * is ahead of or behind the plan, so that the soles meet the floor flat. */
static bool flip(xv_robot_t *r, float dt) {
    xv_dyn_t *d = &r->dyn; const xv_config_t *c = r->c; const float *P = c->dyn[XV_S_BACKFLIP]; const float ts = sqrtf(c->scale), W = c->mass * XV_G, T = c->t_flip;
    if (d->ph == XV_D_CROUCH) {                /* slowly into the first pose, balancing on the ankles */
        const float *k = c->flip[0]; float u = xv_smooth(d->t / (P[XV_J_T_CROUCH] * ts)), a = dt / (dt + 0.006f), up = xv_clamp(c->k_tilt * (r->ahrs.pitch - k[0] * u) + c->k_rate * r->ahrs.gyro.y, -0.3f, 0.3f);
        r->bal[0] += a * (up - r->bal[0]);
        for (int i = 0; i < 2; i++) { float *l = &r->q_ref[6*i], *q0 = d->pf[0]; if (d->t <= dt * 1.5f) { q0[0] = l[2]; q0[1] = l[3]; q0[2] = l[4]; } l[0] = l[1] = 0; l[2] = xv_lerp(q0[0], k[1], u); l[3] = xv_lerp(q0[1], k[2], u); l[4] = xv_lerp(q0[2], k[3], u) + r->bal[0]; l[5] = xv_clamp(c->k_tilt * r->ahrs.roll + c->k_rate * r->ahrs.gyro.x, -0.2f, 0.2f); }
        arms(r, k[4] * u, k[4] * u, xv_lerp(-0.35f, k[5], u), 0, dt);
        if (d->t > (P[XV_J_T_CROUCH] + 0.3f) * ts) { next(d, XV_D_PUSH); d->rot = r->ahrs.pitch; }
        return true;
    }
    float f = xv_clamp(d->t / T, 0.f, 1.f) * (XV_FK - 1), v[6]; int n = (int)f; if (n > XV_FK - 2) n = XV_FK - 2; f -= (float)n;
    const float *a = c->flip[n > 0 ? n - 1 : 0], *b = c->flip[n], *e = c->flip[n + 1], *g = c->flip[n < XV_FK - 2 ? n + 2 : XV_FK - 1];
    for (int i = 0; i < 6; i++) { float m0 = 0.5f * (e[i] - a[i]), m1 = 0.5f * (g[i] - b[i]), D = e[i] - b[i]; v[i] = b[i] + f * (m0 + f * (3*D - 2*m0 - m1 + f * (m0 + m1 - 2*D))); }
    float w = d->ph == XV_D_LAND ? 0.f : xv_smooth((d->t / c->t_touch - 0.80f) / 0.15f), err = xv_clamp(v[0] - d->rot, -0.7f, 0.7f) * w; r->bal[1] = 0;
    /* on the ground: press the toes or heels to bring the body back to the planned turn */
    float rate = ((e[0] - a[0]) * (1 - f) + (g[0] - b[0]) * f) * 0.5f * (XV_FK - 1) / T; r->bal[0] = xv_clamp(P[XV_J_ARM_BACK] * (d->rot - v[0]) + P[XV_J_ARM_LEAD] * (r->ahrs.gyro.y - rate), -0.35f, 0.35f);
    bool up = r->load[0] + r->load[1] < 0.05f * W;
    for (int i = 0; i < 2; i++) { float *l = &r->q_ref[6*i]; l[0] = 0; l[1] = up ? 0 : l[1] * 0.98f; l[2] = v[1] + err; l[3] = v[2]; l[4] = v[3] + (up ? 0 : r->bal[0]); l[5] = up ? 0 : xv_clamp(c->k_tilt * r->ahrs.roll + c->k_rate * r->ahrs.gyro.x, -0.2f, 0.2f); }
    arms(r, v[4], v[4], v[5], 0, dt); for (int i = 0; i < 2; i++) { r->q_ref[12 + 4*i] = v[4]; r->q_ref[15 + 4*i] = v[5]; }
    if (d->ph == XV_D_LAND) return d->t < T;          /* finished: xv_robot.c straightens the robot up */
    d->ph = up ? XV_D_FLIGHT : XV_D_PUSH; if (up) d->air += dt;
    /* touchdown sets the clock of the landing: early or late contact must not upset it */
    if (d->t > 0.85f * c->t_touch && !up) { d->t = c->t_touch; d->ph = XV_D_LAND; d->peak_air = d->air; }
    else if (d->t > c->t_touch) { d->t = c->t_touch; if (d->air > 0.9f * ts) return false; }
    return true;
}

static bool jump(xv_robot_t *r, const xv_sensors_t *s, float dt) {
    xv_dyn_t *d = &r->dyn; const xv_config_t *c = r->c; const float *P = c->dyn[d->skill];
    const float L = c->thigh + c->shin, ts = sqrtf(c->scale), W = c->mass * XV_G, base = c->com_x - 0.35f * c->foot_cx;
    float load = r->load[0] + r->load[1], drop, x, lean, toe = 0, psi, arm, wide = 0, ma = 0;      /* ma: share of measured attitude used to keep the soles level */
    d->t += dt;
    if (load < 0.08f * W) d->t_air += dt; else d->t_air = 0;
    if (d->skill == XV_S_BACKFLIP) return flip(r, dt);
    float u;
    switch (d->ph) {
    case XV_D_CROUCH: u = xv_smooth(d->t / (P[XV_J_T_CROUCH] * ts));
        drop = xv_lerp(c->crouch, P[XV_J_CROUCH] * L, u); x = P[XV_J_X_CROUCH] * L * u; lean = P[XV_J_LEAN_CROUCH] * u; psi = P[XV_J_WINDUP] * u; wide = P[XV_J_SPREAD] * u; arm = xv_lerp(0.1f, P[XV_J_ARM_BACK], u);
        if (u >= 1.f && d->t > P[XV_J_T_CROUCH] * ts + 0.08f * ts) next(d, XV_D_PUSH);
        break;
    case XV_D_PUSH: { u = xv_clamp(d->t / (P[XV_J_T_PUSH] * ts), 0.f, 1.f); float v = u*u*(1.6f - 0.6f*u);
        drop = xv_lerp(P[XV_J_CROUCH], P[XV_J_EXTEND], v) * L; x = xv_lerp(P[XV_J_X_CROUCH], P[XV_J_X_PUSH], v) * L; lean = xv_lerp(P[XV_J_LEAN_CROUCH], P[XV_J_LEAN_PUSH], v);
        toe = P[XV_J_TOE] * xv_clamp((u - 0.55f) / 0.45f, 0.f, 1.f); /* wide arms while the floor turns the body, close arms in the air: the spin speeds up */
        wide = P[XV_J_SPREAD]; float w = xv_clamp((u - P[XV_J_T_TWIST]) / (1 - P[XV_J_T_TWIST]), 0.f, 1.f); psi = xv_lerp(P[XV_J_WINDUP], P[XV_J_TWIST], w*w*(1.6f - 0.6f*w));
        arm = xv_lerp(P[XV_J_ARM_BACK], P[XV_J_ARM_UP], xv_smooth(u + P[XV_J_ARM_LEAD]));
        if ((u > 0.5f && d->t_air > 0.006f) || d->t > 1.8f * P[XV_J_T_PUSH] * ts) { d->psi0 = psi; d->air = 0; next(d, XV_D_FLIGHT); }
        break; }
    case XV_D_FLIGHT: u = xv_smooth(d->t / (0.13f * ts));
        drop = xv_lerp(P[XV_J_EXTEND], P[XV_J_TUCK], u) * L; x = xv_lerp(P[XV_J_X_PUSH], P[XV_J_X_LAND], u) * L; lean = xv_lerp(P[XV_J_LEAN_PUSH], 0, u); toe = P[XV_J_TOE] * (1 - u);
        psi = d->psi0 * (1 - u); arm = P[XV_J_ARM_UP]; ma = u; d->air += dt;
        if ((d->t > 0.05f * ts && load > 0.15f * W) || d->t > 1.2f) { d->peak_air = d->air; d->drop0 = drop; d->x0 = x; d->psi = 0; next(d, XV_D_LAND); }
        break;
    case XV_D_LAND: d->soft = xv_lerp(0.35f, 1.f, xv_clamp(d->t / (P[XV_J_T_ABSORB] * ts), 0.f, 1.f)); u = xv_clamp(d->t / (P[XV_J_T_ABSORB] * ts), 0.f, 1.f); u = u * (2 - u);
        drop = xv_lerp(d->drop0, P[XV_J_ABSORB] * L, u); x = xv_lerp(d->x0, 0, u); lean = xv_lerp(d->lean0, P[XV_J_LEAN_LAND], u); /* still turning? the hips give way and slow the spin instead of tearing the feet loose */
        d->psi = xv_clamp(d->psi - r->ahrs.gyro.z * (1 - u) * dt, -0.55f, 0.55f); psi = d->psi; arm = xv_lerp(P[XV_J_ARM_UP], -0.5f, u); ma = 1 - u;
        if (d->t > (P[XV_J_T_ABSORB] + 0.25f) * ts) next(d, XV_D_RISE);
        break;
    default: u = xv_smooth(d->t / (P[XV_J_T_RISE] * ts));
        drop = xv_lerp(P[XV_J_ABSORB] * L, c->crouch, u); x = 0; lean = P[XV_J_LEAN_LAND] * (1 - u); psi = d->psi * (1 - u); arm = xv_lerp(-0.5f, 0.1f, u);
        break;
    }
    float k = dt / (dt + 0.006f), lim = 0.35f;
    bool ground = d->ph != XV_D_FLIGHT;
    float kt = d->ph >= XV_D_LAND ? P[XV_J_K_TILT] : c->k_tilt, kr = d->ph >= XV_D_LAND ? P[XV_J_K_RATE] : c->k_rate;
    float up = ground ? xv_clamp(kt * (r->ahrs.pitch - lean) + kr * r->ahrs.gyro.y, -lim, lim) : 0, ur = ground ? xv_clamp(kt * r->ahrs.roll + kr * r->ahrs.gyro.x, -lim, lim) : 0;
    r->bal[0] += k * (up - r->bal[0]); r->bal[1] += k * (ur - r->bal[1]);
    float pitch = xv_lerp(lean, r->ahrs.pitch, ma), roll = r->ahrs.roll * ma, sep = 0.5f * c->foot_sep * xv_lerp(1.f, P[XV_J_SEP], d->ph == XV_D_RISE ? 1 - xv_smooth(d->t / (P[XV_J_T_RISE] * ts)) : (d->ph == XV_D_FLIGHT || d->ph == XV_D_LAND ? 1.f : 0.f));
    if (d->ph == XV_D_RISE) sep = 0.5f * c->foot_sep * P[XV_J_SEP];     /* the feet stay where they landed */
    for (int i = 0; i < 2; i++) {
        float px = base - x, py = i ? -sep : sep, cy = cosf(psi), sy = sinf(psi);
        xv_v3 q = {cy*px - sy*py, sy*px + cy*py, c->ankle_h - (c->hip_z - drop)}; float yw = psi;
        if (d->blend && d->ph == XV_D_LAND) {       /* coming out of a run: bring the feet together instead of snatching them */
            float b = xv_smooth(d->t / (0.30f * ts)); q.x = xv_lerp(d->p0[i][0], q.x, b); q.y = xv_lerp(d->p0[i][1], q.y, b); q.z = xv_lerp(d->p0[i][2], q.z, b); yw = xv_lerp(d->yaw0[i], psi, b);
        }
        leg(r, i, q, yw, toe, pitch, roll);
        if (d->ph != XV_D_FLIGHT) { r->q_ref[i*6+4] += r->bal[0]; r->q_ref[i*6+5] += r->bal[1]; }
    }
    arms(r, arm, arm, d->ph == XV_D_FLIGHT || d->ph == XV_D_PUSH ? P[XV_J_ELBOW] : -0.5f, wide, dt);
    if (d->ph == XV_D_RISE && d->t > P[XV_J_T_RISE] * ts + 0.2f) return false;
    (void)s; return true;
}

static bool run(xv_robot_t *r, const xv_sensors_t *s, float dt) {
    xv_dyn_t *d = &r->dyn; const xv_config_t *c = r->c; const float *P = c->dyn[XV_S_RUN];
    const float L = c->thigh + c->shin, ts = sqrtf(c->scale), W = c->mass * XV_G, Ts = P[XV_R_T_STANCE] * ts, Tf = P[XV_R_T_FLIGHT] * ts, base = c->com_x - 0.35f * c->foot_cx;
    d->t += dt; d->t_step += dt;
    if (d->ph == XV_D_CROUCH) {             /* settle into the running crouch, weight on both feet */
        float u = xv_smooth(d->t / (0.5f * ts)), drop = xv_lerp(c->crouch, P[XV_R_DROP] * L, u);
        for (int i = 0; i < 2; i++) { d->pf[i][0] = base; d->pf[i][1] = (i ? -0.5f : 0.5f) * c->foot_sep; d->pf[i][2] = c->ankle_h - (c->hip_z - drop); leg(r, i, (xv_v3){d->pf[i][0], d->pf[i][1], d->pf[i][2]}, 0, 0, 0, 0); }
        arms(r, 0.1f, 0.1f, -1.2f * u, 0, dt);
        if (u >= 1.f) { d->sup = 1; d->t_step = 0; d->prev_ok = false; memcpy(d->from, d->pf[0], sizeof d->from); next(d, XV_D_PUSH); }
        return true;
    }
    /* measured stance foot in the level frame gives the trunk velocity */
    int a = d->sup > 0 ? 1 : 0, b = 1 - a;      /* a = foot on the ground (or last), b = swinging */
    xv_m3 rr = xv_rx(r->ahrs.roll), rp = xv_ry(r->ahrs.pitch), T = xv_mul(&rp, &rr);
    xv_v3 pm; xv_m3 Rm; xv_leg_fk(c, a ? -1 : 1, &s->q[a*6], &pm, &Rm); pm = xv_mulv(&T, pm);
    if (d->ph == XV_D_PUSH && r->load[a] > 0.1f * W) {
        if (d->prev_ok) { float k = dt / (dt + 0.02f * ts); d->vel[0] += k * (-(pm.x - d->prev[0]) / dt - d->vel[0]); d->vel[1] += k * (-(pm.y - d->prev[1]) / dt - d->vel[1]); }
        d->prev[0] = pm.x; d->prev[1] = pm.y; d->prev_ok = true;
    } else d->prev_ok = false;
    float ka = dt / (dt + 0.6f * ts); r->cmd_f[0] += ka * (r->cmd[0] - r->cmd_f[0]); r->cmd_f[2] += ka * (r->cmd[2] - r->cmd_f[2]);
    const float vd = r->cmd_f[0], wz = r->cmd_f[2];
    d->yaw_ref = xv_wrap(d->yaw_ref + wz * dt); float ey = xv_clamp(xv_wrap(d->yaw_ref - r->ahrs.yaw), -0.3f, 0.3f);
    /* where the swinging foot should land */
    float side = b ? -1.f : 1.f, xt = base + P[XV_R_X] * L + d->vel[0] * Ts * 0.5f + P[XV_R_KV] * ts * (d->vel[0] - vd), yt = side * 0.5f * c->foot_sep * P[XV_R_SEP] + d->vel[1] * Ts * 0.5f + P[XV_R_KVY] * ts * d->vel[1];
    xt = xv_clamp(xt, -0.45f * L, 0.45f * L); if (yt * side < 0.25f * c->foot_sep) yt = side * 0.25f * c->foot_sep;
    if (yt * side > 1.4f * c->foot_sep) yt = side * 1.4f * c->foot_sep;
    float h0 = c->hip_z - P[XV_R_DROP] * L, toe = 0, lean = P[XV_R_LEAN0] + P[XV_R_LEAN] * vd / sqrtf(XV_G * L);
    if (d->ph == XV_D_PUSH) {
        float u = xv_clamp(d->t_step / Ts, 0.f, 1.f), vs = xv_lerp(d->vel[0], vd, P[XV_R_SWEEP]);
        d->pf[a][0] -= vs * dt; d->pf[a][1] -= d->vel[1] * P[XV_R_YSWEEP] * dt;
        d->pf[a][2] = c->ankle_h - (h0 - P[XV_R_DIP] * L * sinf(XV_PI * u) + P[XV_R_PUSH] * L * u * u);
        toe = P[XV_R_TOE] * xv_clamp((u - 0.6f) / 0.4f, 0.f, 1.f); d->fyaw[a] = -P[XV_R_KYAW] * ey * u;
        if (d->t_step >= Ts) { next(d, XV_D_FLIGHT); d->air = 0; }
    } else {
        d->air += dt; float k = dt / (dt + 0.03f * ts); d->pf[a][2] += k * (c->ankle_h - h0 + P[XV_R_CLEAR] * L - d->pf[a][2]); d->fyaw[a] *= 1 - k;
    }
    float u = xv_clamp(d->t_step / (Ts + Tf), 0.f, 1.f), k = xv_smooth(u / 0.9f);
    d->pf[b][0] = xv_lerp(d->from[0], xt, k); d->pf[b][1] = xv_lerp(d->from[1], yt, k);
    float lift = sinf(XV_PI * xv_clamp(u, 0.f, 1.f)); d->pf[b][2] = xv_lerp(d->from[2], c->ankle_h - h0, k) + P[XV_R_CLEAR] * L * lift; d->fyaw[b] = P[XV_R_KYAW] * ey * k;
    if (u > 0.6f && r->load[b] > 0.12f * W) {       /* touchdown: swap legs */
        d->peak_air = d->ph == XV_D_FLIGHT ? d->air : 0; d->steps++; r->gait.steps++;
        xv_v3 q; xv_leg_fk(c, b ? -1 : 1, &s->q[b*6], &q, &Rm); q = xv_mulv(&T, q); d->pf[b][0] = q.x; d->pf[b][1] = q.y;
        memcpy(d->from, d->pf[a], sizeof d->from); d->sup = b ? 1 : -1; d->t_step = 0; d->prev_ok = false; next(d, XV_D_PUSH);
        if (r->cmd[0] <= 0 && vd < 0.12f * sqrtf(XV_G * L) && d->steps > 3) d->stopping = true;
    } else if (d->t_step > Ts + 3.f * Tf + 0.3f * ts) d->ph = XV_D_PUSH, d->t_step = 0;
    r->distance += fabsf(d->vel[0]) * dt;
    /* stance leg turns the trunk toward the wanted lean; the free leg follows the measured trunk */
    float ep = r->ahrs.pitch - lean, ap = r->ahrs.pitch, ar = r->ahrs.roll;
    for (int i = 0; i < 2; i++) {
        bool st = i == a && d->ph == XV_D_PUSH; xv_v3 p = {d->pf[i][0], d->pf[i][1], d->pf[i][2]};
        float dp = st ? xv_clamp(P[XV_R_KP_PITCH] * ep + P[XV_R_KD_PITCH] * ts * r->ahrs.gyro.y, -0.35f, 0.35f) : 0, dr = st ? xv_clamp(P[XV_R_KP_ROLL] * ar + P[XV_R_KD_ROLL] * ts * r->ahrs.gyro.x, -0.35f, 0.35f) : 0;
        leg(r, i, p, d->fyaw[i], i == a ? toe : 0, ap - dp, ar - dr);
    }
    float sw = xv_clamp((d->pf[1][0] - d->pf[0][0]) / (0.5f * L), -1.f, 1.f) * P[XV_R_ARM];
    arms(r, 0.1f - sw, 0.1f + sw, -1.3f, 0, dt);        /* each arm swings with the opposite leg, which keeps the body from twisting */
    d->soft = d->ph == XV_D_PUSH ? 1.f - P[XV_R_SOFT] * xv_clamp(1.f - d->t_step / (0.35f * Ts), 0.f, 1.f) : 1.f;
    if (d->stopping) {      /* one last landing on both feet with the jump's shock absorber */
        d->blend = true; memcpy(d->p0, d->pf, sizeof d->p0); d->yaw0[0] = d->fyaw[0]; d->yaw0[1] = d->fyaw[1];
        d->skill = XV_S_JUMP; d->drop0 = P[XV_R_DROP] * L; d->x0 = 0; d->psi = 0; next(d, XV_D_LAND);
    }
    return true;
}

/* How high are the feet? Ballistic flight from the speed the legs gave the trunk at take-off. For telemetry only. */
static void altitude(xv_robot_t *r, const xv_sensors_t *s, float dt) {
    xv_dyn_t *d = &r->dyn; xv_v3 a, b; xv_m3 R; float g = 0.08f * r->c->mass * XV_G; int i = r->load[1] > r->load[0];
    xv_m3 rr = xv_rx(r->ahrs.roll), rp = xv_ry(r->ahrs.pitch), T = xv_mul(&rp, &rr);
    xv_leg_fk(r->c, 1, &s->q[0], &a, &R); xv_leg_fk(r->c, -1, &s->q[6], &b, &R); a = xv_mulv(&T, a); b = xv_mulv(&T, b);
    if (r->load[0] + r->load[1] > g) {
        xv_v3 p = i ? b : a; float k = dt / (dt + 0.015f);
        if (d->hs == i + 1) { d->v0[0] += k * ((d->x_prev - p.x) / dt - d->v0[0]); d->v0[1] += k * ((d->h_prev - p.z) / dt - d->v0[1]); }
        d->x_prev = p.x; d->h_prev = p.z; d->hs = (int8_t)(i + 1); d->t_fly = 0; d->alt = 0; d->h0 = -p.z;
    } else { d->t_fly += dt; d->alt = xv_clamp(d->h0 + d->v0[1] * d->t_fly - 0.5f * XV_G * d->t_fly * d->t_fly - fmaxf(-a.z, -b.z), 0.f, r->c->scale); }
}
bool xv_dyn_step(xv_robot_t *r, const xv_sensors_t *s, float dt) { altitude(r, s, dt); if (r->dyn.ph == XV_D_PUSH || r->dyn.ph == XV_D_FLIGHT) r->dyn.rot += r->ahrs.gyro.y * dt;  return r->dyn.skill == XV_S_RUN ? run(r, s, dt) : jump(r, s, dt); }
