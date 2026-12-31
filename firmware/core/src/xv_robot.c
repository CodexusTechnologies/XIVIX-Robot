#include "xv_robot.h"
#include "xv_kin.h"
#include <string.h>

#define CMD_TIMEOUT 1.5f            /* s without a fresh WALK command before the robot stops itself */
#define TILT_FALL   0.62f           /* rad: no recovery expected beyond this */
#define T_RISE      2.0f

static const char *NAMES[] = {"boot","calibrating","ready","rising","stand","walk","gesture","lowering","falling","fallen","fault","estop","jump","run","getup"};
const char *xv_state_name(int s) { return s >= 0 && s <= XV_GETUP ? NAMES[s] : "?"; }
unsigned xv_robot_sizeof(void) { return (unsigned)sizeof(xv_robot_t); }

void xv_robot_get_drag(const xv_robot_t *r, float *o) { memcpy(o, r->drag, sizeof r->drag); }

void xv_robot_get_extra(const xv_robot_t *r, float o[4]) { bool d = r->state == XV_JUMP || r->state == XV_RUN; o[0] = d ? r->dyn.alt : 0; o[1] = d ? r->dyn.v0[0] : 0; o[2] = (float)r->hold.ph; o[3] = r->hold.load; }
static void go(xv_robot_t *r, xv_state_t s) { if (r->state != s) { r->state = s; r->t_state = 0; } }

void xv_robot_init(xv_robot_t *r, const xv_config_t *c) {
    memset(r, 0, sizeof *r);
    r->c = c; r->gesture = -1; r->drop = c->crouch;
    xv_ahrs_init(&r->ahrs, 0.10f / sqrtf(c->scale));
    xv_gait_reset(&r->gait, c);
}

static float c_getup(const xv_robot_t *r) { return r->c->t_getup; }
static void start_getup(xv_robot_t *r) {
    float y = fabsf(r->ahrs.acc_lp.y); r->faults &= ~XV_F_FALL; r->hold.ph = XV_H_NONE; r->com_dx = r->hold_drop = 0;
    /* on its back: roll over; on its side: spread the arms, that tips it onto its front or back; on its front: straighten */
    r->rolling = true; r->key = y > 6.5f ? XV_RK : (r->ahrs.acc_lp.x > 0 ? 0 : XV_RK + 2);
    r->tries++; r->dyn.skill = XV_S_JUMP; r->state = XV_GETUP; r->t_state = 0;
}
static bool dynamic(const xv_robot_t *r) { return r->state == XV_JUMP || r->state == XV_RUN; }
static bool lying(const xv_robot_t *r) { return fabsf(r->ahrs.pitch) > 0.9f || fabsf(r->ahrs.roll) > 0.9f; }
static bool balanced(const xv_robot_t *r) { return r->state == XV_STAND || r->state == XV_WALK || r->state == XV_GESTURE; }

bool xv_robot_command(xv_robot_t *r, xv_cmd_t cmd, float a, float b, float w) {
    if (isnan(a) || isnan(b) || isnan(w)) return false;
    switch (cmd) {
    case XV_CMD_ESTOP: r->faults |= XV_F_ESTOP; go(r, XV_ESTOP); return true;
    case XV_CMD_CLEAR:
        if (r->state != XV_FAULT && r->state != XV_FALLEN && r->state != XV_ESTOP) return false;
        r->faults = 0; memset(r->oc_time, 0, sizeof r->oc_time); memset(r->lost, 0, sizeof r->lost); r->t_imu_bad = 0;
        go(r, XV_CALIB); return true;
    case XV_CMD_STAND:
        /* a robot on the floor has to get up first */
        if (fabsf(r->ahrs.roll) > 0.35f || fabsf(r->ahrs.pitch) > 0.35f) return false;
        if (r->state == XV_READY || r->state == XV_LOWERING) { go(r, XV_RISING); return true; }
        return balanced(r);
    case XV_CMD_REST: r->cmd[0] = r->cmd[1] = r->cmd[2] = 0;
        if (r->state != XV_STAND || r->hold.ph) return false;
        go(r, XV_LOWERING); return true;
    case XV_CMD_WALK:
        if ((r->hold.ph && r->hold.ph != XV_H_CARRY) || (r->state != XV_STAND && r->state != XV_WALK) || (r->faults & XV_F_BATT_LOW)) return false;
        if (r->hold.ph) { a *= 0.55f; b *= 0.4f; w *= 0.55f; }          /* carry gently */
        r->cmd[0] = a; r->cmd[1] = b; r->cmd[2] = w; r->t_cmd = 0; r->faults &= ~XV_F_CMD_TIMEOUT;
        return true;
    case XV_CMD_STOP: r->cmd[0] = r->cmd[1] = r->cmd[2] = 0; return true;
    case XV_CMD_GETUP:
        if (r->state == XV_FALLEN) { if (r->faults & (XV_F_FATAL | XV_F_ESTOP | XV_F_BATT_LOW)) return false; }
        else if (r->state != XV_READY) return false;
        if (c_getup(r) <= 0 || !lying(r)) return false;
        r->tries = 0; start_getup(r); return true;
    case XV_CMD_AUTO_UP: r->no_auto_up = a < 0.5f; return true;
    case XV_CMD_PICK: case XV_CMD_PLACE: {
        xv_hold_t *h = &r->hold; const xv_config_t *k = r->c;
        if (r->state != XV_STAND || h->ph != (cmd == XV_CMD_PICK ? XV_H_NONE : XV_H_CARRY)) return false;
        if (cmd == XV_CMD_PICK) { if (a < 0.8f * k->sh_y || a > 1.08f * k->sh_y) return false; h->half_w = a; }
        float z = b - (k->hip_z - k->crouch) - k->sh_z, low = -0.42f * k->scale;     /* palms from the shoulder; squat for anything lower */
        h->drop = xv_clamp(low - z, 0.f, 0.26f * (k->thigh + k->shin)); z += h->drop;
        if (z < low - 0.002f * k->scale || z > -0.12f * k->scale) return false;
        h->z = z; h->h = b; h->ph = cmd == XV_CMD_PICK ? XV_H_REACH : XV_H_LOWER; h->t = 0; memcpy(h->from, &r->q_ref[12], sizeof h->from); return true; }
    case XV_CMD_GESTURE:
        if (r->hold.ph) return false;
        if (r->state != XV_STAND || a < 0 || a >= XV_G_COUNT) return false;
        r->gesture = (int)a; r->t_gesture = 0; go(r, XV_GESTURE); return true;
    case XV_CMD_JUMP:
        if (r->hold.ph || r->state != XV_STAND || a < 0 || a >= XV_S_RUN || !(r->c->skills & (1u << (int)a)) || (r->faults & (XV_F_BATT_LOW | XV_F_TEMP_WARN))) return false;
        if (!xv_dyn_start(r, (int)a)) return false;
        go(r, XV_JUMP); return true;
    case XV_CMD_RUN:
        if (r->hold.ph || (r->state != XV_STAND && r->state != XV_RUN) || !(r->c->skills & (1u << XV_S_RUN)) || (r->faults & (XV_F_BATT_LOW | XV_F_TEMP_WARN))) return false;
        r->cmd[0] = a <= 0 ? 0 : xv_clamp(a, 0.7f * r->c->run_vmax, r->c->run_vmax); r->cmd[1] = 0; r->cmd[2] = xv_clamp(w, -0.25f / sqrtf(r->c->scale), 0.25f / sqrtf(r->c->scale)); r->t_cmd = 0; r->faults &= ~XV_F_CMD_TIMEOUT;
        if (r->state == XV_STAND) { xv_dyn_start(r, XV_S_RUN); go(r, XV_RUN); }
        return true;
    case XV_CMD_HEAD:
        r->head[0] = xv_clamp(a, r->c->q_min[XV_HEAD_YAW], r->c->q_max[XV_HEAD_YAW]);
        r->head[1] = xv_clamp(b, r->c->q_min[XV_HEAD_PITCH], r->c->q_max[XV_HEAD_PITCH]); return true;
    default: return false;
    }
}

/* ------------------------------------------------------------------ safety */
static void safety(xv_robot_t *r, const xv_sensors_t *s, float dt) {
    const xv_config_t *c = r->c;
    if (s->estop) { r->faults |= XV_F_ESTOP; go(r, XV_ESTOP); return; }
    bool live = (r->state >= XV_RISING && r->state <= XV_LOWERING) || dynamic(r);
    const float tilt_max = !dynamic(r) ? TILT_FALL : (r->state == XV_JUMP && r->dyn.skill == XV_S_BACKFLIP && r->dyn.ph != XV_D_CROUCH ? 10.f : 1.0f);
    if (!s->imu_ok) { r->t_imu_bad += dt; if (r->t_imu_bad > 0.05f) r->faults |= XV_F_IMU; } else r->t_imu_bad = 0;
    bool warn = false;
    for (int i = 0; i < XV_NJ; i++) {
        if ((s->joints_ok & (1u << i)) || r->t_power < 1.2f) r->lost[i] = 0;   /* servos need about 1 s to boot */
        else if (++r->lost[i] > (uint16_t)(0.1f / dt)) r->faults |= XV_F_JOINT_LOST;
        /* sustained torque near stall means a jam or a blocked limb */
        if (fabsf(s->torque[i]) > 0.92f * c->tau_stall[i]) r->oc_time[i] += dt; else r->oc_time[i] = fmaxf(0, r->oc_time[i] - 2*dt);
        if (r->oc_time[i] > 0.6f) r->faults |= XV_F_OVERCURRENT;
        if (s->temp[i] > c->t_trip) r->faults |= XV_F_OVERTEMP;
        warn |= s->temp[i] > c->t_warn;
    }
    if (warn) r->faults |= XV_F_TEMP_WARN; else r->faults &= ~XV_F_TEMP_WARN;
    float kv = dt / (dt + 0.5f), ki = dt / (dt + 0.02f);
    if (r->vbat_f == 0) r->vbat_f = s->vbat;
    r->vbat_f += kv * (s->vbat - r->vbat_f); r->ibat_f += ki * (s->ibat - r->ibat_f);
    if (r->ibat_f > c->i_batt_max) r->faults |= XV_F_OVERCURRENT;
    if (r->vbat_f < c->v_cell_cut * c->cells) r->faults |= XV_F_BATT_CUT;
    if (r->vbat_f < c->v_cell_warn * c->cells) r->faults |= XV_F_BATT_LOW;
    else if (r->vbat_f > (c->v_cell_warn + 0.1f) * c->cells) r->faults &= ~XV_F_BATT_LOW;
    if ((r->faults & XV_F_FATAL) && (live || r->state == XV_READY || r->state == XV_CALIB)) go(r, XV_FAULT);
    if (live && r->state != XV_RISING && (fabsf(r->ahrs.roll) > tilt_max || fabsf(r->ahrs.pitch) > tilt_max)) {
        r->faults |= XV_F_FALL; r->falls++; r->hold.ph = XV_H_NONE; r->com_dx = r->hold_drop = 0; go(r, XV_FALLING);
    }
}

/* --------------------------------------------------------------- estimation */
static void estimate(xv_robot_t *r, const xv_sensors_t *s, float dt) {
    const xv_config_t *c = r->c;
    r->load[0] = s->force[0] + s->force[1] + s->force[2] + s->force[3];
    r->load[1] = s->force[4] + s->force[5] + s->force[6] + s->force[7];
    int8_t sup = r->gout.support ? r->gout.support : 1;
    int si = sup > 0 ? 0 : 1;
    /* CoP inside the support foot, from the four corner sensors */
    const float *f = &s->force[si*4]; float N = r->load[si];
    if (N > 0.1f * c->mass * XV_G) {
        float hx = 0.42f * c->foot_l, hy = 0.40f * c->foot_w;
        r->zmp_meas[0] = c->foot_cx + hx * (f[0] + f[1] - f[2] - f[3]) / N;
        r->zmp_meas[1] = hy * (f[0] + f[2] - f[1] - f[3]) / N;
    }
    /* centre of mass relative to the support ankle, using measured joints and IMU tilt */
    xv_v3 p; xv_m3 R;
    xv_leg_fk(c, sup, &s->q[si ? XV_R_HIP_YAW : XV_L_HIP_YAW], &p, &R);
    xv_m3 rr = xv_rx(r->ahrs.roll), rp = xv_ry(r->ahrs.pitch), T = xv_mul(&rp, &rr);
    xv_v3 d = xv_mulv(&T, (xv_v3){c->com_x - p.x, -p.y, c->com_z - (c->hip_z - c->crouch) - p.z});
    if (r->com_valid && sup == r->sup_prev) {
        float k = dt / (dt + 0.03f * sqrtf(c->scale / 0.2f));
        r->comv[0] += k * ((d.x - r->com_prev[0]) / dt - r->comv[0]);
        r->comv[1] += k * ((d.y - r->com_prev[1]) / dt - r->comv[1]);
    }
    r->com_prev[0] = d.x; r->com_prev[1] = d.y; r->sup_prev = sup; r->com_valid = true;
    /* divergent component of motion error versus the plan, in heading axes */
    float cy = cosf(r->gout.yaw), sy = sinf(r->gout.yaw), w = sqrtf(XV_G / c->com_z);
    float rx = r->gout.com[0] - r->gout.foot[si].x, ry = r->gout.com[1] - r->gout.foot[si].y;
    float px = cy*rx + sy*ry, py = -sy*rx + cy*ry, vx = cy*r->gout.vel[0] + sy*r->gout.vel[1], vy = -sy*r->gout.vel[0] + cy*r->gout.vel[1];
    float ex = (d.x - px) + (r->comv[0] - vx) / w, ey = (d.y - py) + (r->comv[1] - vy) / w;
    float k = dt / (dt + 0.02f);
    r->dcm_err[0] += k * (ex - r->dcm_err[0]); r->dcm_err[1] += k * (ey - r->dcm_err[1]);
}

/* ------------------------------------------------------------- whole-body pose */
static void compose_pose(xv_robot_t *r, const xv_sensors_t *s, bool feedback, float dt) {
    const xv_config_t *c = r->c;
    const xv_gait_out_t *g = &r->gout;
    float legs = c->thigh + c->shin;
    float drop = xv_clamp(r->drop + r->hold_drop + r->squat * 0.22f * legs, 0.01f * legs, 0.45f * legs);
    float cy = cosf(g->yaw), sy = sinf(g->yaw);
    float cx = c->com_x + r->com_dx, bx = g->com[0] - cy * cx, by = g->com[1] - sy * cx;
    by += r->sway * 0.22f * c->foot_sep;
    float h = c->hip_z - drop;
    for (int i = 0; i < 2; i++) {
        float dx = g->foot[i].x - bx, dy = g->foot[i].y - by;
        xv_v3 p = {cy*dx + sy*dy, -sy*dx + cy*dy, c->ankle_h + g->foot[i].z - h};
        xv_m3 R = xv_rz(xv_wrap(g->fyaw[i] - g->yaw));
        float q[6];
        xv_leg_ik(c, i ? -1 : 1, p, &R, q);
        memcpy(&r->q_ref[i*6], q, sizeof q);
    }
    if (feedback) {
        /* ankle strategy: press the foot edge toward which the body is falling */
        float lim = 0.20f;
        float up = xv_clamp(c->k_tilt * r->ahrs.pitch + c->k_rate * r->ahrs.gyro.y, -lim, lim);
        float ur = xv_clamp(c->k_tilt * r->ahrs.roll + c->k_rate * r->ahrs.gyro.x, -lim, lim);
        float k = dt / (dt + 0.006f);
        r->bal[0] += k * (up - r->bal[0]); r->bal[1] += k * (ur - r->bal[1]);
        for (int i = 0; i < 2; i++) {
            bool stance = !g->support || ((g->support > 0) == (i == 0));
            float w = stance ? 1.f : 0.f;
            r->q_ref[i*6 + 4] += w * r->bal[0];
            r->q_ref[i*6 + 5] += w * r->bal[1];
            if (!stance) {          /* keep the swing sole level with the ground */
                r->q_ref[i*6 + 4] -= 0.5f * r->ahrs.pitch;
                r->q_ref[i*6 + 5] -= 0.5f * r->ahrs.roll;
            }
        }
    } else r->bal[0] = r->bal[1] = 0;
    (void)s;
}

/* ------------------------------------------------------------- carrying */
/* Shoulder pitch and elbow that put the palm at (x, z) from the shoulder axis. */
static void arm_ik(const xv_config_t *c, float x, float z, float *sp, float *el) {
    float a = c->upper_arm, b = c->forearm + 0.53f * c->hand, d2 = x*x + z*z, ce = xv_clamp((d2 - a*a - b*b) / (2*a*b), 0.07f, 1.f), e = acosf(ce);
    *el = -e; *sp = atan2f(-x, -z) + atan2f(b * sinf(e), a + b * ce);
}
static float wrist_share(xv_hold_phase_t p, float u) { return p == XV_H_REACH ? u : (p == XV_H_BACK ? 1 - u : 1.f); }
static void hold_step(xv_robot_t *r, float dt) {
    xv_hold_t *h = &r->hold; const xv_config_t *c = r->c; const float ts = sqrtf(c->scale), off = 0.35f * c->foot_cx - c->com_x, xh = 0.400f * c->scale - off, xc = 0.385f * c->scale - off, zc = -0.300f * c->scale;
    static const float T[] = {0, 1.6f, 0.7f, 1.4f, 0, 1.6f, 0.7f, 1.6f};
    h->t += dt; float u = h->ph == XV_H_CARRY ? 1.f : xv_smooth(h->t / (T[h->ph] * ts)), x = xh, z = h->z, sp, el, grip = 0, dn = 0, q[8];
    /* inward turn of the forearms that would put the palms half a palm inside the box: the motors press with what is left */
    float reach = c->forearm + 0.53f * c->hand, touch = asinf(xv_clamp((c->sh_y + 0.040f * c->scale - 0.015f * c->scale - h->half_w) / reach, -0.3f, 0.8f)), wide = -0.13f;
    switch (h->ph) {
    case XV_H_REACH: dn = u; break;
    case XV_H_CLAMP: grip = u; dn = 1; break;
    case XV_H_LIFT: grip = 1; x = xv_lerp(xh, xc, u); z = xv_lerp(h->z, zc, u); dn = 1 - u; break;
    case XV_H_CARRY: grip = 1; x = xc; z = zc; break;
    case XV_H_LOWER: grip = 1; x = xv_lerp(xc, xh, u); z = xv_lerp(zc, h->z, u); dn = u; break;
    case XV_H_OPEN: grip = 1 - u; dn = 1; break;
    default: dn = 1 - u; break;
    }
    arm_ik(c, x + (h->ph >= XV_H_LIFT && h->ph <= XV_H_OPEN ? r->com_dx : 0.f), z, &sp, &el);     /* the trunk has moved back by com_dx */
    float yaw = xv_lerp(wide, touch + 0.20f, grip), roll = xv_lerp(0.10f, 0.f, grip);
    float p[8] = {sp, roll, -yaw, el, sp, -roll, yaw, el};
    memcpy(q, p, sizeof q);
    if (h->ph == XV_H_REACH) for (int i = 0; i < 8; i++) q[i] = xv_lerp(h->from[i], p[i], i % 4 == 1 || i % 4 == 2 ? xv_smooth(2.5f * u) : u);
    if (h->ph == XV_H_BACK) for (int i = 0; i < 8; i++) q[i] = xv_lerp(p[i], r->q_ref[12+i], i % 4 == 1 || i % 4 == 2 ? xv_smooth(2.5f * u - 1.5f) : u);
    memcpy(&r->q_ref[12], q, sizeof q); r->q_ref[XV_L_WRIST] = (touch - 0.10f * grip) * wrist_share(h->ph, u); r->q_ref[XV_R_WRIST] = -r->q_ref[XV_L_WRIST];      /* palms parallel */
    float k = dt / (dt + 0.15f * ts); r->hold_drop += k * (dn * h->drop - r->hold_drop);
    /* the feet weigh the load; the trunk moves back so that robot and box together stay over the feet */
    float m = xv_clamp((r->load[0] + r->load[1]) / XV_G - c->mass, 0.f, 0.4f * c->mass); bool on = h->ph >= XV_H_LIFT && h->ph <= XV_H_LOWER;
    k = dt / (dt + 0.35f * ts); h->load += k * ((on ? m : 0.f) - h->load);
    r->com_dx = h->load * (x - c->com_x) / (c->mass + h->load);
    if (h->ph != XV_H_CARRY && h->t > T[h->ph] * ts) { h->ph = h->ph == XV_H_BACK ? XV_H_NONE : (xv_hold_phase_t)(h->ph + 1); h->t = 0; if (h->ph == XV_H_NONE) r->com_dx = r->hold_drop = 0; }
}

static void upper_body(xv_robot_t *r, float dt);
/* -------------------------------------------------------- getting up from the floor */
static void key_pose(const float *k, float *q) {
    memset(q, 0, sizeof(float) * XV_NJ);
    for (int s = 0; s < 2; s++) {
        const float *v = k + 1 + 7*s; float m = s ? -1.f : 1.f; int l = 6*s, a = 12 + 4*s;
        q[l+1] = m * v[0]; q[l+2] = v[1]; q[l+3] = v[2]; q[l+4] = v[3]; q[a] = v[4]; q[a+1] = m * v[5]; q[a+3] = v[6];
    }
}
static void getup(xv_robot_t *r, const xv_sensors_t *s, float dt) {
    const xv_config_t *c = r->c; const float ts = sqrtf(c->scale); float q[XV_NJ];
    r->load[0] = s->force[0] + s->force[1] + s->force[2] + s->force[3]; r->load[1] = s->force[4] + s->force[5] + s->force[6] + s->force[7];
    if (r->t_state <= dt * 1.5f && (r->key < XV_GK || r->rolling)) memcpy(r->q_from, s->q, sizeof r->q_from);
    int n = r->rolling ? XV_RK + 4 : XV_GK; static const float LIE[4][XV_GP] = {{0.22f, 0,0,0.1f,0, -1.8f,1.05f,-0.3f, 0,0,0.1f,0, -1.8f,1.05f,-0.3f}, {0.36f, 0,0,0.1f,0, 0,1.05f,0, 0,0,0.1f,0, 0,1.05f,0}, {0.24f, 0,0,0,0, 0,0.1f,0, 0,0,0,0, 0,0.1f,0}, {0.05f, 0,0,0,0, 0,0.1f,0, 0,0,0,0, 0,0.1f,0}};      /* after the roll: straighten and lie still */
    if (r->key < n) {
        const float *k = !r->rolling ? c->getup[r->key] : (r->key < XV_RK ? c->roll[r->key] : LIE[r->key - XV_RK]); key_pose(k, q); float u = r->t_state / (k[0] * ts);
        for (int i = 0; i < XV_NJ; i++) r->q_ref[i] = xv_lerp(r->q_from[i], q[i], xv_smooth(u));
        if (u >= 1.f) { memcpy(r->q_from, q, sizeof q); r->key++; r->t_state = 2*dt; }
        r->bal[0] = r->bal[1] = 0; return;
    }
    if (r->rolling) {                                   /* on its front now? then push up */
        if (r->ahrs.acc_lp.x > -5.f) { if (r->tries < 4) start_getup(r); else { r->faults |= XV_F_FALL; go(r, XV_FALLEN); } return; }
        r->rolling = false; r->key = 0; r->t_state = 2*dt; return;
    }
    const float T = r->dyn.skill == XV_S_BACKFLIP && r->tries == 0 ? c->dyn[XV_S_BACKFLIP][XV_J_T_RISE] : c->t_getup;
    float u = xv_smooth(r->t_state / (T * ts)), k = dt / (dt + 0.006f), lim = 0.35f;
    if (fabsf(r->ahrs.pitch) > 0.9f || fabsf(r->ahrs.roll) > 0.6f) { r->faults |= XV_F_FALL; r->falls++; go(r, XV_FALLING); return; }
    xv_gait_reset(&r->gait, c); xv_gait_command(&r->gait, 0, 0, 0); xv_gait_step(&r->gait, dt, &r->gout); r->drop = c->crouch; float b0 = r->bal[0], b1 = r->bal[1];
    upper_body(r, dt); compose_pose(r, s, false, dt);
    for (int i = 0; i < XV_NJ; i++) r->q_ref[i] = xv_lerp(r->q_from[i], r->q_ref[i], u);
    float up = xv_clamp(c->k_tilt * r->ahrs.pitch * u + c->k_rate * r->ahrs.gyro.y, -lim, lim), ur = xv_clamp(c->k_tilt * r->ahrs.roll + c->k_rate * r->ahrs.gyro.x, -lim, lim);
    r->bal[0] = b0 + k * (up - b0); r->bal[1] = b1 + k * (ur - b1);
    for (int i = 0; i < 2; i++) { r->q_ref[i*6+4] += r->bal[0]; r->q_ref[i*6+5] += r->bal[1]; }
    if (r->t_state > T * ts + 0.3f) { for (int i = 0; i < 3; i++) r->cmd[i] = r->cmd_f[i] = 0; r->com_valid = false; r->dcm_err[0] = r->dcm_err[1] = 0; r->yaw_ref = r->ahrs.yaw; go(r, XV_STAND); }
}

static void upper_body(xv_robot_t *r, float dt) {
    xv_gesture_pose_t p;
    bool playing = false;
    if (r->state == XV_GESTURE) { r->t_gesture += dt; playing = xv_gesture_sample(r->gesture, r->t_gesture, &p); if (!playing) { r->gesture = -1; go(r, XV_STAND); } }
    else xv_gesture_rest(&p);
    memcpy(&r->q_ref[12], p.upper, sizeof p.upper);
    r->squat = p.squat; r->sway = p.sway;
    if (r->state != XV_GESTURE) { r->q_ref[XV_HEAD_YAW] = r->head[0]; r->q_ref[XV_HEAD_PITCH] = r->head[1]; }
    if (r->hold.ph) hold_step(r, dt);
    /* arms counter-swing the legs */
    float tgt = r->state == XV_WALK && !r->hold.ph ? xv_clamp(r->cmd_f[0] * r->c->step_time / r->c->max_dx, -1.f, 1.f) * 0.35f : 0.f;
    r->arm_amp += (tgt - r->arm_amp) * dt / (dt + 0.3f);
    float ph = r->gout.support * -cosf(XV_PI * r->gout.phase);
    r->q_ref[XV_L_SHOULDER_PITCH] += r->arm_amp * ph; r->q_ref[XV_R_SHOULDER_PITCH] -= r->arm_amp * ph;
}

void xv_robot_step(xv_robot_t *r, const xv_sensors_t *s, xv_outputs_t *o, float dt) {
    const xv_config_t *c = r->c;
    r->t += dt; r->t_state += dt; r->t_cmd += dt;
    if (s->imu_ok && r->state > XV_CALIB)
        xv_ahrs_update(&r->ahrs, (xv_v3){s->acc[0], s->acc[1], s->acc[2]}, (xv_v3){s->gyro[0], s->gyro[1], s->gyro[2]}, dt);
    safety(r, s, dt);
    if (r->state == XV_WALK) for (int i = 0; i < XV_NJ; i++) {
        float v = s->qd[i];
        if (fabsf(v) > 0.03f * c->qd_max[i]) r->drag[i] += dt / 8.f * (copysignf(1.f, v) * s->torque[i] / c->tau_stall[i] - r->drag[i]);
    }
    float lim = 1.f; bool power = true;        /* power = actuator rails, lim = torque */
    const bool joints_up = (s->joints_ok & ((1u << XV_NJ) - 1)) == (1u << XV_NJ) - 1;
    switch (r->state) {
    case XV_BOOT: power = false; if (r->t_state > 0.05f) go(r, XV_CALIB); break;
    case XV_CALIB: lim = 0;
        if (s->imu_ok && joints_up && r->t_power > 0.3f && xv_ahrs_calibrate(&r->ahrs, (xv_v3){s->acc[0], s->acc[1], s->acc[2]}, (xv_v3){s->gyro[0], s->gyro[1], s->gyro[2]}, (int)(0.5f / dt))) go(r, XV_READY);
        break;
    case XV_READY: lim = 0; memcpy(r->q_from, s->q, sizeof r->q_from); memcpy(r->q_ref, s->q, sizeof r->q_ref);
        r->drop = c->crouch; r->com_valid = false; xv_gait_reset(&r->gait, c); break;
    case XV_RISING: {
        if (r->t_state <= dt * 1.5f) { memcpy(r->q_from, s->q, sizeof r->q_from); xv_gait_reset(&r->gait, c); xv_gait_command(&r->gait, 0, 0, 0); r->drop = c->crouch; r->com_valid = false; }
        xv_gait_step(&r->gait, dt, &r->gout);
        upper_body(r, dt); compose_pose(r, s, false, dt);
        float k = xv_smooth(r->t_state / T_RISE);
        for (int i = 0; i < XV_NJ; i++) r->q_ref[i] = xv_lerp(r->q_from[i], r->q_ref[i], k);
        if (r->t_state >= T_RISE) go(r, XV_STAND);
        break; }
    case XV_STAND: case XV_WALK: case XV_GESTURE: {
        if (r->t_state > 5.f) r->tries = 0;
        bool moving = fabsf(r->cmd[0]) + fabsf(r->cmd[1]) + fabsf(r->cmd[2]) > 1e-6f;
        if (moving && r->t_cmd > CMD_TIMEOUT) { r->cmd[0] = r->cmd[1] = r->cmd[2] = 0; r->faults |= XV_F_CMD_TIMEOUT; moving = false; }
        if (r->faults & XV_F_BATT_LOW) { r->cmd[0] = r->cmd[1] = r->cmd[2] = 0; moving = false; }
        float ka = dt / (dt + 0.8f * c->step_time);
        for (int i = 0; i < 3; i++) r->cmd_f[i] += ka * (r->cmd[i] - r->cmd_f[i]);
        if (moving && r->state == XV_STAND) { r->yaw_ref = r->ahrs.yaw; go(r, XV_WALK); }
        if (r->state == XV_WALK && moving) {
            /* heading hold: the integrated turn command is the wanted heading, the IMU says where we really point */
            r->yaw_ref = xv_wrap(r->yaw_ref + r->cmd_f[2] * dt);
            float e = xv_wrap(r->yaw_ref - r->ahrs.yaw), lim_w = 0.35f * c->max_dyaw / (2 * c->step_time);
            xv_gait_command(&r->gait, r->cmd_f[0], r->cmd_f[1], r->cmd_f[2] + xv_clamp(0.6f * e / (2 * c->step_time), -lim_w, lim_w));
        }
        else xv_gait_command(&r->gait, 0, 0, 0);
        if (r->state == XV_WALK && !moving && !xv_gait_active(&r->gait)) { r->cmd_f[0] = r->cmd_f[1] = r->cmd_f[2] = 0; go(r, XV_STAND); }
        estimate(r, s, dt);
        /* capture step: shift the landing point toward a persistent balance error */
        if (r->gout.support && c->k_step > 0 && r->gout.phase > 0.35f && r->gout.phase < 0.80f) {
            float ex = r->dcm_err[0], ey = r->dcm_err[1], dz = 0.12f * c->foot_w;
            ex = fabsf(ex) < dz ? 0 : ex - copysignf(dz, ex); ey = fabsf(ey) < dz ? 0 : ey - copysignf(dz, ey);
            float ax = xv_clamp(c->k_step * ex, -0.6f * c->max_dx, 0.6f * c->max_dx), ay = xv_clamp(c->k_step * ey, -c->max_dy, c->max_dy);
            if (ay * r->gout.support > 0) ay = xv_clamp(ay, -0.15f * c->foot_sep, 0.15f * c->foot_sep);   /* never cross the legs */
            float cy = cosf(r->gout.yaw), sy = sinf(r->gout.yaw), k = dt / (dt + 0.02f);
            xv_gait_adjust(&r->gait, xv_lerp(r->gait.adj[0], cy*ax - sy*ay, k), xv_lerp(r->gait.adj[1], sy*ax + cy*ay, k));
        }
        float x0 = r->gait.com[0], y0 = r->gait.com[1];
        xv_gait_step(&r->gait, dt, &r->gout);
        r->distance += sqrtf((r->gait.com[0]-x0)*(r->gait.com[0]-x0) + (r->gait.com[1]-y0)*(r->gait.com[1]-y0));
        upper_body(r, dt); compose_pose(r, s, true, dt);
        break; }
    case XV_JUMP: case XV_RUN:
        if (r->state == XV_RUN && r->t_cmd > CMD_TIMEOUT && r->cmd[0] > 0) { r->cmd[0] = r->cmd[2] = 0; r->faults |= XV_F_CMD_TIMEOUT; }
        r->load[0] = s->force[0] + s->force[1] + s->force[2] + s->force[3]; r->load[1] = s->force[4] + s->force[5] + s->force[6] + s->force[7];
        if (!xv_dyn_step(r, s, dt)) {
            if (r->dyn.skill == XV_S_BACKFLIP) { memcpy(r->q_from, r->q_ref, sizeof r->q_from); r->key = XV_GK; r->rolling = false; go(r, XV_GETUP); r->t_state = 0; break; }     /* same last movement as getting up */
            for (int i = 0; i < 3; i++) r->cmd[i] = r->cmd_f[i] = 0;
            xv_gait_reset(&r->gait, c); xv_gait_command(&r->gait, 0, 0, 0); r->com_valid = false; r->dcm_err[0] = r->dcm_err[1] = 0; r->yaw_ref = r->ahrs.yaw; go(r, XV_STAND);
        }
        break;
    case XV_GETUP: lim = 0.90f; getup(r, s, dt); break;           /* pushing against the floor is not a jam */
    case XV_LOWERING:
        r->drop = xv_lerp(c->crouch, 0.40f * (c->thigh + c->shin), xv_smooth(r->t_state / 2.f));
        xv_gait_step(&r->gait, dt, &r->gout); upper_body(r, dt); compose_pose(r, s, true, dt);
        if (r->t_state > 2.5f) go(r, XV_READY);
        break;
    case XV_FALLING: {
        /* tuck the limbs with low torque so that gears and housings see less shock */
        static const float TUCK[XV_NJ] = {0,0,-0.8f,1.5f,-0.7f,0, 0,0,-0.8f,1.5f,-0.7f,0, -0.5f,0.25f,0,-1.5f, -0.5f,-0.25f,0,-1.5f, 0,0.3f, 0,0};
        float k = dt / (dt + 0.06f);
        for (int i = 0; i < XV_NJ; i++) r->q_ref[i] += k * (TUCK[i] - r->q_ref[i]);
        lim = 0.30f;
        /* down as soon as the body lies still */
        r->t_still = fabsf(r->ahrs.gyro.x) + fabsf(r->ahrs.gyro.y) + fabsf(r->ahrs.gyro.z) < 0.8f && lying(r) ? r->t_still + dt : 0;
        if (r->t_state > 2.0f || (r->t_state > 0.3f && r->t_still > 0.08f)) go(r, XV_FALLEN);
        break; }
    case XV_FALLEN: lim = 0;
        /* back on its feet by itself, unless switched off, hurt, or not getting anywhere after three tries */
        if (!r->no_auto_up && r->t_state > 0.05f && r->tries < 3 && c_getup(r) > 0 && lying(r) && !(r->faults & (XV_F_FATAL | XV_F_ESTOP | XV_F_BATT_LOW))) start_getup(r);
        break;
    case XV_FAULT: case XV_ESTOP: power = false; break;
    }
    if (r->state == XV_JUMP && r->dyn.skill != XV_S_BACKFLIP && r->dyn.ph == XV_D_LAND) lim = r->dyn.soft;
    if (r->state == XV_RUN) lim = r->dyn.skill == XV_S_RUN && r->dyn.ph != XV_D_CROUCH ? r->dyn.soft : 1.f;          /* give way on touchdown instead of bouncing */
    r->t_power = power ? r->t_power + dt : 0.f;
    o->actuator_power = power; o->state = r->state; o->faults = r->faults;
    for (int i = 0; i < XV_NJ; i++) {
        r->q_ref[i] = xv_clamp(r->q_ref[i], c->q_min[i], c->q_max[i]);
        o->q_ref[i] = r->q_ref[i];
        /* thermal derating between the warning and trip temperatures */
        float th = xv_clamp(1.f - 0.5f * (s->temp[i] - c->t_warn) / (c->t_trip - c->t_warn), 0.5f, 1.f);
        if (r->state == XV_GETUP) {      /* the motion was found on the Human: smaller sizes are stronger for their weight and must not overdo it */
            static const float USE[12] = {0.14f, 0.35f, 0.355f, 0.355f, 0.355f, 0.18f, 0.165f, 0.165f, 0.083f, 0.125f, 0.05f, 0.05f};
            float w = USE[i < 12 ? i % 6 : (i < 20 ? 6 + (i - 12) % 4 : 10)] * c->mass * XV_G * c->scale / c->tau_stall[i]; if (c->scale < 0.99f) th *= fminf(1.f, w * c->up_strength);
        }
        float hold = !r->hold.ph || i < 12 || i == XV_HEAD_YAW || i == XV_HEAD_PITCH ? 1.f : i > 19 ? 0.55f : (i % 4 == 1 || i % 4 == 2 ? 0.45f : 0.85f);      /* measured grip force instead of full strength */
        o->torque_limit[i] = power ? lim * th * hold : 0.f;
    }
}
