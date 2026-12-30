/* Walking pattern generator: footstep queue + ZMP preview control of the inverted pendulum (cart-table model). */
#ifndef XV_GAIT_H
#define XV_GAIT_H
#include "xv_config.h"
#include "xv_math.h"
#define XV_QN 8
typedef struct { float x, y, yaw; } xv_pose2;
typedef struct {
    int8_t support;          /* +1 left, -1 right, 0 both feet */
    xv_pose2 foot[2];        /* [0]=left [1]=right, at the END of this entry */
    float zx, zy;            /* ZMP target while this entry is active */
} xv_step_t;
typedef struct {
    const xv_config_t *c;
    xv_step_t q[XV_QN];      /* q[0] active */
    xv_pose2 from[2];        /* foot poses at the START of the active entry */
    float pz[2];             /* ZMP target of the previous entry */
    float t;                 /* time in the active entry */
    float tick;              /* time since the last preview tick */
    float com[2], vel[2], acc[2], jerk[2], esum[2], zmp[2];
    float cmd[3];            /* requested m/s, m/s, rad/s */
    float yaw0, yaw;         /* trunk heading at entry start / now */
    bool  walking, want;
    uint32_t steps;
    float adj[2];            /* capture-point landing adjustment [m], gait frame */
} xv_gait_t;
typedef struct {
    float com[2], vel[2], yaw;
    xv_v3 foot[2]; float fyaw[2];   /* ankle targets in the gait frame, z = lift */
    int8_t support; float phase;    /* 0..1 inside the entry */
    float zmp[2];
} xv_gait_out_t;
void xv_gait_reset(xv_gait_t *g, const xv_config_t *c);
void xv_gait_command(xv_gait_t *g, float vx, float vy, float wz);
void xv_gait_adjust(xv_gait_t *g, float dx, float dy); /* move the landing point of the current swing foot */
bool xv_gait_active(const xv_gait_t *g);
void xv_gait_step(xv_gait_t *g, float dt, xv_gait_out_t *o);
#endif
