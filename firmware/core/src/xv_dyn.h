/* Dynamic skills with both feet off the ground: jumps, turning jumps and running.
 * Parameters live in the config per size. They are found by optimisation in simulation (python -m xivix.athletics). */
#ifndef XV_DYN_H
#define XV_DYN_H
#include "xv_config.h"
#include "xv_math.h"
struct xv_robot; struct xv_sensors;
enum { XV_J_CROUCH, XV_J_T_CROUCH, XV_J_T_PUSH, XV_J_EXTEND, XV_J_X_CROUCH, XV_J_X_PUSH, XV_J_LEAN_CROUCH, XV_J_LEAN_PUSH, XV_J_TOE,
       XV_J_ARM_BACK, XV_J_ARM_UP, XV_J_ARM_LEAD, XV_J_TUCK, XV_J_X_LAND, XV_J_ABSORB, XV_J_T_ABSORB, XV_J_K_TILT, XV_J_K_RATE, XV_J_T_RISE,
       XV_J_WINDUP, XV_J_TWIST, XV_J_SEP, XV_J_ELBOW, XV_J_LEAN_LAND, XV_J_SPREAD, XV_J_T_TWIST };
enum { XV_R_T_STANCE, XV_R_T_FLIGHT, XV_R_DROP, XV_R_DIP, XV_R_PUSH, XV_R_CLEAR, XV_R_KV, XV_R_KVY, XV_R_KP_PITCH, XV_R_KD_PITCH, XV_R_KP_ROLL, XV_R_KD_ROLL,
       XV_R_LEAN, XV_R_SEP, XV_R_X, XV_R_TOE, XV_R_ARM, XV_R_SWEEP, XV_R_LEAN0, XV_R_YSWEEP, XV_R_KYAW, XV_R_SOFT };
typedef enum { XV_D_NONE, XV_D_CROUCH, XV_D_PUSH, XV_D_FLIGHT, XV_D_LAND, XV_D_RISE } xv_dyn_phase_t;
typedef struct {
    int skill; xv_dyn_phase_t ph; float t, air, t_air, peak_air;    /* phase clock, time since the feet left, last flight time */
    float soft, drop0, x0, lean0, psi, psi0, arm0;
    int sup; bool airborne; float pf[2][3], from[3], fyaw[2], vel[2], prev[3]; bool prev_ok; float t_step, yaw_ref; int steps; bool stopping;
    float rot;                            /* backflip: body turned so far [rad] */
    bool blend; float p0[2][3], yaw0[2];  /* last running pose, for a smooth stop */
    float v0[2], x_prev, h_prev, h0, t_fly, alt; int8_t hs;    /* take-off speed forward and up, height of the feet above the floor in flight */
} xv_dyn_t;
#endif
