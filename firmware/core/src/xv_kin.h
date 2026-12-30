/* Leg kinematics: hip yaw-roll-pitch, knee pitch, ankle pitch-roll. side = +1 left, -1 right. */
#ifndef XV_KIN_H
#define XV_KIN_H
#include "xv_config.h"
#include "xv_math.h"
/* Ankle position and foot rotation in the trunk frame for six joint angles. */
void xv_leg_fk(const xv_config_t *c, int side, const float q[6], xv_v3 *p, xv_m3 *R);
/* Analytic inverse. Returns false (with the nearest reachable solution) if the target is out of reach. */
bool xv_leg_ik(const xv_config_t *c, int side, xv_v3 p, const xv_m3 *R, float q[6]);
#endif
