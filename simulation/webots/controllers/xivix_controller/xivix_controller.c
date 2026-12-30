/* Webots platform layer: the third implementation of xv_hal.h, running the unmodified firmware core.
 * Script: stand up, greet, walk, stop. Prints one RESULT line, and quits if XIVIX_AUTOQUIT is set. */
#include <webots/robot.h>
#include <webots/accelerometer.h>
#include <webots/gyro.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/supervisor.h>
#include <webots/touch_sensor.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "xv_app.h"
static const char *J[XV_NJ] = {"l_hip_yaw","l_hip_roll","l_hip_pitch","l_knee","l_ankle_pitch","l_ankle_roll","r_hip_yaw","r_hip_roll","r_hip_pitch","r_knee","r_ankle_pitch","r_ankle_roll",
    "l_shoulder_pitch","l_shoulder_roll","l_shoulder_yaw","l_elbow","r_shoulder_pitch","r_shoulder_roll","r_shoulder_yaw","r_elbow","head_yaw","head_pitch","l_wrist","r_wrist"};
static WbDeviceTag motor[XV_NJ], enc[XV_NJ], foot[8], acc, gyr;
static float q[XV_NJ], qd[XV_NJ], tau[XV_NJ], q_ref[XV_NJ], lim[XV_NJ]; static int power; static xv_app_t app; static const xv_config_t *C;

uint32_t xv_hal_millis(void) { return (uint32_t)(wb_robot_get_time() * 1000); }
int xv_hal_link_read(uint8_t *b, int n) { (void)b; (void)n; return 0; }
void xv_hal_link_write(const uint8_t *b, int n) { (void)b; (void)n; }
void xv_hal_read(xv_sensors_t *s) {
    const double *a = wb_accelerometer_get_values(acc), *g = wb_gyro_get_values(gyr);
    bool held = app.robot.state < XV_STAND;           /* on the stand: perfectly still */
    for (int i = 0; i < 3; i++) { s->acc[i] = held ? (i == 2 ? XV_G : 0) : (float)a[i]; s->gyro[i] = held ? 0 : (float)g[i]; }
    memcpy(s->q, q, sizeof q); memcpy(s->qd, qd, sizeof qd); memcpy(s->torque, tau, sizeof tau);
    for (int i = 0; i < XV_NJ; i++) s->temp[i] = 30;
    for (int i = 0; i < 8; i++) s->force[i] = (float)fmax(0, wb_touch_sensor_get_value(foot[i]));
    s->vbat = 3.9f * (float)C->cells; s->ibat = 1; s->tof_mm = 2000; s->joints_ok = (1u << XV_NJ) - 1; s->imu_ok = 1; s->estop = 0;
}
void xv_hal_write(const xv_outputs_t *o) { memcpy(q_ref, o->q_ref, sizeof q_ref); memcpy(lim, o->torque_limit, sizeof lim); power = o->actuator_power;
    /* until it is told to stand, the straight-legged robot is held by its own joints instead of an assembly stand */
    if (app.robot.state < XV_RISING) { memset(q_ref, 0, sizeof q_ref); for (int i = 0; i < XV_NJ; i++) lim[i] = 1; power = 1; } }

/* Webots drives each joint with an implicit velocity servo (P gain in the world file); torque and speed are capped like the real motor. */
static void actuators(float dt) {
    for (int i = 0; i < XV_NJ; i++) {
        float n = (float)wb_position_sensor_get_value(enc[i]); if (isnan(n)) n = 0;
        qd[i] += 0.3f * ((n - q[i]) / dt - qd[i]); q[i] = n; tau[i] = (float)wb_motor_get_torque_feedback(motor[i]); if (isnan(tau[i])) tau[i] = 0;
        float room = xv_clamp(1.f - fabsf(qd[i]) / C->qd_max[i], 0.1f, 1.f);
        wb_motor_set_available_torque(motor[i], power ? 0.999f * C->tau_stall[i] * lim[i] * room : 0.0);
        wb_motor_set_position(motor[i], xv_clamp(q_ref[i], C->q_min[i] + 1e-3f, C->q_max[i] - 1e-3f));
    }
}
int main(int argc, char **argv) {
    wb_robot_init(); const int step = (int)wb_robot_get_basic_time_step(); const float dt = (float)step * 1e-3f;
    const char *size = argc > 1 ? argv[1] : "mini"; C = !strcmp(size, "human") ? &xv_config_human : !strcmp(size, "junior") ? &xv_config_junior : &xv_config_mini;
    acc = wb_robot_get_device("accelerometer"); gyr = wb_robot_get_device("gyro"); wb_accelerometer_enable(acc, step); wb_gyro_enable(gyr, step);
    for (int i = 0; i < XV_NJ; i++) { char n[40]; snprintf(n, sizeof n, "%s_sensor", J[i]); motor[i] = wb_robot_get_device(J[i]); enc[i] = wb_robot_get_device(n); wb_position_sensor_enable(enc[i], step); wb_motor_enable_torque_feedback(motor[i], step); }
    for (int i = 0; i < 8; i++) { char n[8]; snprintf(n, sizeof n, "%c_f%d", i < 4 ? 'l' : 'r', i % 4); foot[i] = wb_robot_get_device(n); wb_touch_sensor_enable(foot[i], step); }
    WbNodeRef self = wb_supervisor_node_get_self(); 
    double low = 9, tilt = 0;
    xv_app_init(&app, C); const float T = C->step_time, v = 0.12f * C->scale / T; int n = 0, stage = 0; double t0 = 0;
    while (wb_robot_step(step) != -1) {
        double t = wb_robot_get_time(); actuators(dt);
        if (++n * step >= 2) { n = 0; xv_app_control(&app, 0.002f); }
        if (stage == 0 && app.robot.state == XV_READY) { xv_robot_command(&app.robot, XV_CMD_STAND, 0, 0, 0); stage = 1; }
        if (stage == 1 && app.robot.state == XV_STAND && app.robot.t_state > 2) { xv_robot_command(&app.robot, XV_CMD_GESTURE, XV_G_AYUBOWAN, 0, 0); stage = 2; }
        if (stage == 2 && app.robot.state == XV_STAND && app.robot.t_state > 1) { stage = 3; t0 = t; }
        if (stage == 3 && ((int)(t * 1000) % 200) == 0) xv_robot_command(&app.robot, XV_CMD_WALK, v, 0, 0);
        const double *p = wb_supervisor_node_get_position(self), *R = wb_supervisor_node_get_orientation(self);
        if (stage >= 2) { if (p[2] < low) low = p[2]; double c = acos(fmin(1, R[8])); if (c > tilt) tilt = c; }
        double run = 30.0 * T / 0.358;
        if (stage == 3 && t - t0 > run) { xv_robot_command(&app.robot, XV_CMD_STOP, 0, 0, 0); stage = 4; t0 = t; }
        if ((stage == 4 && t - t0 > 3) || app.robot.state >= XV_FALLING || t > 200) {
            int ok = stage == 4 && app.robot.state == XV_STAND && p[0] > 0.6 * v * run;
            printf("RESULT size=%s ok=%d state=%s faults=%x walked=%.3f side=%.3f max_tilt_deg=%.1f t=%.1f\n", size, ok, xv_state_name(app.robot.state), (unsigned)app.robot.faults, p[0], p[1], tilt * 57.3, t); fflush(stdout);
            if (getenv("XIVIX_AUTOQUIT")) { FILE *f = fopen(getenv("XIVIX_AUTOQUIT"), "a"); if (f) { fprintf(f, "%s ok=%d state=%s walked=%.3f side=%.3f max_tilt_deg=%.1f\n", size, ok, xv_state_name(app.robot.state), p[0], p[1], tilt * 57.3); fclose(f); } wb_supervisor_simulation_quit(ok ? 0 : 1); }
            stage = 5;
        }
    }
    wb_robot_cleanup(); return 0;
}
