/* XIVIX control core: state machine, balance, walking, gestures and safety.
 * Pure C, no hardware access. The same object runs on the STM32, in MuJoCo and in Webots. */
#ifndef XV_ROBOT_H
#define XV_ROBOT_H
#include "xv_config.h"
#include "xv_math.h"
#include "xv_ahrs.h"
#include "xv_gait.h"
#include "xv_gesture.h"

typedef enum { XV_BOOT, XV_CALIB, XV_READY, XV_RISING, XV_STAND, XV_WALK, XV_GESTURE, XV_LOWERING, XV_FALLING, XV_FALLEN, XV_FAULT, XV_ESTOP } xv_state_t;
enum { XV_F_OVERCURRENT = 1u<<0, XV_F_OVERTEMP = 1u<<1, XV_F_BATT_LOW = 1u<<2, XV_F_BATT_CUT = 1u<<3, XV_F_IMU = 1u<<4,
       XV_F_JOINT_LOST = 1u<<5, XV_F_FALL = 1u<<6, XV_F_ESTOP = 1u<<7, XV_F_CMD_TIMEOUT = 1u<<8, XV_F_TEMP_WARN = 1u<<9 };
#define XV_F_FATAL (XV_F_OVERCURRENT | XV_F_OVERTEMP | XV_F_BATT_CUT | XV_F_IMU | XV_F_JOINT_LOST)

typedef struct {
    float acc[3], gyro[3];              /* m/s2, rad/s in trunk axes (x fwd, y left, z up) */
    float q[XV_NJ], qd[XV_NJ];          /* rad, rad/s */
    float torque[XV_NJ];                /* N*m estimate from motor current */
    float temp[XV_NJ];                  /* deg C */
    float force[8];                     /* N: left FL FR RL RR, right FL FR RL RR */
    float vbat, ibat;
    float tof_mm;
    uint32_t joints_ok;                 /* bit per joint that answered in the last cycle */
    int32_t imu_ok, estop;
} xv_sensors_t;

typedef struct {
    float q_ref[XV_NJ];
    float torque_limit[XV_NJ];          /* 0..1 of stall */
    int32_t actuator_power;             /* 0 removes actuator power */
    int32_t state; uint32_t faults;
} xv_outputs_t;

typedef enum { XV_CMD_NONE, XV_CMD_STAND, XV_CMD_REST, XV_CMD_WALK, XV_CMD_STOP, XV_CMD_GESTURE, XV_CMD_HEAD, XV_CMD_CLEAR, XV_CMD_ESTOP } xv_cmd_t;

typedef struct {
    const xv_config_t *c;
    xv_state_t state; float t_state, t;
    uint32_t faults;
    xv_ahrs_t ahrs;
    xv_gait_t gait; xv_gait_out_t gout;
    float q_ref[XV_NJ], q_from[XV_NJ];
    float drop, squat, sway;            /* hip drop [m], gesture squat and sway */
    int gesture; float t_gesture;
    float head[2], arm_amp;
    float cmd[3], cmd_f[3], t_cmd;
    float dcm_err[2], com_prev[2], comv[2]; bool com_valid; int8_t sup_prev;
    float zmp_meas[2]; float load[2];   /* measured CoP in each support frame, force per foot */
    float oc_time[XV_NJ]; float ibat_f, vbat_f; float t_imu_bad; uint16_t lost[XV_NJ];
    float bal[2];
    float drag[XV_NJ];                  /* torque that opposes motion, fraction of stall: grows as a joint wears */
    float yaw_ref;                      /* wanted heading while walking */
    float t_power;                      /* s since the actuator rails came on */
    uint32_t falls; float distance;
} xv_robot_t;

void xv_robot_init(xv_robot_t *r, const xv_config_t *c);
/* a,b,c: WALK = vx [m/s], vy [m/s], wz [rad/s]; GESTURE = id; HEAD = yaw, pitch [rad]. Returns false if refused. */
bool xv_robot_command(xv_robot_t *r, xv_cmd_t cmd, float a, float b, float c);
void xv_robot_step(xv_robot_t *r, const xv_sensors_t *s, xv_outputs_t *o, float dt);
const char *xv_state_name(int s);
unsigned xv_robot_sizeof(void);
void xv_robot_get_drag(const xv_robot_t *r, float *out);
#endif
