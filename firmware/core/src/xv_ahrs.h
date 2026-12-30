/* Madgwick IMU attitude filter with gyro-bias calibration and accelerometer gating. */
#ifndef XV_AHRS_H
#define XV_AHRS_H
#include "xv_math.h"
typedef struct {
    float q[4];          /* w x y z, body to world */
    float beta;          /* accelerometer trust [rad/s] */
    xv_v3 bias, gyro;    /* rad/s; gyro is bias-corrected and low-passed */
    xv_v3 acc_lp;
    float roll, pitch, yaw;
    int   n_cal; xv_v3 sum;
} xv_ahrs_t;
void xv_ahrs_init(xv_ahrs_t *f, float beta);
/* Returns true when `n` still samples have been averaged into the bias; restarts itself if the robot moves. */
bool xv_ahrs_calibrate(xv_ahrs_t *f, xv_v3 acc, xv_v3 gyro, int n);
void xv_ahrs_align(xv_ahrs_t *f, xv_v3 acc);
void xv_ahrs_update(xv_ahrs_t *f, xv_v3 acc, xv_v3 gyro, float dt);
#endif
