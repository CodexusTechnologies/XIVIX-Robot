/* Keyframed gesture library. Upper body plus a squat depth, so gestures are balance-safe on both feet. */
#ifndef XV_GESTURE_H
#define XV_GESTURE_H
#include "xv_config.h"
#include "xv_math.h"
typedef enum { XV_G_WAVE, XV_G_AYUBOWAN, XV_G_NOD, XV_G_SHAKE, XV_G_POINT, XV_G_CELEBRATE, XV_G_SQUAT, XV_G_DANCE, XV_G_COUNT } xv_gesture_id_t;
#define XV_UPPER 10     /* joints 12..21 */
typedef struct { float upper[XV_UPPER]; float squat; float sway; } xv_gesture_pose_t; /* rad, 0..1, -1..1 */
const char *xv_gesture_name(int id);
int   xv_gesture_find(const char *name);      /* -1 if unknown */
float xv_gesture_duration(int id);
bool  xv_gesture_sample(int id, float t, xv_gesture_pose_t *out); /* false when finished */
void  xv_gesture_rest(xv_gesture_pose_t *out);
#endif
