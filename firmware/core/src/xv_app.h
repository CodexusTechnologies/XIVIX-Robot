/* Platform-independent application: control cycle, command handling and telemetry framing. */
#ifndef XV_APP_H
#define XV_APP_H
#include "xv_hal.h"
#include "xv_wire.h"
#define XV_FW_VERSION "1.0.0"
typedef struct { xv_robot_t robot; xv_sensors_t s; xv_outputs_t o; xv_link_rx_t rx; uint8_t seq; uint32_t t_tel, t_rx; uint16_t tel_ms; bool linked; } xv_app_t;
void xv_app_init(xv_app_t *a, const xv_config_t *c);
void xv_app_control(xv_app_t *a, float dt);     /* 500 Hz */
void xv_app_link(xv_app_t *a);                  /* 100 Hz: parse commands, send telemetry */
void xv_app_telemetry(const xv_app_t *a, xv_telemetry_t *t);
#endif
