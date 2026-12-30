/* Hardware abstraction layer. Each platform (STM32 board, Webots, host tests) implements these functions;
 * xv_app.c and the control core never touch hardware directly. */
#ifndef XV_HAL_H
#define XV_HAL_H
#include "xv_robot.h"
uint32_t xv_hal_millis(void);
/* Fill `s` with the newest samples. Called once per control cycle. */
void xv_hal_read(xv_sensors_t *s);
/* Apply references. When actuator_power is 0 the platform must remove actuator power immediately. */
void xv_hal_write(const xv_outputs_t *o);
/* Byte pipe to the network processor. */
int  xv_hal_link_read(uint8_t *buf, int max);
void xv_hal_link_write(const uint8_t *buf, int n);
#endif
