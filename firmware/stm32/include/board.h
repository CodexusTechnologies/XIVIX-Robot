/* XIVIX Brain Rev A - STM32F446RE pin map (matches electronics/brain/design.py). */
#ifndef BOARD_H
#define BOARD_H
#include "stm32f4xx.h"
#include "xv_config.h"
#include "xv_wire.h"
#include <stdbool.h>
/* PA0-7 foot sensors, PC0 battery sense, PC1 NTC, PC2 e-stop loop, PC3 motor enable, PC4/5 rail power-good
 * PB0 power alert, PB1 CAN standby, PC13 LED, PB10 IMU interrupt, PB12-15 IMU SPI2
 * PA9/PA10/PA8 leg servo bus (USART1), PC6/PC7/PC8 arm and head bus (USART6), PC10/PC11 ESP32 link (USART3)
 * PB6/PB7 I2C1, PB8/PB9 CAN1, PA13/PA14/PB3 SWD */
#define XV_DEG 0.01745329252f
#define PIN(p, n) (p)->BSRR = 1u << (n)
#define PIN0(p, n) (p)->BSRR = 1u << ((n) + 16)

void board_init(void);
uint32_t board_us(void);
bool board_estop_ok(void);              /* true while the button loop is closed */
void board_motor_enable(bool on);
void board_led(bool on);
void board_watchdog_start(void);
void board_watchdog_feed(void);

bool imu_init(void);
bool imu_read(float acc[3], float gyro[3]);

void adc_start(void);
float adc_volts(int ch);                /* 0-7 foot sensors, 8 battery divider, 9 NTC */

bool i2c_read16(uint8_t addr, uint8_t reg, uint16_t *v);
bool i2c_write16(uint8_t addr, uint8_t reg, uint16_t v);

void link_init(void);
int  link_read(uint8_t *b, int max);
void link_write(const uint8_t *b, int n);

/* servo buses: 0 = legs (joints 0-11), 1 = arms and head (joints 12-21) */
typedef struct { float q[XV_NJ], qd[XV_NJ], cur[XV_NJ], temp[XV_NJ]; uint32_t ok; uint32_t errors; } servo_state_t;
void servo_init(const xv_config_t *c);
void servo_torque(bool on);
/* One bus cycle: write goals, then request the state of every servo. Results arrive by DMA. */
void servo_cycle(const float q[XV_NJ], const float limit[XV_NJ]);
void servo_collect(servo_state_t *st);
void servo_ping_next(void);

void can_init(void);
void can_cycle(const xv_config_t *c, const float q[XV_NJ], const float limit[XV_NJ]);
void can_collect(const xv_config_t *c, servo_state_t *st);
#endif
