/* Wire formats: servo bus (DYNAMIXEL Protocol 2.0), CAN joint node, STM32<->ESP32 link. Pure functions. */
#ifndef XV_WIRE_H
#define XV_WIRE_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ---- servo bus: DYNAMIXEL Protocol 2.0 ---- */
#define XV_DXL_BROADCAST 0xFE
enum { XV_DXL_PING = 0x01, XV_DXL_READ = 0x02, XV_DXL_WRITE = 0x03, XV_DXL_REBOOT = 0x08, XV_DXL_STATUS = 0x55,
       XV_DXL_SYNC_READ = 0x82, XV_DXL_SYNC_WRITE = 0x83, XV_DXL_FAST_SYNC_READ = 0x8A };
/* X-series control table */
enum { XV_REG_OPERATING_MODE = 11, XV_REG_TORQUE_ENABLE = 64, XV_REG_HW_ERROR = 70, XV_REG_GOAL_CURRENT = 102,
       XV_REG_GOAL_POSITION = 116, XV_REG_PRESENT_CURRENT = 126, XV_REG_PRESENT_TEMP = 146 };
uint16_t xv_crc16_dxl(uint16_t crc, const uint8_t *d, size_t n);
/* Builds a stuffed packet; returns its length, 0 if `cap` is too small. */
size_t xv_dxl_build(uint8_t *out, size_t cap, uint8_t id, uint8_t inst, const uint8_t *par, size_t n);
typedef struct { uint8_t buf[320]; uint16_t n; } xv_dxl_rx_t;
typedef struct { uint8_t id, error; const uint8_t *data; uint16_t len; } xv_dxl_status_t;
/* Feed one byte; true when a valid status packet is available in `st` (points into rx until the next byte). */
bool xv_dxl_feed(xv_dxl_rx_t *rx, uint8_t byte, xv_dxl_status_t *st);

/* ---- CAN joint node (Junior, Human): 11-bit id = (msg << 6) | node ---- */
enum { XV_CAN_ESTOP = 0x00, XV_CAN_CMD = 0x02, XV_CAN_STATUS = 0x04, XV_CAN_HEALTH = 0x06, XV_CAN_CONFIG = 0x08 };
typedef struct { float q, qd, tau; float kp, kd; } xv_joint_cmd_t;
typedef struct { float q, qd, tau; float temp; uint8_t flags; } xv_joint_status_t;
typedef struct { float q_max, qd_max, tau_max; } xv_joint_range_t;
void xv_can_pack_cmd(uint8_t d[8], const xv_joint_cmd_t *c, const xv_joint_range_t *r);
void xv_can_unpack_cmd(const uint8_t d[8], xv_joint_cmd_t *c, const xv_joint_range_t *r);
void xv_can_pack_status(uint8_t d[8], const xv_joint_status_t *s, const xv_joint_range_t *r);
void xv_can_unpack_status(const uint8_t d[8], xv_joint_status_t *s, const xv_joint_range_t *r);

/* ---- board link: COBS frames, [type][seq][payload][crc16 LE], 0x00 terminated ---- */
#define XV_LINK_MAX 240
enum { XV_LK_TELEMETRY = 1, XV_LK_COMMAND = 2, XV_LK_ACK = 3, XV_LK_EVENT = 4, XV_LK_HEARTBEAT = 5, XV_LK_VERSION = 6 };
size_t xv_link_encode(uint8_t *out, size_t cap, uint8_t type, uint8_t seq, const void *payload, size_t n);
typedef struct { uint8_t buf[XV_LINK_MAX + 16]; uint16_t n; bool overflow; uint32_t bad; } xv_link_rx_t;
typedef struct { uint8_t type, seq; const uint8_t *data; uint16_t len; } xv_link_msg_t;
bool xv_link_feed(xv_link_rx_t *rx, uint8_t byte, xv_link_msg_t *m);
uint16_t xv_crc16_ccitt(const uint8_t *d, size_t n);

#define XV_WIRE_NJ 24           /* same as XV_NJ, checked at compile time in xv_app.c */
#pragma pack(push, 1)
typedef struct {                /* XV_WIRE_NJ joints, 10 Hz to the cloud, 50 Hz to a local client */
    uint32_t t_ms; uint8_t state; uint8_t battery_pct; uint32_t faults;
    int16_t q_mrad[XV_WIRE_NJ]; int16_t tau_mnm_s[XV_WIRE_NJ];   /* torque scaled: 1/1000 of stall */
    uint8_t temp_c[XV_WIRE_NJ]; int8_t drag_pm5[XV_WIRE_NJ];     /* drag in units of 0.5 % of stall */
    int16_t roll_mrad, pitch_mrad, yaw_mrad;
    uint16_t vbat_mv, ibat_ma; uint16_t force_dn[2]; /* per foot, 0.1 N */
    int16_t vx_mm_s; uint32_t steps; uint16_t falls; uint16_t tof_mm; uint16_t alt_mm; uint8_t holding;    /* feet above the floor; 1 while a box is held */
} xv_telemetry_t;
typedef struct { uint8_t cmd; float a, b, c; } xv_command_t;
#pragma pack(pop)
#endif
