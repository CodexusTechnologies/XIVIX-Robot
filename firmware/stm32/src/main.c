/* XIVIX Brain firmware, STM32F446RE. Tasks: control 500 Hz, link 100 Hz, housekeeping 20 Hz. */
#include "board.h"
#include "FreeRTOS.h"
#include "task.h"
#include "xv_app.h"
#include <string.h>
#define DT_MS 2
static xv_app_t app;
static servo_state_t sv;
static volatile float vbat = 11.1f, ibat, rail_i[2];
static volatile uint32_t beat_control, beat_link;
static bool imu_up, powered; static uint32_t t_power; static int torque;
uint32_t xv_cycle_us_max;                                  /* worst control-cycle time, visible in the debugger */

void xv_panic(const char *why) { (void)why; __disable_irq(); board_motor_enable(false); for (;;) {} }   /* the watchdog resets us */
void HardFault_Handler(void) { xv_panic("hardfault"); }
void vApplicationStackOverflowHook(TaskHandle_t t, char *n) { (void)t; xv_panic(n); }
void vApplicationIdleHook(void) { __WFI(); }

/* ---- HAL ---- */
uint32_t xv_hal_millis(void) { return xTaskGetTickCount(); }
int xv_hal_link_read(uint8_t *b, int max) { return link_read(b, max); }
void xv_hal_link_write(const uint8_t *b, int n) { link_write(b, n); }
void xv_hal_read(xv_sensors_t *s) {
    const xv_config_t *c = app.robot.c;
    s->imu_ok = imu_up && imu_read(s->acc, s->gyro);
    if (c->bus == XV_BUS_CAN) can_collect(c, &sv); else servo_collect(&sv);
    for (int i = 0; i < XV_NJ; i++) {
        s->q[i] = sv.q[i]; s->qd[i] = sv.qd[i]; s->temp[i] = sv.temp[i];
        s->torque[i] = c->bus == XV_BUS_CAN ? sv.cur[i] : sv.cur[i] / (c->tau_stall[i] > 0.7f ? 1.80f : 1.47f) * c->tau_stall[i];
    }
    s->joints_ok = sv.ok;
    /* foot sensors: FSR to 3V3 over 10k; conductance is proportional to force (scale set by calibration) */
    for (int i = 0; i < 8; i++) { float v = adc_volts(i); s->force[i] = v < 0.02f ? 0.f : v / (3.3f - xv_clamp(v, 0, 3.2f)) * 4.0f; }
    s->vbat = vbat; s->ibat = ibat; s->tof_mm = 0; s->estop = !board_estop_ok();
}
void xv_hal_write(const xv_outputs_t *o) {
    const xv_config_t *c = app.robot.c; uint32_t t = xv_hal_millis();
    bool on = o->actuator_power && board_estop_ok();
    if (on != powered) { powered = on; t_power = t; torque = 0; board_motor_enable(on); if (!on) sv.ok = 0; }
    if (!on || t - t_power < 700) return;                  /* servos are still booting */
    if (c->bus == XV_BUS_CAN) { can_cycle(c, o->q_ref, o->torque_limit); return; }
    bool want = o->torque_limit[0] > 0.f;
    if (want != (torque == 1) || (!want && torque == 0)) { servo_torque(want); torque = want ? 1 : 2; return; }
    servo_cycle(o->q_ref, o->torque_limit);
}

/* ---- tasks ---- */
static void control(void *a) {
    (void)a; TickType_t w = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&w, DT_MS);
        uint32_t t = board_us(); xv_app_control(&app, DT_MS * 1e-3f); t = board_us() - t;
        if (t > xv_cycle_us_max) xv_cycle_us_max = t;
        beat_control++;
    }
}
static void link(void *a) { (void)a; TickType_t w = xTaskGetTickCount(); for (;;) { xTaskDelayUntil(&w, 10); xv_app_link(&app); beat_link++; } }
static void housekeeping(void *a) {
    (void)a; uint32_t bc = 0, bl = 0; TickType_t w = xTaskGetTickCount();
    for (int i = 0; i < 3; i++) { i2c_write16((uint8_t)(0x40 + (i == 2 ? 4 : i)), 0x00, 0x4327); }   /* INA226: 16 averages, 1.1 ms */
    for (uint32_t n = 0;; n++) {
        xTaskDelayUntil(&w, 50);
        uint16_t v;
        if (i2c_read16(0x40, 0x02, &v)) vbat = v * 1.25e-3f; else vbat = adc_volts(8) * (122.f / 22.f);
        if (i2c_read16(0x40, 0x01, &v)) ibat = xv_clamp((int16_t)v * 2.5e-6f / 5e-3f, 0, 100);
        for (int i = 0; i < 2; i++) if (i2c_read16(i ? 0x44 : 0x41, 0x01, &v)) rail_i[i] = (int16_t)v * 2.5e-6f / 5e-3f;
        /* feed the watchdog only while both critical tasks are alive */
        if (beat_control != bc && beat_link != bl) { bc = beat_control; bl = beat_link; board_watchdog_feed(); }
        board_led(app.robot.state >= XV_FALLEN ? n & 1 : (app.robot.state >= XV_STAND ? true : (n / 10) & 1));
    }
}
static StackType_t s1[768], s2[768], s3[256], s0[128]; static StaticTask_t t1, t2, t3, t0;
void vApplicationGetIdleTaskMemory(StaticTask_t **t, StackType_t **s, configSTACK_DEPTH_TYPE *n) { *t = &t0; *s = s0; *n = 128; }

int main(void) {
    board_init(); adc_start(); link_init(); imu_up = imu_init();
    xv_app_init(&app, &XV_CONFIG);
    if (XV_CONFIG.bus == XV_BUS_CAN) can_init(); else servo_init(&XV_CONFIG);
    for (int i = 0; i < XV_NJ; i++) sv.temp[i] = 25.f;
    xTaskCreateStatic(control, "control", 768, 0, 4, s1, &t1);
    xTaskCreateStatic(link, "link", 768, 0, 3, s2, &t2);
    xTaskCreateStatic(housekeeping, "house", 256, 0, 2, s3, &t3);
    board_watchdog_start();
    vTaskStartScheduler();
    xv_panic("scheduler");
}
