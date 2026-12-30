/* CAN joint-node master for Junior and Human (1 Mbit/s, message set in xv_wire.h). */
#include "board.h"
#include <string.h>
static uint8_t miss[XV_NJ];
void can_init(void) {
    CAN1->MCR = CAN_MCR_INRQ; for (uint32_t t = board_us(); !(CAN1->MSR & CAN_MSR_INAK) && board_us() - t < 5000;) {}
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_ABOM | CAN_MCR_TXFP | CAN_MCR_NART;
    CAN1->BTR = (0u << 24) | (1u << 20) | (11u << 16) | (3u - 1u);             /* 45 MHz / 3 / (1 + 12 + 2) = 1 Mbit/s */
    CAN1->FMR |= CAN_FMR_FINIT; CAN1->FA1R = 0; CAN1->FS1R = 1; CAN1->sFilterRegister[0].FR1 = 0; CAN1->sFilterRegister[0].FR2 = 0; CAN1->FA1R = 1; CAN1->FMR &= ~CAN_FMR_FINIT;
    CAN1->MCR &= ~CAN_MCR_INRQ;
}
static bool put(uint16_t id, const uint8_t d[8]) {
    uint32_t t = board_us();
    for (;;) {
        for (int m = 0; m < 3; m++) if (CAN1->TSR & (CAN_TSR_TME0 << m)) {
            CAN_TxMailBox_TypeDef *b = &CAN1->sTxMailBox[m]; b->TDTR = 8;
            memcpy((void *)&b->TDLR, d, 4); memcpy((void *)&b->TDHR, d + 4, 4); b->TIR = (uint32_t)id << 21 | 1; return true;
        }
        if (board_us() - t > 150) return false;
    }
}
static xv_joint_range_t range(const xv_config_t *c, int j) { return (xv_joint_range_t){6.2832f, c->qd_max[j] * c->belt[j], c->tau_stall[j] / c->belt[j]}; }   /* motor side of the belt */
void can_cycle(const xv_config_t *c, const float q[XV_NJ], const float limit[XV_NJ]) {
    /* 12 joints per 2 ms cycle: 250 Hz per joint, command plus status, about 82 % bus load */
    static int half; half ^= 1;
    for (int j = half; j < XV_NJ; j += 2) {
        xv_joint_range_t r = range(c, j); uint8_t d[8];
        float n = c->belt[j], kp = limit[j] * c->tau_stall[j] / 0.05f / (n * n);
        xv_joint_cmd_t m = {q[j] * n, 0, 0, kp, kp * 0.025f};
        xv_can_pack_cmd(d, &m, &r);
        if (!put((uint16_t)(XV_CAN_CMD << 6 | (j + 1)), d)) return;
    }
}
void can_collect(const xv_config_t *c, servo_state_t *st) {
    while (CAN1->RF0R & CAN_RF0R_FMP0) {
        CAN_FIFOMailBox_TypeDef *b = &CAN1->sFIFOMailBox[0]; uint16_t id = (uint16_t)(b->RIR >> 21); uint8_t d[8];
        memcpy(d, (const void *)&b->RDLR, 4); memcpy(d + 4, (const void *)&b->RDHR, 4); CAN1->RF0R |= CAN_RF0R_RFOM0;
        int j = (id & 63) - 1; if (id >> 6 != XV_CAN_STATUS || j < 0 || j >= XV_NJ) continue;
        xv_joint_range_t r = range(c, j); xv_joint_status_t s; xv_can_unpack_status(d, &s, &r);
        float n = c->belt[j]; st->q[j] = s.q / n; st->qd[j] = s.qd / n; st->cur[j] = s.tau * n; st->temp[j] = s.temp; st->ok |= 1u << j; miss[j] = 0;
    }
    for (int j = 0; j < XV_NJ; j++) if (miss[j] < 255 && ++miss[j] > 10) st->ok &= ~(1u << j);
}
