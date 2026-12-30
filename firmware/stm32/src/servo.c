/* DYNAMIXEL Protocol 2.0 master on two half-duplex buses at 3 Mbit/s, DMA both ways.
 * Cycle per bus: SYNC WRITE goal position, FAST SYNC READ current + velocity + position. */
#include "board.h"
#include "xv_math.h"
#include <string.h>
#define BAUD 3000000u
#define TICK (2.f * XV_PI / 4096.f)
#define RXN 512
typedef struct { USART_TypeDef *u; DMA_Stream_TypeDef *tx, *rx; uint32_t ch; volatile uint32_t *tx_fcr; uint32_t tx_clr; GPIO_TypeDef *dp; int dn; int first, n; } bus_t;
static const bus_t B[2] = {
    {USART1, DMA2_Stream7, DMA2_Stream2, 4, &DMA2->HIFCR, 0x3Du << 22, GPIOA, 8, 0, 12},
    {USART6, DMA2_Stream6, DMA2_Stream1, 5, &DMA2->HIFCR, 0x3Du << 16, GPIOC, 8, 12, 12} };
static uint8_t txbuf[2][256], rxbuf[2][RXN]; static uint16_t tail[2];
static uint8_t cur_sent[XV_NJ]; static const xv_config_t *C; static int temp_i; static uint8_t miss[XV_NJ];
/* +1/-1 so that positive joint angles follow the right-hand rule of config/xivix.yaml; zero offsets come from calibration */
static const int8_t SIGN[XV_NJ] = {1,1,1,1,1,1, 1,1,-1,-1,-1,1, 1,1,1,1, -1,1,1,-1, 1,1, 1,1};
typedef struct { uint32_t magic; int16_t zero[XV_NJ]; uint16_t crc; } calib_t;
#define CAL ((const calib_t *)0x08060000u)                /* flash sector 7 */
static int16_t zero[XV_NJ];

void servo_init(const xv_config_t *c) {
    C = c;
    if (CAL->magic == 0x58564341u && CAL->crc == xv_crc16_ccitt((const uint8_t *)CAL->zero, sizeof CAL->zero)) memcpy(zero, CAL->zero, sizeof zero);
    uint32_t p2 = SystemCoreClock == 180000000 ? 90000000 : 16000000;
    for (int i = 0; i < 2; i++) {
        const bus_t *b = &B[i];
        uint32_t div = (2 * p2 + BAUD / 2) / BAUD; if (div < 16) div = 16;          /* oversampling by 8 */
        b->u->BRR = (div & ~0xFu) | ((div & 0xF) >> 1);
        b->u->CR3 = USART_CR3_DMAR | USART_CR3_DMAT; b->u->CR1 = USART_CR1_OVER8 | USART_CR1_TE | USART_CR1_RE | USART_CR1_TCIE | USART_CR1_UE;
        b->rx->PAR = (uint32_t)&b->u->DR; b->rx->M0AR = (uint32_t)rxbuf[i]; b->rx->NDTR = RXN;
        b->rx->CR = b->ch << 25 | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PL_1 | DMA_SxCR_EN;
        b->tx->PAR = (uint32_t)&b->u->DR;
    }
    NVIC_SetPriority(USART1_IRQn, 6); NVIC_EnableIRQ(USART1_IRQn); NVIC_SetPriority(USART6_IRQn, 6); NVIC_EnableIRQ(USART6_IRQn);
}
static void done(int i) { B[i].u->SR = ~USART_SR_TC; PIN0(B[i].dp, B[i].dn); }        /* last stop bit left: listen */
void USART1_IRQHandler(void) { if (USART1->SR & USART_SR_TC) done(0); }
void USART6_IRQHandler(void) { if (USART6->SR & USART_SR_TC) done(1); }
static void kick(int i, size_t n) {
    const bus_t *b = &B[i];
    b->tx->CR = 0; while (b->tx->CR & DMA_SxCR_EN) {}
    *b->tx_fcr = b->tx_clr; b->u->SR = ~USART_SR_TC; PIN(b->dp, b->dn);
    b->tx->M0AR = (uint32_t)txbuf[i]; b->tx->NDTR = n;
    b->tx->CR = b->ch << 25 | DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_PL_0 | DMA_SxCR_EN;
}
static size_t sync_write(int i, size_t at, uint16_t reg, int width, uint32_t (*val)(int, const float *), const float *v) {
    uint8_t p[4 + 12*5]; int k = 0; p[k++] = (uint8_t)reg; p[k++] = (uint8_t)(reg >> 8); p[k++] = (uint8_t)width; p[k++] = 0;
    for (int j = B[i].first; j < B[i].first + B[i].n; j++) { uint32_t x = val(j, v); p[k++] = (uint8_t)(j + 1); for (int w = 0; w < width; w++) p[k++] = (uint8_t)(x >> (8*w)); }
    return at + xv_dxl_build(txbuf[i] + at, sizeof txbuf[i] - at, XV_DXL_BROADCAST, XV_DXL_SYNC_WRITE, p, (size_t)k);
}
static uint32_t v_pos(int j, const float *q) { return (uint32_t)(int32_t)lroundf(2048.f + zero[j] + SIGN[j] * q[j] / TICK); }
static uint32_t v_cur(int j, const float *l) { return (uint32_t)lroundf(xv_clamp(l[j], 0, 1) * (C->tau_stall[j] > 0.7f ? 910.f : 1750.f)); }   /* 1 mA units */
static uint32_t v_one(int j, const float *q) { (void)j; return q ? 1 : 0; }
static uint32_t v_mode(int j, const float *q) { (void)j; (void)q; return 5; }          /* current-based position control */
void servo_torque(bool on) {
    float f = 0;
    for (int i = 0; i < 2; i++) { size_t n = 0; if (on) n = sync_write(i, n, XV_REG_OPERATING_MODE, 1, v_mode, 0); n = sync_write(i, n, XV_REG_TORQUE_ENABLE, 1, v_one, on ? &f : 0); kick(i, n); }
    memset(cur_sent, 0xFF, sizeof cur_sent);
}
void servo_cycle(const float q[XV_NJ], const float limit[XV_NJ]) {
    temp_i = (temp_i + 1) % XV_NJ;
    for (int i = 0; i < 2; i++) {
        size_t n = sync_write(i, 0, XV_REG_GOAL_POSITION, 4, v_pos, q);
        bool changed = false;
        for (int j = B[i].first; j < B[i].first + B[i].n; j++) { uint8_t u = (uint8_t)(xv_clamp(limit[j], 0, 1) * 200); changed |= u != cur_sent[j]; cur_sent[j] = u; }
        if (changed) n = sync_write(i, n, XV_REG_GOAL_CURRENT, 2, v_cur, limit);
        uint8_t p[4 + 12]; int k = 0; p[k++] = XV_REG_PRESENT_CURRENT; p[k++] = 0; p[k++] = 10; p[k++] = 0;
        /* every 25th cycle read one temperature instead, spread over the joints */
        static uint8_t div; bool t = i == 0 && (++div % 25) == 0;
        if (t && temp_i < 12) { uint8_t r[4] = {XV_REG_PRESENT_TEMP, 0, 1, 0}; n += xv_dxl_build(txbuf[i] + n, sizeof txbuf[i] - n, (uint8_t)(temp_i + 1), XV_DXL_READ, r, 4); }
        else { for (int j = B[i].first; j < B[i].first + B[i].n; j++) p[k++] = (uint8_t)(j + 1); n += xv_dxl_build(txbuf[i] + n, sizeof txbuf[i] - n, XV_DXL_BROADCAST, XV_DXL_FAST_SYNC_READ, p, (size_t)k); }
        kick(i, n);
    }
}
static void take(servo_state_t *st, int j, const uint8_t *d) {
    int16_t c = (int16_t)(d[0] | d[1] << 8); int32_t v, x; memcpy(&v, d + 2, 4); memcpy(&x, d + 6, 4);
    st->cur[j] = SIGN[j] * c * 0.001f; st->qd[j] = SIGN[j] * v * (0.229f * 2.f * XV_PI / 60.f); st->q[j] = SIGN[j] * (x - 2048 - zero[j]) * TICK;
    st->ok |= 1u << j; miss[j] = 0;
}
void servo_collect(servo_state_t *st) {
    static xv_dxl_rx_t rx[2]; xv_dxl_status_t s;
    for (int i = 0; i < 2; i++) {
        uint16_t head = (uint16_t)((RXN - B[i].rx->NDTR) % RXN);
        while (tail[i] != head) {
            uint8_t b = rxbuf[i][tail[i]]; tail[i] = (uint16_t)((tail[i] + 1) % RXN);
            if (!xv_dxl_feed(&rx[i], b, &s)) continue;
            if (s.id == XV_DXL_BROADCAST) {
                /* fast sync read: [error] id data[10] crc[2], repeated; the first error byte and last CRC belong to the frame */
                const uint8_t *d = s.data; int left = s.len;
                for (int j = B[i].first; j < B[i].first + B[i].n && left >= 11; j++) {
                    if (d[0] == j + 1) take(st, j, d + 1); else st->errors++;
                    d += 14; left -= 14;
                }
            } else if (s.len == 10 && s.id >= 1 && s.id <= XV_NJ) take(st, s.id - 1, s.data);
            else if (s.len == 1 && s.id >= 1 && s.id <= XV_NJ) st->temp[s.id - 1] = s.data[0];
        }
    }
    for (int j = 0; j < XV_NJ; j++) if (miss[j] < 255 && ++miss[j] > 10) st->ok &= ~(1u << j);
}
