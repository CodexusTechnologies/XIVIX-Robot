#include "board.h"

uint32_t SystemCoreClock = 16000000;
const uint8_t AHBPrescTable[16] = {0,0,0,0,0,0,0,0,1,2,3,4,6,7,8,9};
const uint8_t APBPrescTable[8] = {0,0,0,0,1,2,3,4};
void SystemInit(void) { SCB->CPACR |= 0xFu << 20; __DSB(); __ISB(); }   /* FPU before any float code */

static bool wait(volatile uint32_t *r, uint32_t mask, uint32_t val) { for (uint32_t i = 0; i < 2000000; i++) if ((*r & mask) == val) return true; return false; }
/* 8 MHz crystal -> 180 MHz core, 45 MHz APB1, 90 MHz APB2. Falls back to the internal oscillator. */
static void clocks(void) {
    RCC->APB1ENR |= RCC_APB1ENR_PWREN; (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;
    RCC->CR |= RCC_CR_HSEON;
    bool hse = wait(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY);
    RCC->PLLCFGR = (hse ? 4u : 8u) | (180u << 6) | (0u << 16) | (hse ? RCC_PLLCFGR_PLLSRC_HSE : 0) | (8u << 24) | (2u << 28);
    RCC->CR |= RCC_CR_PLLON;
    if (!wait(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) return;
    PWR->CR |= PWR_CR_ODEN;   wait(&PWR->CSR, PWR_CSR_ODRDY, PWR_CSR_ODRDY);
    PWR->CR |= PWR_CR_ODSWEN; wait(&PWR->CSR, PWR_CSR_ODSWRDY, PWR_CSR_ODSWRDY);
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | 5u;
    RCC->CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2 | RCC_CFGR_SW_PLL;
    if (wait(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL)) SystemCoreClock = 180000000;
}
enum { IN = 0, OUT = 1, AF = 2, AN = 3 };
static void pin(GPIO_TypeDef *p, int n, int mode, int af, int pull, int speed, bool od) {
    p->MODER = (p->MODER & ~(3u << (2*n))) | (uint32_t)mode << (2*n);
    p->PUPDR = (p->PUPDR & ~(3u << (2*n))) | (uint32_t)pull << (2*n);
    p->OSPEEDR = (p->OSPEEDR & ~(3u << (2*n))) | (uint32_t)speed << (2*n);
    if (od) p->OTYPER |= 1u << n; else p->OTYPER &= ~(1u << n);
    p->AFR[n >> 3] = (p->AFR[n >> 3] & ~(15u << (4*(n & 7)))) | (uint32_t)af << (4*(n & 7));
}
void board_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;
    PIN0(GPIOC, 3); pin(GPIOC, 3, OUT, 0, 2, 0, false);          /* actuators off before anything else */
    clocks();
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_USART3EN | RCC_APB1ENR_SPI2EN | RCC_APB1ENR_I2C1EN | RCC_APB1ENR_CAN1EN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_USART6EN | RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;
    TIM2->PSC = SystemCoreClock / 2 / 1000000 - 1; TIM2->ARR = 0xFFFFFFFF; TIM2->EGR = 1; TIM2->CR1 = 1;    /* 1 us timebase */
    for (int i = 0; i < 8; i++) pin(GPIOA, i, AN, 0, 0, 0, false);
    pin(GPIOC, 0, AN, 0, 0, 0, false); pin(GPIOC, 1, AN, 0, 0, 0, false);
    pin(GPIOC, 2, IN, 0, 2, 0, false); pin(GPIOC, 4, IN, 0, 1, 0, false); pin(GPIOC, 5, IN, 0, 1, 0, false); pin(GPIOB, 0, IN, 0, 1, 0, false);
    PIN(GPIOC, 13); pin(GPIOC, 13, OUT, 0, 0, 0, false); pin(GPIOB, 1, OUT, 0, 0, 0, false);
    PIN(GPIOB, 12); pin(GPIOB, 12, OUT, 0, 0, 2, false); for (int i = 13; i < 16; i++) pin(GPIOB, i, AF, 5, 0, 2, false);
    pin(GPIOB, 10, IN, 0, 0, 0, false);
    pin(GPIOA, 8, OUT, 0, 0, 2, false); pin(GPIOA, 9, AF, 7, 1, 2, false); pin(GPIOA, 10, AF, 7, 1, 2, false);
    pin(GPIOC, 8, OUT, 0, 0, 2, false); pin(GPIOC, 6, AF, 8, 1, 2, false); pin(GPIOC, 7, AF, 8, 1, 2, false);
    pin(GPIOC, 10, AF, 7, 1, 2, false); pin(GPIOC, 11, AF, 7, 1, 2, false);
    pin(GPIOB, 6, AF, 4, 0, 1, true); pin(GPIOB, 7, AF, 4, 0, 1, true);
    pin(GPIOB, 8, AF, 9, 1, 2, false); pin(GPIOB, 9, AF, 9, 0, 2, false);
    /* I2C1 at 400 kHz from 45 MHz (or 8 MHz APB1 fallback) */
    uint32_t p1 = SystemCoreClock == 180000000 ? 45 : 16;
    I2C1->CR1 = I2C_CR1_SWRST; I2C1->CR1 = 0; I2C1->CR2 = p1; I2C1->CCR = I2C_CCR_FS | (p1 * 1000 / (3 * 400) + 1); I2C1->TRISE = p1 * 300 / 1000 + 1; I2C1->CR1 = I2C_CR1_PE;
}
uint32_t board_us(void) { return TIM2->CNT; }
bool board_estop_ok(void) { return GPIOC->IDR & (1u << 2); }
void board_motor_enable(bool on) { if (on) PIN(GPIOC, 3); else PIN0(GPIOC, 3); }
void board_led(bool on) { if (on) PIN0(GPIOC, 13); else PIN(GPIOC, 13); }
void board_watchdog_start(void) { IWDG->KR = 0x5555; IWDG->PR = 0; IWDG->RLR = 1200; IWDG->KR = 0xCCCC; }  /* 150 ms nominal, over 100 ms with the fastest LSI clock */
void board_watchdog_feed(void) { IWDG->KR = 0xAAAA; }

/* ---- IMU: LSM6DS3TR-C on SPI2, 1.66 kHz, 8 g, 1000 dps. Chip axes on Rev A: x right, y up, z forward ---- */
static uint8_t spi(uint8_t b) {
    uint32_t t = board_us();
    while (!(SPI2->SR & SPI_SR_TXE)) if (board_us() - t > 100) return 0;
    *(volatile uint8_t *)&SPI2->DR = b;
    while (!(SPI2->SR & SPI_SR_RXNE)) if (board_us() - t > 100) return 0;
    return *(volatile uint8_t *)&SPI2->DR;
}
static void imu_w(uint8_t r, uint8_t v) { PIN0(GPIOB, 12); spi(r); spi(v); PIN(GPIOB, 12); }
static uint8_t imu_r(uint8_t r) { PIN0(GPIOB, 12); spi(r | 0x80); uint8_t v = spi(0); PIN(GPIOB, 12); return v; }
bool imu_init(void) {
    SPI2->CR1 = SPI_CR1_MSTR | SPI_CR1_CPOL | SPI_CR1_CPHA | (2u << 3) | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_SPE;   /* 5.6 MHz, mode 3 */
    uint8_t id = imu_r(0x0F);
    if (id != 0x6A && id != 0x69) return false;
    imu_w(0x12, 0x01); for (uint32_t t = board_us(); board_us() - t < 20000;) {}
    imu_w(0x13, 0x04);                       /* no I2C */
    imu_w(0x12, 0x44);                       /* block update, auto increment */
    imu_w(0x10, 0x8C); imu_w(0x11, 0x88);    /* 1.66 kHz, 8 g / 1000 dps */
    return true;
}
bool imu_read(float a[3], float g[3]) {
    uint8_t b[12]; if (imu_r(0x0F) != 0x6A && imu_r(0x0F) != 0x69) return false;
    PIN0(GPIOB, 12); spi(0x22 | 0x80); for (int i = 0; i < 12; i++) b[i] = spi(0); PIN(GPIOB, 12);
    float v[6]; for (int i = 0; i < 6; i++) v[i] = (int16_t)(b[2*i] | b[2*i+1] << 8);
    const float kg = 0.035f * XV_DEG, ka = 0.000244f * 9.80665f;
    /* chip (x right, y up, z forward) -> trunk (x forward, y left, z up) */
    g[0] = v[2]*kg; g[1] = -v[0]*kg; g[2] = v[1]*kg; a[0] = v[5]*ka; a[1] = -v[3]*ka; a[2] = v[4]*ka;
    return true;
}

/* ---- ADC1 scan of 10 channels into a circular DMA buffer ---- */
static volatile uint16_t adc[10];
void adc_start(void) {
    DMA2_Stream0->PAR = (uint32_t)&ADC1->DR; DMA2_Stream0->M0AR = (uint32_t)adc; DMA2_Stream0->NDTR = 10;
    DMA2_Stream0->CR = DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_EN;
    ADC->CCR = ADC_CCR_ADCPRE_0; ADC1->SMPR2 = 0x24924924u & 0x3FFFFFFFu; ADC1->SMPR1 = 0x24;   /* 84 cycles */
    ADC1->SQR1 = 9u << 20; ADC1->SQR3 = 0 | 1u << 5 | 2u << 10 | 3u << 15 | 4u << 20 | 5u << 25; ADC1->SQR2 = 6 | 7u << 5 | 10u << 10 | 11u << 15;
    ADC1->CR1 = ADC_CR1_SCAN; ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_CONT | ADC_CR2_DMA | ADC_CR2_DDS;
    for (uint32_t t = board_us(); board_us() - t < 10;) {}
    ADC1->CR2 |= ADC_CR2_SWSTART;
}
float adc_volts(int ch) { return adc[ch] * (3.3f / 4095.f); }

/* ---- I2C1 polled with timeouts ---- */
static bool ev(uint32_t f) { uint32_t t = board_us(); while (!(I2C1->SR1 & f)) if ((I2C1->SR1 & I2C_SR1_AF) || board_us() - t > 300) { I2C1->SR1 = 0; I2C1->CR1 |= I2C_CR1_STOP; return false; } return true; }
static bool addr(uint8_t a) { I2C1->CR1 |= I2C_CR1_START; if (!ev(I2C_SR1_SB)) return false; I2C1->DR = a; if (!ev(I2C_SR1_ADDR)) return false; return true; }
bool i2c_write16(uint8_t a, uint8_t r, uint16_t v) {
    if (!addr((uint8_t)(a << 1))) return false;
    (void)I2C1->SR2;
    uint8_t b[3] = {r, (uint8_t)(v >> 8), (uint8_t)v};
    for (int i = 0; i < 3; i++) { I2C1->DR = b[i]; if (!ev(I2C_SR1_BTF)) return false; }
    I2C1->CR1 |= I2C_CR1_STOP; return true;
}
bool i2c_read16(uint8_t a, uint8_t r, uint16_t *v) {
    if (!addr((uint8_t)(a << 1))) return false;
    (void)I2C1->SR2; I2C1->DR = r; if (!ev(I2C_SR1_BTF)) return false;
    I2C1->CR1 |= I2C_CR1_ACK | I2C_CR1_POS;
    if (!addr((uint8_t)(a << 1 | 1))) return false;
    __disable_irq(); (void)I2C1->SR2; I2C1->CR1 &= ~I2C_CR1_ACK; __enable_irq();
    if (!ev(I2C_SR1_BTF)) return false;
    I2C1->CR1 |= I2C_CR1_STOP; uint8_t hi = (uint8_t)I2C1->DR, lo = (uint8_t)I2C1->DR; I2C1->CR1 &= ~I2C_CR1_POS;
    *v = (uint16_t)(hi << 8 | lo); return true;
}

/* ---- ESP32 link: USART3 at 921600, interrupt-driven rings ---- */
#define RB 1024
static volatile uint8_t rxb[RB], txb[RB]; static volatile uint16_t rh, rt, th, tt;
void link_init(void) {
    uint32_t pclk = SystemCoreClock == 180000000 ? 45000000 : 16000000;
    USART3->BRR = (pclk + 460800) / 921600; USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    NVIC_SetPriority(USART3_IRQn, 7); NVIC_EnableIRQ(USART3_IRQn);
}
void USART3_IRQHandler(void) {
    uint32_t sr = USART3->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) { uint8_t b = (uint8_t)USART3->DR; uint16_t n = (uint16_t)((rh + 1) % RB); if (n != rt) { rxb[rh] = b; rh = n; } }
    if ((sr & USART_SR_TXE) && (USART3->CR1 & USART_CR1_TXEIE)) { if (tt != th) { USART3->DR = txb[tt]; tt = (uint16_t)((tt + 1) % RB); } else USART3->CR1 &= ~USART_CR1_TXEIE; }
}
int link_read(uint8_t *b, int max) { int n = 0; while (n < max && rt != rh) { b[n++] = rxb[rt]; rt = (uint16_t)((rt + 1) % RB); } return n; }
void link_write(const uint8_t *b, int n) {
    int room = (tt - th - 1 + RB) % RB; if (n > room) return;            /* drop whole frames, never partial ones */
    for (int i = 0; i < n; i++) { txb[th] = b[i]; th = (uint16_t)((th + 1) % RB); }
    USART3->CR1 |= USART_CR1_TXEIE;
}
