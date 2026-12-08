/* board.c — NUCLEO-F103RB 레지스터 직접 제어 드라이버 */
#include "board.h"

uint32_t SystemCoreClock = CPU_HZ;
uint32_t tx_dma_buf[TX_DMA_WORDS];
static volatile uint16_t adc_buf[16];

/* ------------------------------------------------------------ 최소 libc */
void *memcpy(void *d, const void *s, size_t n)
{
    uint8_t *dp = d;
    const uint8_t *sp = s;
    while (n--) *dp++ = *sp++;
    return d;
}
void *memmove(void *d, const void *s, size_t n)
{
    uint8_t *dp = d;
    const uint8_t *sp = s;
    if (dp < sp) {
        while (n--) *dp++ = *sp++;
    } else {
        dp += n;
        sp += n;
        while (n--) *--dp = *--sp;
    }
    return d;
}
void *memset(void *d, int v, size_t n)
{
    uint8_t *dp = d;
    while (n--) *dp++ = (uint8_t)v;
    return d;
}
int memcmp(const void *a, const void *b, size_t n)
{
    const uint8_t *x = a, *y = b;
    for (; n; n--, x++, y++) {
        if (*x != *y) return *x - *y;
    }
    return 0;
}
size_t strlen(const char *s)
{
    size_t n = 0;
    while (s[n]) n++;
    return n;
}

/* ------------------------------------------------------------ 클럭 */
void SystemInit(void)
{
    /* HSI 8 MHz / 2 × 16 = 64 MHz, APB1 = 32 MHz, APB2 = 64 MHz, ADC = 64/6 MHz */
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {
    }
    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;
    RCC->CFGR = RCC_CFGR_PLLMULL16 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_ADCPRE_DIV6; /* PLLSRC = HSI/2 */
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {
    }
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
}

static void gpio_cfg(GPIO_TypeDef *g, unsigned pin, uint32_t mode4)
{
    volatile uint32_t *cr = (pin < 8) ? &g->CRL : &g->CRH;
    unsigned sh = (pin & 7u) * 4u;
    *cr = (*cr & ~(0xFu << sh)) | (mode4 << sh);
}
/* CNF/MODE 4비트 값 */
#define GP_OUT_PP 0x2u   /* 범용 출력 push-pull 2 MHz */
#define GP_OUT_OD 0x6u   /* 범용 출력 open-drain 2 MHz */
#define GP_AF_PP 0xAu    /* 대체 기능 push-pull 2 MHz */
#define GP_AF_PP50 0xBu  /* 대체 기능 push-pull 50 MHz */
#define GP_AF_OD 0xEu    /* 대체 기능 open-drain 2 MHz */
#define GP_IN_FLOAT 0x4u
#define GP_IN_PULL 0x8u  /* ODR로 풀업/풀다운 선택 */
#define GP_ANALOG 0x0u

void board_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN |
                    RCC_APB2ENR_USART1EN | RCC_APB2ENR_ADC1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_USART2EN | RCC_APB1ENR_SPI2EN |
                    RCC_APB1ENR_I2C1EN;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    dwt_init();

    /* USART2 = ST-LINK VCP, 115200 8N1 */
    gpio_cfg(GPIOA, 2, GP_AF_PP);
    gpio_cfg(GPIOA, 3, GP_IN_FLOAT);
    USART2->BRR = (APB1_HZ + 57600u) / 115200u;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE; /* RX: 콘솔 명령 */
    NVIC_SetPriority(USART2_IRQn, 6);
    NVIC_EnableIRQ(USART2_IRQn);

    /* 송신 핀: 푸시풀 3.3 V 출력 (레이저 모듈 S 직결 또는 2N7000 게이트, 풀업 저항 불필요), 시작은 꺼짐 */
    GPIOA->BSRR = tx_chip_off();
    gpio_cfg(GPIOA, TX_PIN, GP_OUT_PP);
}

void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(uint32_t us)
{
    uint32_t t0 = DWT->CYCCNT, n = us * (CPU_HZ / 1000000UL);
    while ((DWT->CYCCNT - t0) < n) {
    }
}

/* ------------------------------------------------------------ 콘솔 */
void con_putc(char c)
{
    while (!(USART2->SR & USART_SR_TXE)) {
    }
    USART2->DR = (uint8_t)c;
}

void con_puts(const char *s)
{
    while (*s) {
        if (*s == '\n') con_putc('\r');
        con_putc(*s++);
    }
}

static int put_num(char *buf, size_t n, size_t k, uint32_t v, unsigned base, int width, char pad, int neg)
{
    char tmp[12];
    int i = 0;
    do {
        unsigned d = v % base;
        tmp[i++] = (char)(d < 10 ? '0' + d : 'A' + d - 10);
        v /= base;
    } while (v);
    if (neg) tmp[i++] = '-';
    while (i < width && i < (int)sizeof tmp) tmp[i++] = pad;
    while (i--) {
        if (k + 1 < n) buf[k] = tmp[i];
        k++;
    }
    return (int)k;
}

int mini_vsnprintf(char *buf, size_t n, const char *fmt, va_list ap)
{
    size_t k = 0;
    for (; *fmt; fmt++) {
        if (*fmt != '%') {
            if (k + 1 < n) buf[k] = *fmt;
            k++;
            continue;
        }
        fmt++;
        char pad = ' ';
        int width = 0;
        if (*fmt == '0') {
            pad = '0';
            fmt++;
        }
        while (*fmt >= '0' && *fmt <= '9') width = width * 10 + (*fmt++ - '0');
        if (*fmt == 'l') fmt++;
        switch (*fmt) {
        case 'd': {
            int32_t v = va_arg(ap, int32_t);
            k = (size_t)put_num(buf, n, k, v < 0 ? (uint32_t)-v : (uint32_t)v, 10, width, pad, v < 0);
            break;
        }
        case 'u':
            k = (size_t)put_num(buf, n, k, va_arg(ap, uint32_t), 10, width, pad, 0);
            break;
        case 'x':
        case 'X':
            k = (size_t)put_num(buf, n, k, va_arg(ap, uint32_t), 16, width, pad, 0);
            break;
        case 'c':
            if (k + 1 < n) buf[k] = (char)va_arg(ap, int);
            k++;
            break;
        case 's': {
            const char *s = va_arg(ap, const char *);
            while (*s) {
                if (k + 1 < n) buf[k] = *s;
                k++;
                s++;
            }
            break;
        }
        case '%':
            if (k + 1 < n) buf[k] = '%';
            k++;
            break;
        default:
            break;
        }
    }
    if (n) buf[k < n ? k : n - 1] = 0;
    return (int)k;
}

int mini_snprintf(char *buf, size_t n, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int r = mini_vsnprintf(buf, n, fmt, ap);
    va_end(ap);
    return r;
}

/* ------------------------------------------------------------ USART1 (Zybo 링크) */
void link_uart_init(void)
{
    gpio_cfg(GPIOA, 9, GP_AF_PP);
    gpio_cfg(GPIOA, 10, GP_IN_PULL);
    GPIOA->BSRR = 1u << 10; /* 풀업 */
    USART1->BRR = (APB2_HZ + 57600u) / 115200u;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART1_IRQn, 6);
    NVIC_EnableIRQ(USART1_IRQn);
}

void link_uart_send(const uint8_t *p, size_t n)
{
    while (n--) {
        while (!(USART1->SR & USART_SR_TXE)) {
        }
        USART1->DR = *p++;
    }
}

/* ------------------------------------------------------------ 송신 PHY */
void tx_phy_set_rate(uint32_t chip_rate_hz)
{
    /* TIM2 클럭 = 64 MHz (APB1 분주가 2이므로 ×2). ARPE로 다음 갱신부터 적용 */
    TIM2->ARR = (CPU_HZ + chip_rate_hz / 2u) / chip_rate_hz - 1u;
}

void tx_phy_init(uint32_t chip_rate_hz)
{
    for (unsigned i = 0; i < TX_DMA_WORDS; i++) {
        tx_dma_buf[i] = (i & 1u) ? tx_chip_on() : tx_chip_off();
    }
    DMA1_Channel2->CCR = 0;
    DMA1_Channel2->CPAR = (uint32_t)&GPIOA->BSRR;
    DMA1_Channel2->CMAR = (uint32_t)tx_dma_buf;
    DMA1_Channel2->CNDTR = TX_DMA_WORDS;
    DMA1_Channel2->CCR = DMA_CCR_PL_1 | DMA_CCR_MSIZE_1 | DMA_CCR_PSIZE_1 | DMA_CCR_MINC | DMA_CCR_CIRC |
                         DMA_CCR_DIR | DMA_CCR_HTIE | DMA_CCR_TCIE;
    NVIC_SetPriority(DMA1_Channel2_IRQn, 5);
    NVIC_EnableIRQ(DMA1_Channel2_IRQn);
    DMA1_Channel2->CCR |= DMA_CCR_EN;

    TIM2->CR1 = 0;
    TIM2->PSC = 0;
    tx_phy_set_rate(chip_rate_hz);
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;
    TIM2->DIER = TIM_DIER_UDE; /* 갱신마다 DMA 요청 1개 = 칩 1개 */
    TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

/* ------------------------------------------------------------ SPI2 마스터 */
void spi2_init(void)
{
    gpio_cfg(GPIOB, 12, GP_OUT_PP);
    GPIOB->BSRR = 1u << 12; /* NSS 높음 */
    gpio_cfg(GPIOB, 13, GP_AF_PP);
    gpio_cfg(GPIOB, 14, GP_IN_FLOAT);
    gpio_cfg(GPIOB, 15, GP_AF_PP);
    /* 모드 0, MSB first, 32 MHz / 128 = 250 kHz, 소프트웨어 NSS */
    SPI2->CR1 = SPI_CR1_MSTR | SPI_CR1_BR_2 | SPI_CR1_BR_1 | SPI_CR1_SSM | SPI_CR1_SSI;
    SPI2->CR1 |= SPI_CR1_SPE;
}

void spi2_select(int on)
{
    GPIOB->BSRR = on ? (1u << (12 + 16)) : (1u << 12);
}

uint8_t spi2_xfer(uint8_t b)
{
    while (!(SPI2->SR & SPI_SR_TXE)) {
    }
    SPI2->DR = b;
    uint32_t t0 = DWT->CYCCNT;
    while (!(SPI2->SR & SPI_SR_RXNE)) {
        if (DWT->CYCCNT - t0 > CPU_HZ / 1000u) return 0xFF; /* 1 ms 시간 초과 */
    }
    return (uint8_t)SPI2->DR;
}

/* ------------------------------------------------------------ I2C1 마스터 (PB8/PB9 리맵) */
void i2c1_init(void)
{
    AFIO->MAPR |= AFIO_MAPR_I2C1_REMAP;
    gpio_cfg(GPIOB, 8, GP_AF_OD);
    gpio_cfg(GPIOB, 9, GP_AF_OD);
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;
    I2C1->CR2 = APB1_HZ / 1000000u;      /* 32 MHz */
    I2C1->CCR = APB1_HZ / (2u * 100000u); /* 표준 모드 100 kHz */
    I2C1->TRISE = APB1_HZ / 1000000u + 1u;
    I2C1->CR1 = I2C_CR1_PE;
}

static int i2c_wait(uint32_t flag_sr1)
{
    uint32_t t0 = DWT->CYCCNT;
    while (!(I2C1->SR1 & flag_sr1)) {
        if (I2C1->SR1 & I2C_SR1_AF) return -2; /* NACK */
        if (DWT->CYCCNT - t0 > CPU_HZ / 500u) return -1; /* 2 ms */
    }
    return 0;
}

static int i2c_fail(int code)
{
    I2C1->CR1 |= I2C_CR1_STOP;
    I2C1->SR1 = 0;
    if (code == -1) i2c1_init(); /* 버스 고착 복구 */
    return code;
}

int i2c1_write(uint8_t addr7, const uint8_t *p, size_t n)
{
    I2C1->CR1 |= I2C_CR1_START;
    if (i2c_wait(I2C_SR1_SB)) return i2c_fail(-1);
    I2C1->DR = (uint8_t)(addr7 << 1);
    int r = i2c_wait(I2C_SR1_ADDR);
    if (r) return i2c_fail(r);
    (void)I2C1->SR2;
    for (size_t i = 0; i < n; i++) {
        if ((r = i2c_wait(I2C_SR1_TXE))) return i2c_fail(r);
        I2C1->DR = p[i];
    }
    if ((r = i2c_wait(I2C_SR1_BTF))) return i2c_fail(r);
    I2C1->CR1 |= I2C_CR1_STOP;
    return 0;
}

/* RM0008 "N > 2 바이트 수신" 절차 (n >= 3) */
int i2c1_read(uint8_t addr7, uint8_t *p, size_t n)
{
    if (n < 3) return -3;
    I2C1->CR1 |= I2C_CR1_ACK | I2C_CR1_START;
    if (i2c_wait(I2C_SR1_SB)) return i2c_fail(-1);
    I2C1->DR = (uint8_t)((addr7 << 1) | 1u);
    int r = i2c_wait(I2C_SR1_ADDR);
    if (r) return i2c_fail(r);
    (void)I2C1->SR2;
    size_t i = 0;
    for (; i + 3 < n; i++) {
        if (i2c_wait(I2C_SR1_RXNE)) return i2c_fail(-1);
        p[i] = (uint8_t)I2C1->DR;
    }
    if (i2c_wait(I2C_SR1_BTF)) return i2c_fail(-1);
    I2C1->CR1 &= ~I2C_CR1_ACK;
    p[i++] = (uint8_t)I2C1->DR;
    if (i2c_wait(I2C_SR1_BTF)) return i2c_fail(-1);
    I2C1->CR1 |= I2C_CR1_STOP;
    p[i++] = (uint8_t)I2C1->DR;
    if (i2c_wait(I2C_SR1_RXNE)) return i2c_fail(-1);
    p[i] = (uint8_t)I2C1->DR;
    return 0;
}

/* ------------------------------------------------------------ ADC1 + DMA1 Ch1 (PA4) */
void adc_init(void)
{
    gpio_cfg(GPIOA, 4, GP_ANALOG);
    DMA1_Channel1->CCR = 0;
    DMA1_Channel1->CPAR = (uint32_t)&ADC1->DR;
    DMA1_Channel1->CMAR = (uint32_t)adc_buf;
    DMA1_Channel1->CNDTR = 16;
    DMA1_Channel1->CCR = DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0 | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;
    ADC1->SQR1 = 0;                     /* 변환 1개 */
    ADC1->SQR3 = 4;                     /* 채널 4 */
    ADC1->SMPR2 = 7u << (3u * 4u);      /* 239.5 사이클 샘플링 */
    ADC1->CR2 = ADC_CR2_ADON;
    delay_us(10);
    ADC1->CR2 |= ADC_CR2_RSTCAL;
    while (ADC1->CR2 & ADC_CR2_RSTCAL) {
    }
    ADC1->CR2 |= ADC_CR2_CAL;
    while (ADC1->CR2 & ADC_CR2_CAL) {
    }
    ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_CONT | ADC_CR2_DMA;
    ADC1->CR2 |= ADC_CR2_ADON; /* 두 번째 ADON = 변환 시작 */
}

uint16_t adc_pot_avg(void)
{
    uint32_t s = 0;
    for (unsigned i = 0; i < 16; i++) s += adc_buf[i];
    return (uint16_t)(s / 16u);
}

/* ------------------------------------------------------------ TIM3 PWM RGB */
void rgb_init(void)
{
    gpio_cfg(GPIOA, 6, GP_AF_PP);
    gpio_cfg(GPIOA, 7, GP_AF_PP);
    gpio_cfg(GPIOB, 0, GP_AF_PP);
    TIM3->PSC = 63;  /* 1 MHz */
    TIM3->ARR = 999; /* 1 kHz PWM */
    TIM3->CCMR1 = (6u << 4) | TIM_CCMR1_OC1PE | (6u << 12) | TIM_CCMR1_OC2PE; /* PWM 모드 1 */
    TIM3->CCMR2 = (6u << 4) | TIM_CCMR2_OC3PE;
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM3->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void rgb_set(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR1 = (uint32_t)r * 999u / 255u;
    TIM3->CCR2 = (uint32_t)g * 999u / 255u;
    TIM3->CCR3 = (uint32_t)b * 999u / 255u;
}

/* ------------------------------------------------------------ 버튼 PC13 → EXTI13 */
void button_init(void)
{
    gpio_cfg(GPIOC, 13, GP_IN_FLOAT); /* 보드에 외부 풀업 있음, 누르면 0 */
    AFIO->EXTICR[3] = (AFIO->EXTICR[3] & ~AFIO_EXTICR4_EXTI13) | AFIO_EXTICR4_EXTI13_PC;
    EXTI->FTSR |= EXTI_FTSR_TR13;
    EXTI->PR = EXTI_PR_PR13;
    EXTI->IMR |= EXTI_IMR_MR13;
    NVIC_SetPriority(EXTI15_10_IRQn, 7);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}
