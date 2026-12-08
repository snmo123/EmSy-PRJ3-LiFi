/* board.h — NUCLEO-F103RB 레지스터 수준 주변장치 (HAL 미사용) */
#ifndef BOARD_H
#define BOARD_H

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32f1xx.h"

#define CPU_HZ 64000000UL
#define APB1_HZ 32000000UL
#define APB2_HZ 64000000UL

/* ---- 핀 배정 (docs/WIRING.md) ----
 * PA8  (D7)   광 송신: 푸시풀 3.3 V → 레이저 모듈 S 직결, 또는 2N7000 게이트 (TIM2 갱신 + DMA → GPIOA->BSRR)
 * PA9  (D8)   USART1 TX → Zybo JE2 (W16)
 * PA10 (D2)   USART1 RX ← Zybo JE1 (V12)
 * PA2/PA3     USART2 = ST-LINK 가상 COM (통계 출력)
 * PA4  (A2)   가변저항 (ADC1_IN4, DMA1 Ch1)
 * PA6/PA7/PB0 RGB LED (TIM3 CH1/CH2/CH3 PWM)
 * PB12..15    SPI2 NSS(GPIO)/SCK/MISO/MOSI ↔ Uno D10/D13/D12/D11
 * PB8/PB9     I2C1 SCL/SDA (리맵) ↔ Uno A5/A4, 4.7 kΩ 풀업 → 5 V (FT 핀)
 * PC13        B1 사용자 버튼 (EXTI13) = MidLoad 켜고 끄기
 */
#define TX_PIN 8u /* GPIOA */

void board_init(void);
void dwt_init(void);
static inline uint32_t dwt_cycles(void) { return DWT->CYCCNT; }
static inline uint32_t cycles_to_us(uint32_t c) { return c / (CPU_HZ / 1000000UL); }
void delay_us(uint32_t us);

/* 콘솔 (USART2, 폴링) */
void con_putc(char c);
void con_puts(const char *s);
int mini_vsnprintf(char *buf, size_t n, const char *fmt, va_list ap);
int mini_snprintf(char *buf, size_t n, const char *fmt, ...);

/* 링크 UART (USART1) */
void link_uart_init(void);
void link_uart_send(const uint8_t *p, size_t n);

/* 송신 PHY: TIM2 갱신 → DMA1 Ch2 → GPIOA->BSRR */
#define TX_DMA_WORDS 128u /* 반 버퍼 64칩 × 2 */
extern uint32_t tx_dma_buf[TX_DMA_WORDS];
void tx_phy_init(uint32_t chip_rate_hz);
void tx_phy_set_rate(uint32_t chip_rate_hz);
static inline uint32_t tx_chip_on(void) { return 1u << TX_PIN; }         /* BSRR set → 3.3 V → 레이저 켜짐 */
static inline uint32_t tx_chip_off(void) { return 1u << (TX_PIN + 16u); } /* BSRR reset → 0 V → 레이저 꺼짐 */

/* SPI2 마스터 (Uno 슬레이브에서 그림 조각 읽기) */
void spi2_init(void);
void spi2_select(int on);
uint8_t spi2_xfer(uint8_t b);

/* I2C1 마스터 (Uno 설정/상태) */
void i2c1_init(void);
int i2c1_write(uint8_t addr7, const uint8_t *p, size_t n);
int i2c1_read(uint8_t addr7, uint8_t *p, size_t n);

/* ADC1 + DMA (가변저항) */
void adc_init(void);
uint16_t adc_pot_avg(void);

/* TIM3 PWM RGB */
void rgb_init(void);
void rgb_set(uint8_t r, uint8_t g, uint8_t b);

/* 버튼 EXTI13 */
void button_init(void);

#endif
