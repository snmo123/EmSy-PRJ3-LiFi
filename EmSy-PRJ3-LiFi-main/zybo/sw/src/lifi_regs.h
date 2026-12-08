/*
 * lifi_regs.h — Zybo PL 주소·레지스터 정의 (zybo/rtl/lifi_rx_top.v 와 같아야 한다)
 * 실제 주소는 Vivado 스크립트가 만든 lifi_addrmap.h 를 우선 사용한다.
 */
#ifndef LIFI_REGS_H
#define LIFI_REGS_H

#if defined(__has_include)
#if __has_include("lifi_addrmap.h")
#include "lifi_addrmap.h"
#endif
#endif

#ifndef LIFI_RX_BASE
#define LIFI_RX_BASE 0x43C00000U
#endif
#ifndef LIFI_UARTLITE_BASE
#define LIFI_UARTLITE_BASE 0x42C00000U
#endif
#ifndef LIFI_GPIO_BASE
#define LIFI_GPIO_BASE 0x41200000U
#endif
#ifndef LIFI_IRQ_RX
#define LIFI_IRQ_RX 61U
#endif
#ifndef LIFI_IRQ_UARTLITE
#define LIFI_IRQ_UARTLITE 62U
#endif

/* ---- PL 광 수신기 ---- */
#define RX_ID 0x000U
#define RX_VERSION 0x004U
#define RX_CTRL 0x008U
#define RX_CTRL_EN (1U << 0)
#define RX_CTRL_FIXED (1U << 1)
#define RX_CTRL_INVERT (1U << 2)
#define RX_CTRL_IRQ_EN (1U << 3)
#define RX_CTRL_PERCEPTRON (1U << 4)
#define RX_CTRL_LOOPBACK (1U << 6)
#define RX_CTRL_CNT_CLEAR (1U << 8)
#define RX_TICK_DIV 0x00CU
#define RX_THR_CFG 0x010U /* [11:0] 고정 임계값 [15:12] ema_k [27:16] 최소 진폭 */
#define RX_STATUS 0x014U  /* [0] locked [1] carrier [2] in_frame [6:4] fifo [27:16] thr */
#define RX_SAMPLE 0x018U  /* [11:0] 미세 샘플 [27:16] LPF 원시값 (SW 복호기 입력) */
#define RX_AMP 0x01CU     /* [11:0] 진폭 [31:16] 퍼셉트론 마지막 내적 */
#define RX_CNT_FRAMES 0x020U
#define RX_CNT_ABORT 0x024U
#define RX_CNT_BADLEN 0x028U
#define RX_CNT_SFD 0x02CU
#define RX_CNT_OVF 0x030U
#define RX_CNT_VIOL 0x034U
#define RX_CNT_BITS 0x038U
#define RX_CNT_RAW 0x03CU
#define RX_FIFO_INFO 0x040U /* [5:0] 바이트 수 [8] 중단 [9] 유효 [14:12] 개수 */
#define RX_FIFO_TS 0x044U
#define RX_FIFO_POP 0x048U
#define RX_TIME_US 0x04CU
#define RX_GEN_CTRL 0x050U /* W: [0] start [14:8] 바이트 수, R: [0] busy */
#define RX_GEN_LEVEL 0x054U
#define RX_GEN_NOISE 0x058U /* [3:0] 잡음 2^n [7:4] ISI */
#define RX_GEN_DIV 0x05CU
#define RX_CAP_CTRL 0x060U /* W: [0] arm [1] 수동 트리거 [2] SFD 트리거, R: [0] armed [1] trig [2] done */
#define RX_CAP_WPTR 0x064U
#define RX_PERC_BIAS 0x068U
#define RX_SCRATCH 0x06CU
#define RX_CAPS 0x070U
#define RX_FIFO_DATA 0x100U
#define RX_PERC_W 0x200U
#define RX_GEN_BUF 0x300U
#define RX_CAP_DATA 0x1000U
#define RX_ID_VALUE 0x4C494649U /* 'LIFI' */

/* ---- HDMI 출력 (zybo/rtl/hdmi_scan_out.v), 주소는 lifi_addrmap.h 의 LIFI_HDMI_BASE ---- */
#define HD_ID 0x000U
#define HD_ID_VALUE 0x48444D49U /* 'HDMI' */
#define HD_CTRL 0x004U
#define HD_CTRL_EN (1U << 0)
#define HD_CTRL_BARS (1U << 1)
#define HD_STATUS 0x008U /* [0] HPD [1] MMCM locked [31:16] 프레임 수 */
#define HD_STATUS_HPD (1U << 0)
#define HD_STATUS_LOCKED (1U << 1)
#define HD_CLASS_RGB 0x00CU
#define HD_CONF 0x010U
#define HD_CELL 0x400U /* 256 x RGB444 */
#define HD_BMP 0x800U  /* 128 워드, 64x64 1bpp */

/* ---- AXI UART Lite ---- */
#define UL_RX_FIFO 0x0U
#define UL_TX_FIFO 0x4U
#define UL_STAT 0x8U
#define UL_CTRL 0xCU
#define UL_STAT_RX_VALID (1U << 0)
#define UL_STAT_TX_FULL (1U << 3)
#define UL_CTRL_RST_TX (1U << 0)
#define UL_CTRL_RST_RX (1U << 1)
#define UL_CTRL_INTR_EN (1U << 4)

/* ---- AXI GPIO ---- */
#define GPIO_DATA 0x0U  /* LED 4비트 */
#define GPIO2_DATA 0x8U /* [3:0] SW0..3 [7:4] BTN0..3 */

#define PL_CLK_HZ 100000000U

#endif
