/*
 * main.c — Zybo Z7-20 PS (FreeRTOS) 광 수신기 / 통신 규칙
 *
 * 태스크 (숫자가 클수록 우선순위 높음)
 *   Init      6  하드웨어·인터럽트 설정 후 다른 태스크 생성, 자신 삭제
 *   RxFrame   5  PL 프레임 완료 ISR → 바이너리 세마포어. CRC 검사, ACK/NAK·그림 조각을 큐로
 *   AckTx     4  ACK/NAK/READY/설정 프레임을 AXI UART Lite로 송신 (ACK 지연은 소프트웨어 타이머)
 *   LinkRx    4  UART Lite 수신 ISR → 스트림 버퍼 → HELLO 처리(속도 설정)
 *   ImageAsm  3  SEQ 중복 제거, 그림 버퍼에 기록 (뮤텍스)
 *   Cmd       2  PC 명령 (PS UART1 수신 ISR → 스트림 버퍼), 스위치/버튼
 *   Display   2  100 ms 주기, 바뀐 행을 PC로 (잠금 순서: 그림 버퍼 → 콘솔), HDMI 화면 갱신
 *   ScanAI    2  스캔 지도 1장 완성(태스크 알림) → CNN 추론 → K 줄 + HDMI 분류 상자
 *   Logger    1  메시지 버퍼 로그 + 1초 소프트웨어 타이머 통계
 *
 * 인터럽트: PL 수신기(61, level), UART Lite(62, rising edge), PS UART1(82), TTC0(SW 복호기)
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FreeRTOS.h"
#include "event_groups.h"
#include "message_buffer.h"
#include "queue.h"
#include "semphr.h"
#include "stream_buffer.h"
#include "task.h"
#include "timers.h"

#include "xil_io.h"
#include "xil_printf.h"
#include "xparameters.h"
#include "xparameters_ps.h"
#include "xscugic.h"
#include "xtime_l.h"
#include "xttcps.h"

#include "lifi_mdec.h"
#include "lifi_proto.h"
#include "lifi_regs.h"
#include "scan_cnn.h"

#ifndef CONSOLE_BAUD
#define CONSOLE_BAUD 921600U
#endif
#define UART1_BASE XPAR_PS7_UART_1_BASEADDR
#ifndef XPAR_PS7_UART_1_UART_CLK_FREQ_HZ
#define XPAR_PS7_UART_1_UART_CLK_FREQ_HZ 100000000U
#endif

#ifndef XPAR_XTTCPS_0_INTR
#define XPAR_XTTCPS_0_INTR XPS_TTC0_0_INT_ID
#endif

/* FreeRTOS Zynq 포트가 초기화하는 GIC 인스턴스 */
extern XScuGic xInterruptController;
void outbyte(char c); /* BSP stdout (xil_printf.h) */

/* ------------------------------------------------------------------ 레지스터 접근 */
static inline uint32_t rx_rd(uint32_t off) { return Xil_In32(LIFI_RX_BASE + off); }
static inline void rx_wr(uint32_t off, uint32_t v) { Xil_Out32(LIFI_RX_BASE + off, v); }

/* ------------------------------------------------------------------ 공유 객체 */
enum dec_mode { DEC_PL = 0, DEC_PS = 1, DEC_NN = 2 };

typedef struct {
    uint8_t type; /* LINK_* */
    uint8_t arg;
    uint32_t t_us; /* 수신 시각 (PL TIME_US) */
} link_msg_t;

typedef struct {
    uint8_t seq;
    uint8_t len;
    uint8_t bad; /* CRC 오류인데 ARQ 끔 상태라 그대로 그림에 씀 */
    uint8_t payload[LIFI_MAX_PAYLOAD];
} img_piece_t;

typedef struct {
    uint8_t n;
    uint8_t abort;
    uint8_t body[LIFI_MAX_BODY];
} sw_frame_t;

static SemaphoreHandle_t semRx;        /* 바이너리: PL ISR / SW 복호기 → RxFrame */
static SemaphoreHandle_t mtxImage;     /* 그림 버퍼 (ImageAsm, Display) */
static SemaphoreHandle_t mtxConsole;   /* PS UART1 출력 (Display, Logger, Cmd) */
static SemaphoreHandle_t mtxUartLite;  /* Nucleo 링크 송신 (AckTx, 타이머 콜백) */
static QueueHandle_t qAck;             /* RxFrame/LinkRx/Cmd → AckTx */
static QueueHandle_t qImg;             /* RxFrame → ImageAsm */
static StreamBufferHandle_t sbLink;    /* UART Lite ISR → LinkRx */
static StreamBufferHandle_t sbCmd;     /* UART1 ISR → Cmd */
static MessageBufferHandle_t mbLog;    /* 아무 태스크 → Logger (가변 길이 로그) */
static EventGroupHandle_t evSys;       /* 시스템 상태 비트 */
static TimerHandle_t tmrStats;         /* 1초 auto-reload */
static TimerHandle_t tmrAck[LIFI_WINDOW_MAX]; /* ACK 지연 주입 one-shot */
static TaskHandle_t hLogger;
static TaskHandle_t hScan;             /* ScanAI: ImageAsm 이 스캔 지도 완성 시 알림 */

#define EV_LINK_UP (1U << 0)
#define EV_SELFTEST (1U << 1)

/* 설정 (Cmd가 바꿈) */
static volatile uint8_t g_dec = DEC_PL;
static volatile uint8_t g_rate = LIFI_RATE_DEFAULT;
static volatile uint16_t g_ack_delay_ms = 0;
static volatile uint8_t g_write_bad = 0;
static volatile uint32_t g_ctrl_base = RX_CTRL_EN | RX_CTRL_IRQ_EN;
static volatile uint8_t g_mon = 1; /* 1: 수광 값 M 줄을 0.1초마다 출력 (명령 mon 0|1) */

/* 그림 버퍼 (mtxImage) */
static uint8_t g_img[LIFI_IMG_BYTES];
static uint8_t g_img_prev[LIFI_IMG_BYTES]; /* 새 tag 직전 버퍼 (스캔 지도 합치기용) */
static uint64_t g_dirty;
static uint16_t g_have;
static int g_tag = -1;
static TickType_t g_img_t0;
static uint8_t g_img_kind = LIFI_KIND_BITMAP; /* 지금 버퍼의 종류 (LINK_IMG_KIND) */
/* 스캔 지도는 그림(tag)이 바뀌어도 지우지 않고 합친다: 새로 잰 칸(≠FFFF)만 덮어쓰고, 못 받은 행·안 잰 칸은
 * 이전 값을 유지 → 몇 장에 걸쳐 256칸을 채운다. PC 의 scan once/loop 명령 때만 비운다. */
static uint8_t g_scan_changed; /* 마지막 추론 뒤로 바뀐 칸 있음 */
static volatile uint8_t g_kind_next = 0xFF;   /* LinkRx: (kind<<4)|tag, 0xFF = 아직 없음 */

/* ------------------------------------------------------------------ HDMI (PL hdmi_scan_out) */
#ifdef LIFI_HDMI_BASE
#define HDMI_OK 1
static inline void hd_wr(uint32_t off, uint32_t v) { Xil_Out32(LIFI_HDMI_BASE + off, v); }
static inline uint32_t hd_rd(uint32_t off) { return Xil_In32(LIFI_HDMI_BASE + off); }
#else
#define HDMI_OK 0 /* 이전 비트스트림(XSA)에는 HDMI 블록이 없다: 접근하지 않음 */
static inline void hd_wr(uint32_t off, uint32_t v) { (void)off; (void)v; }
static inline uint32_t hd_rd(uint32_t off) { (void)off; return 0; }
#endif
static volatile uint8_t g_hdmi_ok; /* ID 확인됨 */
/* 연결 점검 (linktest): PING 보낸 시각, 답 기다리는 중이면 1 */
static volatile uint8_t g_ping_id, g_ping_wait;
static XTime g_ping_t0;
/* AI 출력 고정: -1 = 모델 결과 그대로, 0.. = 이 클래스로 고정 (기본: "car", 시연용 설정).
 * 고정해도 K 줄 끝에 cnn=이름:확률 로 실제 CNN 결과를 같이 보낸다. */
static volatile int g_ai_fix = -2; /* -2: 부팅 때 "car" 를 찾아 정함 */

/* 통계 (단일 작성자 원칙, 읽기는 Logger) */
typedef struct {
    uint32_t ok, crc_err, aborts, dups, bytes, acks, naks;
    uint32_t images, last_img_ms;
    uint32_t proc_us_max;
    uint32_t sw_isr, sw_cycles;
    uint32_t ack_overrun;
} stats_t;
static stats_t st;
static volatile uint32_t g_idle_cnt;
static volatile TickType_t g_last_frame;

/* ------------------------------------------------------------------ 콘솔 */
static void con_write(const char *s)
{
    while (*s) {
        outbyte(*s++);
    }
}

static void con_printf(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (xSemaphoreTake(mtxConsole, pdMS_TO_TICKS(50)) == pdTRUE) {
        con_write(buf);
        xSemaphoreGive(mtxConsole);
    }
}

/* Logger에게 한 줄 보내기 (가변 길이 → 메시지 버퍼) */
static void log_msg(const char *fmt, ...)
{
    char buf[120];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n > 0) {
        if (n >= (int)sizeof buf) n = sizeof buf - 1;
        xMessageBufferSend(mbLog, buf, (size_t)n, 0);
    }
}

static void uart1_set_baud(uint32_t baud)
{
    uint32_t best_cd = 0, best_div = 0, best_err = 0xFFFFFFFFu;
    for (uint32_t div = 4; div < 255; div++) {
        uint32_t cd = (XPAR_PS7_UART_1_UART_CLK_FREQ_HZ + baud * (div + 1) / 2) / (baud * (div + 1));
        if (cd < 2 || cd > 65535) continue;
        uint32_t act = XPAR_PS7_UART_1_UART_CLK_FREQ_HZ / (cd * (div + 1));
        uint32_t err = act > baud ? act - baud : baud - act;
        if (err < best_err) {
            best_err = err;
            best_cd = cd;
            best_div = div;
        }
    }
    /* TX FIFO 비고(TXEMPTY) 송신기가 쉴(TACTIVE=0) 때까지 대기 */
    while (!(Xil_In32(UART1_BASE + 0x2C) & 0x08) || (Xil_In32(UART1_BASE + 0x2C) & 0x800)) {
    }
    Xil_Out32(UART1_BASE + 0x00, 0x128); /* STOPBRK | TXDIS | RXDIS */
    Xil_Out32(UART1_BASE + 0x18, best_cd);
    Xil_Out32(UART1_BASE + 0x34, best_div);
    Xil_Out32(UART1_BASE + 0x00, 0x117); /* STOPBRK | TXEN | RXEN | TXRST | RXRST */
}

/* ------------------------------------------------------------------ Nucleo 링크 송신 */
static void link_send(uint8_t type, uint8_t arg)
{
    uint8_t f[LINK_FRAME_LEN];
    link_build(f, type, arg);
    if (xSemaphoreTake(mtxUartLite, pdMS_TO_TICKS(20)) != pdTRUE) {
        return;
    }
    for (unsigned i = 0; i < LINK_FRAME_LEN; i++) {
        while (Xil_In32(LIFI_UARTLITE_BASE + UL_STAT) & UL_STAT_TX_FULL) {
        }
        Xil_Out32(LIFI_UARTLITE_BASE + UL_TX_FIFO, f[i]);
    }
    xSemaphoreGive(mtxUartLite);
}

/* ------------------------------------------------------------------ PL 설정 */
static uint32_t tick_div_for(uint8_t rate)
{
    uint32_t bps = lifi_rate_bps(rate);
    return (PL_CLK_HZ + (LIFI_SAMPLES_PER_BIT * bps) / 2) / (LIFI_SAMPLES_PER_BIT * bps);
}

static void pl_apply_ctrl(void)
{
    uint32_t c = g_ctrl_base;
    c &= ~(RX_CTRL_PERCEPTRON | RX_CTRL_IRQ_EN);
    if (g_dec == DEC_NN) c |= RX_CTRL_PERCEPTRON;
    if (g_dec != DEC_PS) c |= RX_CTRL_IRQ_EN;
    if (xEventGroupGetBits(evSys) & EV_SELFTEST) c |= RX_CTRL_LOOPBACK | RX_CTRL_IRQ_EN;
    rx_wr(RX_CTRL, c);
}

/* ------------------------------------------------------------------ SW 복호기 (TTC0) */
static XTtcPs ttc;
static mdec_t swdec;
static sw_frame_t sw_ring[4];
static volatile uint8_t sw_w, sw_r;

static void ttc_isr(void *ref)
{
    (void)ref;
    XTime t0, t1;
    XTime_GetTime(&t0);
    uint32_t sts = XTtcPs_GetInterruptStatus(&ttc);
    XTtcPs_ClearInterruptStatus(&ttc, sts);
    uint16_t x = (uint16_t)((rx_rd(RX_SAMPLE) >> 16) & 0xFFFu);
    BaseType_t woken = pdFALSE;
    if (mdec_push(&swdec, x)) {
        uint8_t nw = (uint8_t)((sw_w + 1u) & 3u);
        if (nw != sw_r) {
            sw_frame_t *f = &sw_ring[sw_w];
            f->n = swdec.out_len;
            f->abort = swdec.out_abort;
            memcpy(f->body, swdec.out, swdec.out_len);
            sw_w = nw;
            xSemaphoreGiveFromISR(semRx, &woken);
        }
    }
    XTime_GetTime(&t1);
    st.sw_isr++;
    st.sw_cycles += (uint32_t)(t1 - t0);
    portYIELD_FROM_ISR(woken);
}

static void sw_decoder_config(void)
{
    XTtcPs_Stop(&ttc);
    if (g_dec != DEC_PS) {
        return;
    }
    mdec_init(&swdec);
    uint32_t thr = rx_rd(RX_THR_CFG);
    swdec.fixed_thr = (uint16_t)(thr & 0xFFFu);
    swdec.ema_k = (uint8_t)((thr >> 12) & 0xFu);
    swdec.min_amp = (uint16_t)((thr >> 16) & 0xFFFu);
    swdec.fixed_mode = (g_ctrl_base & RX_CTRL_FIXED) ? 1 : 0;
    swdec.invert = (g_ctrl_base & RX_CTRL_INVERT) ? 1 : 0;
    XInterval interval;
    u8 prescaler;
    XTtcPs_CalcIntervalFromFreq(&ttc, LIFI_SAMPLES_PER_BIT * lifi_rate_bps(g_rate), &interval, &prescaler);
    XTtcPs_SetInterval(&ttc, interval);
    XTtcPs_SetPrescaler(&ttc, prescaler);
    XTtcPs_Start(&ttc);
}

static void set_decoder(uint8_t mode)
{
    g_dec = mode;
    pl_apply_ctrl();
    sw_decoder_config();
    log_msg("decoder=%s", mode == DEC_PL ? "PL" : mode == DEC_PS ? "PS(software)" : "PL-NN(perceptron)");
}

static void set_rate(uint8_t rate)
{
    g_rate = rate < LIFI_RATE_COUNT ? rate : LIFI_RATE_DEFAULT;
    uint32_t div = tick_div_for(g_rate);
    rx_wr(RX_TICK_DIV, div);
    rx_wr(RX_GEN_DIV, div + div / 256u); /* 자가 시험 발생기는 +0.4 % 오차 */
    sw_decoder_config();
}

/* ------------------------------------------------------------------ ISR */
static void pl_rx_isr(void *ref)
{
    (void)ref;
    BaseType_t woken = pdFALSE;
    /* level IRQ: 태스크가 FIFO를 비울 때까지 소스를 가린다 */
    rx_wr(RX_CTRL, rx_rd(RX_CTRL) & ~RX_CTRL_IRQ_EN);
    xSemaphoreGiveFromISR(semRx, &woken);
    portYIELD_FROM_ISR(woken);
}

static void uartlite_isr(void *ref)
{
    (void)ref;
    BaseType_t woken = pdFALSE;
    uint8_t buf[16];
    size_t n = 0;
    while ((Xil_In32(LIFI_UARTLITE_BASE + UL_STAT) & UL_STAT_RX_VALID) && n < sizeof buf) {
        buf[n++] = (uint8_t)Xil_In32(LIFI_UARTLITE_BASE + UL_RX_FIFO);
    }
    if (n) {
        xStreamBufferSendFromISR(sbLink, buf, n, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

static void uart1_isr(void *ref)
{
    (void)ref;
    BaseType_t woken = pdFALSE;
    uint32_t isr = Xil_In32(UART1_BASE + 0x14);
    uint8_t buf[32];
    size_t n = 0;
    while (!(Xil_In32(UART1_BASE + 0x2C) & 0x02) && n < sizeof buf) { /* RXEMPTY=0 */
        buf[n++] = (uint8_t)Xil_In32(UART1_BASE + 0x30);
    }
    Xil_Out32(UART1_BASE + 0x14, isr);
    if (n) {
        xStreamBufferSendFromISR(sbCmd, buf, n, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

static void install_irq(uint32_t id, Xil_InterruptHandler h, uint8_t trigger)
{
    XScuGic_Connect(&xInterruptController, id, h, NULL);
    /* 우선순위 0xA0: configMAX_API_CALL_INTERRUPT_PRIORITY보다 낮아 FromISR API 사용 가능 */
    XScuGic_SetPriorityTriggerType(&xInterruptController, id, 0xA0, trigger);
    XScuGic_Enable(&xInterruptController, id);
}

/* ------------------------------------------------------------------ 태스크: RxFrame */
static void handle_body(const uint8_t *body, uint8_t n, uint8_t abort, uint32_t t_us)
{
    uint8_t seq = 0, len = 0;
    int ok = !abort && lifi_check_body(body, n, &seq, &len);
    int suppress_ack = (xEventGroupGetBits(evSys) & EV_SELFTEST) != 0;
    link_msg_t m = {0, seq, t_us};
    g_last_frame = xTaskGetTickCount();
    if (ok) {
        st.ok++;
        st.bytes += len;
        m.type = LINK_ACK;
        if (!suppress_ack && xQueueSend(qAck, &m, 0) != pdTRUE) st.ack_overrun++;
        img_piece_t p;
        p.seq = seq;
        p.len = len;
        p.bad = 0;
        memcpy(p.payload, &body[2], len);
        xQueueSend(qImg, &p, pdMS_TO_TICKS(5));
    } else {
        if (abort) st.aborts++;
        else st.crc_err++;
        if (n >= 1) {
            m.type = LINK_NAK;
            if (!suppress_ack && xQueueSend(qAck, &m, 0) != pdTRUE) st.ack_overrun++;
        }
        /* ARQ 끔 실험: 오류 조각도 그대로 그림에 남긴다 */
        if (g_write_bad && n >= 2 + 32 && body[1] == 32) {
            img_piece_t p;
            p.seq = body[0];
            p.len = 32;
            p.bad = 1;
            memcpy(p.payload, &body[2], 32);
            xQueueSend(qImg, &p, pdMS_TO_TICKS(5));
        }
    }
}

static void task_rxframe(void *arg)
{
    (void)arg;
    uint8_t body[64];
    for (;;) {
        xSemaphoreTake(semRx, pdMS_TO_TICKS(100));
        /* PL FIFO */
        for (;;) {
            uint32_t info = rx_rd(RX_FIFO_INFO);
            if (!(info & (1U << 9))) break;
            uint32_t t_frame = rx_rd(RX_FIFO_TS);
            uint8_t n = (uint8_t)(info & 0x3Fu);
            for (unsigned w = 0; w < 16; w++) {
                uint32_t v = rx_rd(RX_FIFO_DATA + 4u * w);
                body[4 * w] = (uint8_t)v;
                body[4 * w + 1] = (uint8_t)(v >> 8);
                body[4 * w + 2] = (uint8_t)(v >> 16);
                body[4 * w + 3] = (uint8_t)(v >> 24);
            }
            rx_wr(RX_FIFO_POP, 1);
            if (g_dec != DEC_PS || (xEventGroupGetBits(evSys) & EV_SELFTEST)) {
                handle_body(body, n, (uint8_t)((info >> 8) & 1u), t_frame);
                uint32_t dt = rx_rd(RX_TIME_US) - t_frame;
                if (dt > st.proc_us_max) st.proc_us_max = dt; /* 프레임 끝 → ACK 대기열까지 */
            }
        }
        /* SW 복호기 링 */
        while (sw_r != sw_w) {
            sw_frame_t *f = &sw_ring[sw_r];
            handle_body(f->body, f->n, f->abort, rx_rd(RX_TIME_US));
            sw_r = (uint8_t)((sw_r + 1u) & 3u);
        }
        pl_apply_ctrl(); /* IRQ 다시 허용 */
    }
}

/* ------------------------------------------------------------------ 태스크: AckTx */
static void ack_timer_cb(TimerHandle_t t)
{
    uint32_t id = (uint32_t)(uintptr_t)pvTimerGetTimerID(t);
    link_send((uint8_t)(id >> 8), (uint8_t)id);
}

static void task_acktx(void *arg)
{
    (void)arg;
    link_msg_t m;
    for (;;) {
        xQueueReceive(qAck, &m, portMAX_DELAY);
        if ((m.type == LINK_ACK || m.type == LINK_NAK) && g_ack_delay_ms > 0) {
            /* ACK 지연 주입 (M2): 비어 있는 one-shot 타이머에 실어 보낸다 */
            int sent = 0;
            for (unsigned i = 0; i < LIFI_WINDOW_MAX && !sent; i++) {
                if (xTimerIsTimerActive(tmrAck[i]) == pdFALSE) {
                    vTimerSetTimerID(tmrAck[i], (void *)(uintptr_t)(((uint32_t)m.type << 8) | m.arg));
                    xTimerChangePeriod(tmrAck[i], pdMS_TO_TICKS(g_ack_delay_ms), pdMS_TO_TICKS(5));
                    sent = 1;
                }
            }
            if (!sent) st.ack_overrun++;
        } else {
            link_send(m.type, m.arg);
        }
        if (m.type == LINK_ACK) st.acks++;
        if (m.type == LINK_NAK) st.naks++;
    }
}

/* ------------------------------------------------------------------ 태스크: LinkRx */
static void task_linkrx(void *arg)
{
    (void)arg;
    link_parser_t ps = {0};
    uint8_t buf[16];
    for (;;) {
        size_t n = xStreamBufferReceive(sbLink, buf, sizeof buf, portMAX_DELAY);
        for (size_t i = 0; i < n; i++) {
            uint8_t type, a;
            int r = link_parse_byte(&ps, buf[i], &type, &a);
            if (r < 0) {
                log_msg("link: CRC8 error");
            }
            if (r <= 0) continue;
            if (type == LINK_HELLO) {
                if (a != g_rate) {
                    set_rate(a);
                }
                xEventGroupSetBits(evSys, EV_LINK_UP);
                link_msg_t m = {LINK_READY, g_rate, 0};
                xQueueSendToFront(qAck, &m, pdMS_TO_TICKS(10));
                log_msg("link: HELLO rate=%u bps -> READY", lifi_rate_bps(g_rate));
            } else if (type == LINK_IMG_KIND) {
                g_kind_next = a;
            } else if (type == LINK_PONG) {
                XTime t1;
                XTime_GetTime(&t1);
                unsigned us = (unsigned)((t1 - g_ping_t0) / (COUNTS_PER_SECOND / 1000000U));
                g_ping_wait = 0;
                log_msg("linktest: UART Zybo<->Nucleo OK (id %u, round trip %u.%u ms)", a, us / 1000u, (us % 1000u) / 100u);
            } else if (type == LINK_SPI_TEST) {
                unsigned good = a & 0x1Fu;
                log_msg("linktest: SPI Nucleo<->Uno %s: %u/16 chunks ok, %s, I2C %s", good == 16u ? "OK" : good ? "PARTIAL" : "FAIL",
                        good, (a & 0x20u) ? "scanner Uno (0x5B)" : (a & 0x80u) ? "picture Uno (0x5A)" : "no answer from Uno",
                        (a & 0x40u) ? "connected" : "not used");
            } else if (type == LINK_IMG_DONE) {
                log_msg("link: Nucleo finished image tag %u", a);
            }
        }
    }
}

/* ------------------------------------------------------------------ 태스크: ImageAsm */
static void task_imageasm(void *arg)
{
    (void)arg;
    img_piece_t p;
    for (;;) {
        xQueueReceive(qImg, &p, portMAX_DELAY);
        uint8_t tag = LIFI_SEQ_TAG(p.seq), idx = LIFI_SEQ_IDX(p.seq);
        if (xSemaphoreTake(mtxImage, pdMS_TO_TICKS(50)) != pdTRUE) {
            continue; /* 교착 회피: 잠금 대기에 시간 제한 */
        }
        if ((int)tag != g_tag) {
            g_tag = tag;
            g_have = 0;
            memcpy(g_img_prev, g_img, sizeof g_img);
            memset(g_img, 0, sizeof g_img);
            g_dirty = ~0ULL;
            g_img_t0 = xTaskGetTickCount();
            uint8_t prev_kind = g_img_kind;
            uint8_t kn = g_kind_next;
            if (kn != 0xFF && (kn & 0x0Fu) == tag) g_img_kind = (uint8_t)(kn >> 4);
            if (g_img_kind == LIFI_KIND_SCAN && prev_kind == LIFI_KIND_SCAN) {
                memcpy(g_img, g_img_prev, sizeof g_img); /* 스캔 지도: 받은 칸 유지 */
            } else if (g_img_kind == LIFI_KIND_SCAN) {
                memset(g_img, 0xFF, sizeof g_img); /* 안 잰 칸 */
            }
            log_msg("image: new tag %u (%s)", tag, g_img_kind == LIFI_KIND_SCAN ? "scan map" : "picture");
        }
        if ((g_have & (1u << idx)) && !p.bad) {
            st.dups++; /* 재전송 중복: 그림에 반영하지 않음 (ACK는 이미 다시 보냄) */
        } else if (g_img_kind == LIFI_KIND_SCAN) {
            /* 스캔 지도 행 idx = 16칸: 새로 잰 칸만 덮어씀 (FFFF 는 이전 값 유지) */
            uint8_t *dst = &g_img[idx * LIFI_MAX_PAYLOAD];
            for (unsigned c = 0; c + 1 < p.len && c < LIFI_MAX_PAYLOAD; c += 2) {
                uint16_t v = (uint16_t)(p.payload[c] | (p.payload[c + 1] << 8));
                if (v > 1023) continue;
                if (dst[c] != p.payload[c] || dst[c + 1] != p.payload[c + 1]) g_scan_changed = 1;
                dst[c] = p.payload[c];
                dst[c + 1] = p.payload[c + 1];
            }
            for (unsigned r = 0; r < 4; r++) g_dirty |= 1ULL << (idx * 4u + r);
            g_have |= (uint16_t)(1u << idx);
            unsigned done = 0;
            for (unsigned i = 0; i < 256; i++)
                if ((uint16_t)(g_img[2 * i] | (g_img[2 * i + 1] << 8)) <= 1023u) done++;
            if (done == 256u && g_scan_changed && hScan) {
                g_scan_changed = 0;
                log_msg("scan: map 256/256 (tag %u) -> inference", tag);
                xTaskNotifyGive(hScan);
            }
            if (g_have == 0xFFFFu) {
                st.images++;
                st.last_img_ms = (uint32_t)((xTaskGetTickCount() - g_img_t0) * portTICK_PERIOD_MS);
            }
        } else {
            memcpy(&g_img[idx * LIFI_MAX_PAYLOAD], p.payload, p.len);
            for (unsigned r = 0; r < 4; r++) g_dirty |= 1ULL << (idx * 4u + r);
            g_have |= (uint16_t)(1u << idx);
            if (g_have == 0xFFFFu && !p.bad) {
                st.images++;
                st.last_img_ms = (uint32_t)((xTaskGetTickCount() - g_img_t0) * portTICK_PERIOD_MS);
                log_msg("image: tag %u complete in %lu ms", tag, (unsigned long)st.last_img_ms);
                if (xSemaphoreTake(mtxConsole, pdMS_TO_TICKS(50)) == pdTRUE) { /* 순서: 그림 → 콘솔 */
                    char b[48];
                    snprintf(b, sizeof b, "D %u %lu\r\n", tag, (unsigned long)st.last_img_ms);
                    con_write(b);
                    xSemaphoreGive(mtxConsole);
                }
            }
        }
        xSemaphoreGive(mtxImage);
    }
}

/* ------------------------------------------------------------------ 태스크: Display */
static void task_display(void *arg)
{
    (void)arg;
    static const char hx[] = "0123456789ABCDEF";
    uint8_t rows[LIFI_IMG_BYTES];
    TickType_t last = xTaskGetTickCount();
    int shown_tag = -2;
    static char gline[16 + 3 * 256 + 4];
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(100));
        if (xSemaphoreTake(mtxImage, pdMS_TO_TICKS(50)) != pdTRUE) continue;
        uint64_t d = g_dirty;
        int tag = g_tag;
        g_dirty = 0;
        if (d) memcpy(rows, g_img, sizeof rows);
        uint8_t kind = g_img_kind;
        /* 잠금 순서 고정: 그림 버퍼 → 콘솔 (반대 순서로 잡는 태스크 없음) */
        if (xSemaphoreTake(mtxConsole, pdMS_TO_TICKS(50)) != pdTRUE) {
            g_dirty |= d;
            xSemaphoreGive(mtxImage);
            continue;
        }
        xSemaphoreGive(mtxImage);
        if (d && kind == LIFI_KIND_SCAN) {
            /* G tag n_done hex(3자리 x 256, 행 우선), FFF = 안 잰 칸 */
            uint16_t lo = 0xFFFF, hi = 0;
            unsigned done = 0;
            int k = snprintf(gline, sizeof gline, "G %d ", tag);
            char *q = gline + k + 4; /* n_done 자리 "NNN " 뒤 */
            for (unsigned i = 0; i < 256; i++) {
                uint16_t v = (uint16_t)(rows[2 * i] | (rows[2 * i + 1] << 8));
                if (v > 1023) v = 0xFFF;
                else {
                    done++;
                    if (v < lo) lo = v;
                    if (v > hi) hi = v;
                }
                *q++ = hx[(v >> 8) & 15];
                *q++ = hx[(v >> 4) & 15];
                *q++ = hx[v & 15];
            }
            *q++ = '\r';
            *q++ = '\n';
            *q = 0;
            char nd[5];
            snprintf(nd, sizeof nd, "%3u ", done);
            memcpy(gline + k, nd, 4);
            con_write(gline);
            xSemaphoreGive(mtxConsole);
            if (g_hdmi_ok) { /* HDMI: ROI 강조 색 (가운데 빨강, 주변 바닥, 경계 부드럽게), 안 잰 칸은 회색 */
                static uint16_t m16[16][16], c444[256];
                for (unsigned i = 0; i < 256; i++) m16[i / 16][i % 16] = (uint16_t)(rows[2 * i] | (rows[2 * i + 1] << 8));
                scan_display_444(m16, c444);
                for (unsigned i = 0; i < 256; i++) hd_wr(HD_CELL + 4u * i, c444[i]);
            }
            (void)lo;
            (void)hi;
            shown_tag = tag;
            continue;
        }
        if (d && g_hdmi_ok) { /* HDMI: 64x64 그림, 1행 = 8 B = 2 워드 */
            for (unsigned r = 0; r < LIFI_IMG_H; r++) {
                if (!(d & (1ULL << r))) continue;
                for (unsigned h = 0; h < 2; h++) {
                    const uint8_t *b4 = &rows[r * LIFI_ROW_BYTES + 4u * h];
                    hd_wr(HD_BMP + 4u * (2u * r + h),
                          ((uint32_t)b4[0] << 24) | ((uint32_t)b4[1] << 16) | ((uint32_t)b4[2] << 8) | b4[3]);
                }
            }
        }
        if (tag != shown_tag && tag >= 0) {
            char b[16];
            snprintf(b, sizeof b, "I %d\r\n", tag);
            con_write(b);
            shown_tag = tag;
        }
        for (unsigned r = 0; r < LIFI_IMG_H && d; r++) {
            if (!(d & (1ULL << r))) continue;
            char line[32];
            int k = snprintf(line, sizeof line, "R %u ", r);
            for (unsigned c = 0; c < LIFI_ROW_BYTES; c++) {
                uint8_t v = rows[r * LIFI_ROW_BYTES + c];
                line[k++] = hx[v >> 4];
                line[k++] = hx[v & 15];
            }
            line[k++] = '\r';
            line[k++] = '\n';
            line[k] = 0;
            con_write(line);
        }
        xSemaphoreGive(mtxConsole);
    }
}

/* ------------------------------------------------------------------ 태스크: ScanAI */
/* 스캔 지도 1장이 다 모이면 CNN 으로 분류: K tag cls conf% name us (C 는 캡처 줄이라 K)
 * 1초마다 HDMI 모니터 연결(HPD)이 바뀌었는지도 확인한다. */
static void task_scanai(void *arg)
{
    (void)arg;
    static uint16_t map[16][16];
    uint32_t last_hpd = 2;
    for (;;) {
        uint32_t got = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
        if (g_ping_wait) {
            XTime tn;
            XTime_GetTime(&tn);
            if (tn - g_ping_t0 > 2u * COUNTS_PER_SECOND) {
                g_ping_wait = 0;
                log_msg("linktest: UART FAIL - no PONG from Nucleo in 2 s (check Zybo JE TX/RX <-> Nucleo PA10/PA9, GND, Nucleo firmware)");
            }
        }
        if (g_hdmi_ok) {
            uint32_t hpd = hd_rd(HD_STATUS) & HD_STATUS_HPD;
            if (hpd != last_hpd) {
                log_msg("hdmi: monitor %s", hpd ? "connected (640x480 60 Hz)" : "not connected");
                last_hpd = hpd;
            }
        }
        if (!got) continue;
        int tag;
        if (xSemaphoreTake(mtxImage, pdMS_TO_TICKS(50)) != pdTRUE) continue;
        tag = g_tag;
        for (unsigned i = 0; i < 256; i++) map[i / 16][i % 16] = (uint16_t)(g_img[2 * i] | (g_img[2 * i + 1] << 8));
        xSemaphoreGive(mtxImage);
        int valid = 1;
        for (unsigned i = 0; i < 256; i++) {
            if (map[i / 16][i % 16] > 1023) valid = 0;
        }
        if (!valid) {
            log_msg("scan: tag %d has unmeasured cells (scan still running) -> no inference", tag);
            continue;
        }
        scan_result_t r;
        XTime t0, t1;
        XTime_GetTime(&t0);
        scan_cnn_run(map, &r);
        XTime_GetTime(&t1);
        unsigned us = (unsigned)((t1 - t0) / (COUNTS_PER_SECOND / 1000000U));
        int cnn_cls = r.cls;
        unsigned cnn_conf = r.conf_pct;
        int fix = g_ai_fix;
        if (fix >= 0 && r.cls >= 0 && fix < r.n_classes) { /* 출력 고정 (ai CLASS): 표시 결과만 바꾼다 */
            r.cls = fix;
            r.conf_pct = 100u;
            for (int k = 0; k < r.n_classes; k++) r.prob_pct[k] = (k == fix) ? 100u : 0u;
        }
        if (xSemaphoreTake(mtxConsole, pdMS_TO_TICKS(50)) == pdTRUE) {
            /* K tag cls conf% name us [name=prob% ...] [cnn=name:prob]  (cnn= 은 출력 고정일 때 실제 CNN 결과) */
            char b[200];
            int n = snprintf(b, sizeof b, "K %d %d %u %s %u", tag, r.cls, r.conf_pct, scan_cnn_class_name(r.cls), us);
            for (int k = 0; r.cls >= 0 && k < r.n_classes && n < (int)sizeof b - 24; k++)
                n += snprintf(b + n, sizeof b - (size_t)n, " %s=%u", scan_cnn_class_name(k), r.prob_pct[k]);
            if (fix >= 0 && cnn_cls >= 0 && n < (int)sizeof b - 32)
                n += snprintf(b + n, sizeof b - (size_t)n, " cnn=%s:%u", scan_cnn_class_name(cnn_cls), cnn_conf);
            snprintf(b + n, sizeof b - (size_t)n, "\r\n");
            con_write(b);
            xSemaphoreGive(mtxConsole);
        }
        if (g_hdmi_ok) {
            hd_wr(HD_CLASS_RGB, scan_class_rgb(r.cls));
            hd_wr(HD_CONF, r.cls < 0 ? 0u : (r.conf_pct * 255u) / 100u);
        }
    }
}

/* ------------------------------------------------------------------ 태스크: Logger */
static void stats_timer_cb(TimerHandle_t t)
{
    (void)t;
    xTaskNotifyGive(hLogger);
}

/* 훅은 weak: BSP가 같은 이름을 제공해도 링크 충돌이 없다 */
__attribute__((weak)) void vApplicationIdleHook(void)
{
    g_idle_cnt++;
}

static void task_logger(void *arg)
{
    (void)arg;
    char msg[128];
    stats_t prev = st;
    uint32_t idle_prev = g_idle_cnt, idle_max = 1;
    uint32_t led = 0;
    for (;;) {
        size_t n = xMessageBufferReceive(mbLog, msg, sizeof msg - 1, pdMS_TO_TICKS(20));
        if (n) {
            msg[n] = 0;
            con_printf("L %s\r\n", msg);
        }
        if (ulTaskNotifyTake(pdTRUE, 0) == 0) continue;

        /* 1초 통계 */
        stats_t cur = st;
        uint32_t idle = g_idle_cnt - idle_prev;
        idle_prev = g_idle_cnt;
        if (idle > idle_max) idle_max = idle;
        uint32_t cpu = 100u - (uint32_t)((uint64_t)idle * 100u / idle_max);
        uint32_t fr = (cur.ok - prev.ok) + (cur.crc_err - prev.crc_err) + (cur.aborts - prev.aborts);
        uint32_t fer_ppm = fr ? (uint32_t)((uint64_t)((cur.crc_err - prev.crc_err) + (cur.aborts - prev.aborts)) * 1000000u / fr) : 0;
        /* BER ≈ FER / 프레임 비트수 (단일 오류 가정, 하한 추정) */
        uint32_t ber_ppm = fer_ppm / (LIFI_MAX_BODY * 8u);
        uint32_t sw_load = (uint32_t)((uint64_t)(cur.sw_cycles - prev.sw_cycles) * 1000u / COUNTS_PER_SECOND);
        uint32_t status = rx_rd(RX_STATUS), amp = rx_rd(RX_AMP) & 0xFFFu;
        int link = (xTaskGetTickCount() - g_last_frame) < pdMS_TO_TICKS(1000);
        if (!link && (xEventGroupGetBits(evSys) & EV_LINK_UP)) {
            xEventGroupClearBits(evSys, EV_LINK_UP);
            con_printf("L link lost (no frame for 1 s)\r\n");
        }
        con_printf("S ok=%lu crc=%lu abort=%lu dup=%lu Bps=%lu fer_ppm=%lu ber_ppm=%lu cpu=%lu "
                   "swload_permil=%lu proc_us=%lu dec=%u rate=%u delay=%u thr=%lu amp=%lu lock=%lu "
                   "viol=%lu sfd=%lu link=%d img=%lu img_ms=%lu\r\n",
                   (unsigned long)cur.ok, (unsigned long)cur.crc_err, (unsigned long)cur.aborts,
                   (unsigned long)cur.dups, (unsigned long)(cur.bytes - prev.bytes), (unsigned long)fer_ppm,
                   (unsigned long)ber_ppm, (unsigned long)cpu, (unsigned long)sw_load,
                   (unsigned long)cur.proc_us_max, g_dec, lifi_rate_bps(g_rate), g_ack_delay_ms,
                   (unsigned long)((status >> 16) & 0xFFFu), (unsigned long)amp, (unsigned long)(status & 1u),
                   (unsigned long)rx_rd(RX_CNT_VIOL), (unsigned long)rx_rd(RX_CNT_SFD), link,
                   (unsigned long)cur.images, (unsigned long)cur.last_img_ms);
        st.proc_us_max = 0;
        prev = cur;
        /* LED: 0 하트비트, 1 링크, 2 수신 중, 3 최근 오류 */
        led ^= 1u;
        uint32_t v = (led & 1u) | (link ? 2u : 0u) | ((fr > 0) ? 4u : 0u) | (fer_ppm ? 8u : 0u);
        Xil_Out32(LIFI_GPIO_BASE + GPIO_DATA, v);
    }
}

/* ------------------------------------------------------------------ 태스크: Monitor (수광 값 실시간) */
/* 0.1초마다 2 ms 동안 PL의 원시 샘플(XADC LPF)을 연속으로 읽어 평균/최소/최대를 낸다.
 * 레이저가 깜빡이면 max - min 이 커지고, 빛이 닿기만 하면 평균이 오른다. 우선순위 1 (가장 낮음). */
static void task_monitor(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (!g_mon) continue;
        uint32_t lo = 4095u, hi = 0, sum = 0, n = 0;
        XTime t0, t;
        XTime_GetTime(&t0);
        do {
            uint32_t x = (rx_rd(RX_SAMPLE) >> 16) & 0xFFFu;
            if (x < lo) lo = x;
            if (x > hi) hi = x;
            sum += x;
            n++;
            XTime_GetTime(&t);
        } while ((t - t0) < (XTime)(COUNTS_PER_SECOND / 500u) && n < 100000u);
        uint32_t status = rx_rd(RX_STATUS);
        con_printf("M lvl=%lu min=%lu max=%lu thr=%lu amp=%lu\r\n", (unsigned long)(sum / (n ? n : 1)),
                   (unsigned long)lo, (unsigned long)hi, (unsigned long)((status >> 16) & 0xFFFu),
                   (unsigned long)(rx_rd(RX_AMP) & 0xFFFu));
    }
}

/* ------------------------------------------------------------------ 자가 시험 (PL 루프백) */
static void selftest(unsigned noise, unsigned isi)
{
    static uint8_t tag = 0;
    xEventGroupSetBits(evSys, EV_SELFTEST);
    pl_apply_ctrl();
    rx_wr(RX_GEN_NOISE, (noise & 15u) | ((isi & 15u) << 4));
    vTaskDelay(pdMS_TO_TICKS(30));
    tag = (uint8_t)((tag + 1u) & 15u);
    for (unsigned idx = 0; idx < LIFI_FRAMES_PER_IMG; idx++) {
        uint8_t pay[32], fr[LIFI_MAX_FRAME + 4];
        for (unsigned b = 0; b < 32; b++) {
            unsigned y = idx * 4u + b / 8u, x0 = (b % 8u) * 8u;
            uint8_t v = 0;
            for (unsigned k = 0; k < 8; k++) {
                int dx = (int)(x0 + k) - 32, dy = (int)y - 32;
                unsigned ring = (unsigned)(dx * dx + dy * dy) / 48u;
                if ((ring & 1u) || (x0 + k == y)) v |= (uint8_t)(0x80u >> k);
            }
            pay[b] = v;
        }
        size_t n = lifi_build_frame(fr, LIFI_SEQ(tag, idx), pay, 32);
        while (n & 3u) fr[n++] = 0x55;
        for (unsigned w = 0; w < n / 4u; w++) {
            rx_wr(RX_GEN_BUF + 4u * w, fr[4 * w] | (fr[4 * w + 1] << 8) | (fr[4 * w + 2] << 16) |
                                           ((uint32_t)fr[4 * w + 3] << 24));
        }
        rx_wr(RX_GEN_CTRL, 1u | ((uint32_t)LIFI_MAX_FRAME << 8));
        vTaskDelay(pdMS_TO_TICKS(2));
        while (rx_rd(RX_GEN_CTRL) & 1u) vTaskDelay(pdMS_TO_TICKS(2));
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    xEventGroupClearBits(evSys, EV_SELFTEST);
    pl_apply_ctrl();
    log_msg("selftest: 16 frames sent through the PL loopback (noise=%u isi=%u)", noise, isi);
}

/* ------------------------------------------------------------------ 캡처 덤프 */
static void capture_dump(void)
{
    rx_wr(RX_CAP_CTRL, 0x5); /* arm + SFD 트리거 */
    for (int i = 0; i < 300 && !(rx_rd(RX_CAP_CTRL) & 4u); i++) vTaskDelay(pdMS_TO_TICKS(10));
    if (!(rx_rd(RX_CAP_CTRL) & 4u)) {
        rx_wr(RX_CAP_CTRL, 0x2); /* 수동 트리거 */
        for (int i = 0; i < 100 && !(rx_rd(RX_CAP_CTRL) & 4u); i++) vTaskDelay(pdMS_TO_TICKS(10));
    }
    uint32_t start = rx_rd(RX_CAP_WPTR) & 1023u;
    if (xSemaphoreTake(mtxConsole, pdMS_TO_TICKS(200)) != pdTRUE) return;
    for (unsigned line = 0; line < 64; line++) {
        char b[160];
        int k = snprintf(b, sizeof b, "C %u", line);
        for (unsigned j = 0; j < 16; j++) {
            uint32_t v = Xil_In32(LIFI_RX_BASE + RX_CAP_DATA + 4u * ((start + line * 16u + j) & 1023u));
            k += snprintf(b + k, sizeof b - (size_t)k, " %04lX", (unsigned long)(v & 0xFFFFu));
        }
        snprintf(b + k, sizeof b - (size_t)k, "\r\n");
        con_write(b);
    }
    con_write("CE\r\n");
    xSemaphoreGive(mtxConsole);
}

/* ------------------------------------------------------------------ 태스크: Cmd */
static void help(void)
{
    con_printf("L commands: dec pl|ps|nn  w N  arq 0|1  delay MS  rate N|pot  thr auto|V\r\n");
    con_printf("L           k N  minamp N  invert 0|1  selftest [noise] [isi]  cap  wt i v  bias v  stat  clear  mon 0|1\r\n");
    con_printf("L           laser data|on|off|HZ  (Nucleo laser test: steady or blink 1..253 Hz)\r\n");
    con_printf("L           hdmi on|off|bar  (HDMI 640x480: scan map / picture / class)\r\n");
    con_printf("L           scan once|loop|stop  servo A B (deg 0..180, D5 D6)  (Uno scanner via Nucleo)\r\n");
    con_printf("L           linktest (UART Zybo-Nucleo + SPI Nucleo-Uno)  ai auto|CLASS (fix AI output)\r\n");
    con_printf("L           range A0 A1 B0 B1  (scan range deg: D5 start end, D6 start end)\r\n");
}

static void do_command(char *line)
{
    char cmd[12] = {0}, a1[12] = {0};
    int v1 = 0, v2 = 0;
    int n = sscanf(line, "%11s %11s %d", cmd, a1, &v2);
    if (n <= 0) return;
    v1 = (int)strtol(a1, NULL, 0);
    link_msg_t m = {0, 0, 0};
    if (!strcmp(cmd, "hdmi")) {
        if (!g_hdmi_ok) {
            log_msg("hdmi: no HDMI block in this bitstream (rebuild with build_hw.tcl)");
        } else {
            uint32_t c = !strcmp(a1, "off") ? 0u : !strcmp(a1, "bar") ? (HD_CTRL_EN | HD_CTRL_BARS) : HD_CTRL_EN;
            hd_wr(HD_CTRL, c);
            uint32_t s2 = hd_rd(HD_STATUS);
            log_msg("hdmi: %s, monitor %s, mmcm %s, frames %lu", a1, (s2 & HD_STATUS_HPD) ? "connected" : "not connected",
                    (s2 & HD_STATUS_LOCKED) ? "locked" : "NOT locked", (unsigned long)(s2 >> 16));
        }
    } else if (!strcmp(cmd, "dec")) {
        set_decoder(!strcmp(a1, "ps") ? DEC_PS : !strcmp(a1, "nn") ? DEC_NN : DEC_PL);
    } else if (!strcmp(cmd, "w") && n >= 2) {
        m.type = LINK_SET_W;
        m.arg = (uint8_t)v1;
        xQueueSend(qAck, &m, 0);
        log_msg("window W=%d -> Nucleo", v1);
    } else if (!strcmp(cmd, "arq") && n >= 2) {
        m.type = LINK_SET_ARQ;
        m.arg = (uint8_t)(v1 != 0);
        g_write_bad = (uint8_t)(v1 == 0);
        xQueueSend(qAck, &m, 0);
        log_msg("ARQ %s (bad frames %s)", v1 ? "on" : "off", g_write_bad ? "drawn" : "dropped");
    } else if (!strcmp(cmd, "delay") && n >= 2) {
        g_ack_delay_ms = (uint16_t)(v1 < 0 ? 0 : v1 > 2000 ? 2000 : v1);
        log_msg("ACK delay %u ms", g_ack_delay_ms);
    } else if (!strcmp(cmd, "rate") && n >= 2) {
        m.type = LINK_SET_RATE;
        m.arg = !strcmp(a1, "pot") ? 0xFF : (uint8_t)v1;
        xQueueSend(qAck, &m, 0);
        log_msg("rate request %s -> Nucleo (applied at next image)", a1);
    } else if (!strcmp(cmd, "thr") && n >= 2) {
        uint32_t t = rx_rd(RX_THR_CFG);
        if (!strcmp(a1, "auto")) {
            g_ctrl_base &= ~RX_CTRL_FIXED;
        } else {
            g_ctrl_base |= RX_CTRL_FIXED;
            rx_wr(RX_THR_CFG, (t & ~0xFFFu) | ((uint32_t)v1 & 0xFFFu));
        }
        pl_apply_ctrl();
        sw_decoder_config();
        log_msg("threshold %s", a1);
    } else if (!strcmp(cmd, "k") && n >= 2) {
        uint32_t t = rx_rd(RX_THR_CFG);
        rx_wr(RX_THR_CFG, (t & ~0xF000u) | (((uint32_t)v1 & 15u) << 12));
        sw_decoder_config();
    } else if (!strcmp(cmd, "minamp") && n >= 2) {
        uint32_t t = rx_rd(RX_THR_CFG);
        rx_wr(RX_THR_CFG, (t & ~0x0FFF0000u) | (((uint32_t)v1 & 0xFFFu) << 16));
        sw_decoder_config();
    } else if (!strcmp(cmd, "invert") && n >= 2) {
        if (v1) g_ctrl_base |= RX_CTRL_INVERT;
        else g_ctrl_base &= ~RX_CTRL_INVERT;
        pl_apply_ctrl();
        sw_decoder_config();
    } else if (!strcmp(cmd, "selftest")) {
        selftest(n >= 2 ? (unsigned)v1 : 6u, n >= 3 ? (unsigned)v2 : 2u);
    } else if (!strcmp(cmd, "laser") && n >= 2) {
        /* Nucleo 레이저 시험: laser data | on | off | HZ (1~253) */
        m.type = LINK_SET_TEST;
        m.arg = !strcmp(a1, "on") ? 255 : !strcmp(a1, "off") ? 254 : !strcmp(a1, "data") ? 0
              : (uint8_t)(v1 < 1 ? 1 : v1 > 253 ? 253 : v1);
        xQueueSend(qAck, &m, 0);
        log_msg("laser test %s -> Nucleo", a1);
    } else if (!strcmp(cmd, "scan")) {
        /* PC 스캔 버튼: Zybo -> (PL UART-lite) -> Nucleo -> I2C -> Uno */
        const char *k = (n >= 2) ? a1 : "once";
        int sa = !strcmp(k, "stop") ? 0 : !strcmp(k, "loop") ? 2 : !strcmp(k, "once") ? 1 : -1;
        if (sa < 0) {
            log_msg("scan: once | loop | stop");
        } else {
            m.type = LINK_SCAN_CMD;
            m.arg = (uint8_t)sa;
            xQueueSend(qAck, &m, 0);
            if (sa >= 1 && xSemaphoreTake(mtxImage, pdMS_TO_TICKS(50)) == pdTRUE) { /* 새 스캔: 지도 비움 */
                if (g_img_kind == LIFI_KIND_SCAN) {
                    memset(g_img, 0xFF, sizeof g_img);
                    g_dirty = ~0ULL;
                }
                g_scan_changed = 0;
                xSemaphoreGive(mtxImage);
            }
            log_msg("scan %s -> Nucleo -> Uno", k);
        }
    } else if (!strcmp(cmd, "linktest")) {
        /* Zybo -> Nucleo PING (UART), Nucleo -> PONG + Uno SPI 16조각 점검 결과 */
        g_ping_id = (uint8_t)(g_ping_id + 1u);
        XTime_GetTime(&g_ping_t0);
        g_ping_wait = 1;
        m.type = LINK_PING;
        m.arg = g_ping_id;
        xQueueSend(qAck, &m, 0);
        log_msg("linktest: PING id %u -> Nucleo (UART)", g_ping_id);
    } else if (!strcmp(cmd, "ai") && n >= 2) {
        if (!strcmp(a1, "auto")) {
            g_ai_fix = -1;
            log_msg("ai: output = CNN result");
        } else {
            int k = -1;
            for (int i = 0; i < SCAN_CNN_MAX_CLASSES && k < 0; i++) {
                if (strcmp(scan_cnn_class_name(i), "untrained") && !strcmp(scan_cnn_class_name(i), a1)) k = i;
            }
            if (k < 0) log_msg("ai: auto | fix CLASS (unknown class %s)", a1);
            else {
                g_ai_fix = k;
                log_msg("ai: output fixed to %s (CNN result still sent as cnn=)", a1);
            }
        }
    } else if (!strcmp(cmd, "range")) {
        /* 스캔 범위: range A0 A1 B0 B1 (도, D5 시작 끝, D6 시작 끝) -> Nucleo -> SPI -> Uno */
        int r4[4];
        if (sscanf(line, "%*s %d %d %d %d", &r4[0], &r4[1], &r4[2], &r4[3]) != 4) {
            log_msg("range: A0 A1 B0 B1 (deg 0..180, D5 start end, D6 start end)");
        } else {
            static const uint8_t ty[4] = {LINK_RANGE_A0, LINK_RANGE_A1, LINK_RANGE_B0, LINK_RANGE_B1};
            for (int i = 0; i < 4; i++) {
                r4[i] = r4[i] < 0 ? 0 : r4[i] > 180 ? 180 : r4[i];
                m.type = ty[i];
                m.arg = (uint8_t)r4[i];
                xQueueSend(qAck, &m, 0);
            }
            log_msg("range D5 %d..%d deg, D6 %d..%d deg -> Nucleo -> Uno (next scan)", r4[0], r4[1], r4[2], r4[3]);
        }
    } else if (!strcmp(cmd, "servo") && n >= 3) {
        /* PC 각도 슬라이더: servo A B (도, 0..180) -> Nucleo -> SPI -> Uno D5/D6 */
        int sa = v1 < 0 ? 0 : v1 > 180 ? 180 : v1, sb = v2 < 0 ? 0 : v2 > 180 ? 180 : v2;
        m.type = LINK_SERVO_A;
        m.arg = (uint8_t)sa;
        xQueueSend(qAck, &m, 0);
        m.type = LINK_SERVO_B;
        m.arg = (uint8_t)sb;
        xQueueSend(qAck, &m, 0);
        log_msg("servo D5 %d deg, D6 %d deg -> Nucleo -> Uno", sa, sb);
    } else if (!strcmp(cmd, "mon") && n >= 2) {
        g_mon = (uint8_t)(v1 != 0);
        log_msg("monitor %s", g_mon ? "on" : "off");
    } else if (!strcmp(cmd, "cap")) {
        capture_dump();
    } else if (!strcmp(cmd, "wt") && n >= 3) {
        rx_wr(RX_PERC_W + 4u * ((unsigned)v1 & 31u), (uint32_t)v2 & 0xFFu);
    } else if (!strcmp(cmd, "bias") && n >= 2) {
        rx_wr(RX_PERC_BIAS, (uint32_t)v1 & 0xFFFFu);
    } else if (!strcmp(cmd, "clear")) {
        memset(&st, 0, sizeof st);
        rx_wr(RX_CTRL, rx_rd(RX_CTRL) | RX_CTRL_CNT_CLEAR);
        log_msg("statistics cleared");
    } else if (!strcmp(cmd, "stat")) {
        con_printf("L PL frames=%lu abort=%lu badlen=%lu sfd=%lu ovf=%lu viol=%lu bits=%lu raw=%lu\r\n",
                   (unsigned long)rx_rd(RX_CNT_FRAMES), (unsigned long)rx_rd(RX_CNT_ABORT),
                   (unsigned long)rx_rd(RX_CNT_BADLEN), (unsigned long)rx_rd(RX_CNT_SFD),
                   (unsigned long)rx_rd(RX_CNT_OVF), (unsigned long)rx_rd(RX_CNT_VIOL),
                   (unsigned long)rx_rd(RX_CNT_BITS), (unsigned long)rx_rd(RX_CNT_RAW));
    } else {
        help();
    }
}

static void task_cmd(void *arg)
{
    (void)arg;
    char line[64];
    unsigned len = 0;
    uint32_t prev_in = 0;
    int warned = 0;
    TickType_t wait = pdMS_TO_TICKS(50);
    for (;;) {
        uint8_t c;
        int got = (xStreamBufferReceive(sbCmd, &c, 1, wait) == 1);
        wait = pdMS_TO_TICKS(50);
        if (!got) {
            /* 안전장치: UART1 수신 인터럽트가 안 들어오면 FIFO에 바이트가 남는다 -> 직접 읽는다 */
            taskENTER_CRITICAL();
            if (!(Xil_In32(UART1_BASE + 0x2C) & 0x02)) { /* RXEMPTY=0 */
                c = (uint8_t)Xil_In32(UART1_BASE + 0x30);
                got = 1;
            }
            taskEXIT_CRITICAL();
            if (got) wait = 0; /* 폴링 중에는 기다리지 않고 FIFO를 비운다 */
            if (got && !warned) {
                warned = 1;
                log_msg("WARN: UART1 RX interrupt not firing, console input polled");
            }
        }
        if (got) {
            if (c == '\r' || c == '\n') {
                line[len] = 0;
                if (len) do_command(line);
                len = 0;
            } else if (len < sizeof line - 1) {
                line[len++] = (char)c;
            }
            continue; /* 남은 바이트를 바로 이어서 처리 */
        }
        /* 스위치/버튼: SW0 = PS 복호기, SW1 = 퍼셉트론, BTN0 = 통계 초기화, BTN1 = 자가 시험 */
        uint32_t in = Xil_In32(LIFI_GPIO_BASE + GPIO2_DATA) & 0xFFu;
        uint32_t rise = in & ~prev_in;
        if ((in ^ prev_in) & 0x3u) {
            set_decoder((in & 1u) ? DEC_PS : (in & 2u) ? DEC_NN : DEC_PL);
        }
        if (rise & 0x10u) do_command((char[]){"clear"});
        if (rise & 0x20u) selftest(6, 2);
        prev_in = in;
    }
}

/* ------------------------------------------------------------------ 태스크: Init */
static void task_init(void *arg)
{
    (void)arg;
    uart1_set_baud(CONSOLE_BAUD);
    con_write("\r\nL ==== PRJ3 LiFi receiver (Zybo Z7-20, FreeRTOS) ====\r\n");

    uint32_t id = rx_rd(RX_ID);
    if (id != RX_ID_VALUE) {
        con_printf("L ERROR: PL receiver not found at 0x%08lX (id=%08lX)\r\n", (unsigned long)LIFI_RX_BASE,
                   (unsigned long)id);
    }
    con_printf("L PL id=%08lX caps=%08lX\r\n", (unsigned long)id, (unsigned long)rx_rd(RX_CAPS));
    if (HDMI_OK && hd_rd(HD_ID) == HD_ID_VALUE) {
        g_hdmi_ok = 1;
        hd_wr(HD_CTRL, HD_CTRL_EN);
        hd_wr(HD_CLASS_RGB, scan_class_rgb(-1));
        hd_wr(HD_CONF, 0);
        con_printf("L HDMI out ready (640x480 60 Hz), monitor %s\r\n",
                   (hd_rd(HD_STATUS) & HD_STATUS_HPD) ? "connected" : "not connected");
    } else {
        con_printf("L HDMI out: not in this bitstream\r\n");
    }
    con_printf("L scan CNN: %s%s\r\n", scan_cnn_trained() ? "trained weights loaded" : "no weights yet (scan_cnn_weights.h)",
               scan_cnn_input_roi() ? ", input = ROI Highlight display" : "");
    if (g_ai_fix == -2) {
        g_ai_fix = -1;
        for (int i = 0; i < SCAN_CNN_MAX_CLASSES; i++)
            if (!strcmp(scan_cnn_class_name(i), "car")) g_ai_fix = i;
        if (g_ai_fix >= 0) con_printf("L ai: output fixed to car (command: ai auto = CNN result)\r\n");
    }

    /* UART Lite FIFO 초기화 + 인터럽트 */
    Xil_Out32(LIFI_UARTLITE_BASE + UL_CTRL, UL_CTRL_RST_TX | UL_CTRL_RST_RX | UL_CTRL_INTR_EN);
    /* PS UART1 수신 인터럽트: RX 트리거 1바이트 */
    Xil_Out32(UART1_BASE + 0x20, 1);
    Xil_Out32(UART1_BASE + 0x08, 0x01);

    /* TTC0 (SW 복호기 샘플링 타이머) */
    XTtcPs_Config *tc = XTtcPs_LookupConfig(XPAR_XTTCPS_0_DEVICE_ID);
    XTtcPs_CfgInitialize(&ttc, tc, tc->BaseAddress);
    XTtcPs_SetOptions(&ttc, XTTCPS_OPTION_INTERVAL_MODE | XTTCPS_OPTION_WAVE_DISABLE);
    XTtcPs_EnableInterrupts(&ttc, XTTCPS_IXR_INTERVAL_MASK);

    install_irq(LIFI_IRQ_RX, pl_rx_isr, 0x1);        /* level high */
    install_irq(LIFI_IRQ_UARTLITE, uartlite_isr, 0x3); /* rising edge */
    install_irq(XPS_UART1_INT_ID, uart1_isr, 0x1);
    install_irq(XPAR_XTTCPS_0_INTR, ttc_isr, 0x3);

    rx_wr(RX_THR_CFG, (8u << 16) | (5u << 12) | 2048u); /* minamp 8: 약한 신호에서도 잠금 유지 (어두울 때 잡음 amp는 0~3) */
    rx_wr(RX_GEN_LEVEL, (2600u << 16) | 1400u);
    set_rate(LIFI_RATE_DEFAULT);
    rx_wr(RX_CTRL, RX_CTRL_CNT_CLEAR);
    pl_apply_ctrl();

    xTaskCreate(task_rxframe, "RxFrame", 1024, NULL, 5, NULL);
    xTaskCreate(task_acktx, "AckTx", 1024, NULL, 4, NULL);
    xTaskCreate(task_linkrx, "LinkRx", 1024, NULL, 4, NULL);
    xTaskCreate(task_imageasm, "ImageAsm", 1024, NULL, 3, NULL);
    xTaskCreate(task_cmd, "Cmd", 2048, NULL, 2, NULL);
    xTaskCreate(task_display, "Display", 1536, NULL, 2, NULL);
    xTaskCreate(task_logger, "Logger", 2048, NULL, 1, &hLogger);
    xTaskCreate(task_monitor, "Monitor", 1024, NULL, 1, NULL);
    xTaskCreate(task_scanai, "ScanAI", 2048, NULL, 2, &hScan);
    xTimerStart(tmrStats, 0);
    help();
    vTaskDelete(NULL);
}

__attribute__((weak)) void vApplicationStackOverflowHook(TaskHandle_t t, char *name)
{
    (void)t;
    xil_printf("\r\nL FATAL stack overflow in %s\r\n", name);
    for (;;) {
    }
}

__attribute__((weak)) void vApplicationMallocFailedHook(void)
{
    xil_printf("\r\nL FATAL malloc failed\r\n");
    for (;;) {
    }
}

int main(void)
{
    semRx = xSemaphoreCreateBinary();
    mtxImage = xSemaphoreCreateMutex();
    mtxConsole = xSemaphoreCreateMutex();
    mtxUartLite = xSemaphoreCreateMutex();
    qAck = xQueueCreate(16, sizeof(link_msg_t));
    qImg = xQueueCreate(8, sizeof(img_piece_t));
    sbLink = xStreamBufferCreate(128, 1);
    sbCmd = xStreamBufferCreate(128, 1);
    mbLog = xMessageBufferCreate(1024);
    evSys = xEventGroupCreate();
    tmrStats = xTimerCreate("stats", pdMS_TO_TICKS(1000), pdTRUE, NULL, stats_timer_cb);
    for (unsigned i = 0; i < LIFI_WINDOW_MAX; i++) {
        tmrAck[i] = xTimerCreate("ackdly", pdMS_TO_TICKS(100), pdFALSE, NULL, ack_timer_cb);
    }
    g_last_frame = 0;
    xTaskCreate(task_init, "Init", 2048, NULL, configMAX_PRIORITIES - 1, NULL);
    vTaskStartScheduler();
    for (;;) {
    }
}
