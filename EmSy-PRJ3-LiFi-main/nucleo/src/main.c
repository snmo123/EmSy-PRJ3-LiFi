/*
 * main.c — NUCLEO-F103RB LiFi 송신기 (FreeRTOS, 레지스터 직접 제어)
 *
 * 태스크 (숫자가 클수록 높음, 마감이 짧을수록 높게 = rate-monotonic)
 *   TxFeed  5  DMA 반/완료 ISR → 태스크 알림. 다음 64칩을 맨체스터로 채움 (마감 = 반 버퍼 시간)
 *   LinkRx  4  USART1 수신 ISR → 스트림 버퍼. ACK/NAK/READY/설정 파싱 → Arq 큐 + 이벤트 비트
 *   Arq     4  윈도우(카운팅 세마포어), 재전송 타이머(one-shot), 재전송은 큐 맨 앞
 *   Src     3  링크 수립(HELLO, 이벤트 그룹 AND/Sync), Uno에서 SPI로 32 B 조각 → CRC16 → 송신 큐
 *   MidLoad 2  버튼으로 켜는 역전 실험 부하 (100 ms 연산)
 *   Ui      2  50 ms: ADC+DMA 가변저항 → 다음 그림 속도, RGB 상태 LED (PWM)
 *   Stats   1  200 ms: 통계 블록 잠금(약 5 ms 보유) → 1초마다 VCP 출력
 *
 * 빌드 옵션
 *   LOCK_BINSEM=1  통계 잠금을 바이너리 세마포어로 (우선순위 역전 재현, M1 실험용 빌드)
 */
#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "event_groups.h"
#include "queue.h"
#include "semphr.h"
#include "stream_buffer.h"
#include "task.h"
#include "timers.h"

#include "board.h"
#include "lifi_proto.h"

#ifndef LOCK_BINSEM
#define LOCK_BINSEM 0
#endif
#ifndef REPEAT_GAP_MS
#define REPEAT_GAP_MS 2000u /* 그림 1장 끝난 뒤 다음 송신까지 */
#endif
#define RETX_TIMEOUT_MS 250u
#define LINK_LOST_TMO 5u /* 연속 타임아웃 → 링크 재수립 */
#define STATS_HOLD_MS 5u
#define MIDLOAD_BUSY_MS 100u
#define UNO_I2C_ADDR 0x42u

/* ------------------------------------------------------------------ 객체 */
static TaskHandle_t hTxFeed, hStats;
static SemaphoreHandle_t semWindow;  /* 카운팅: 남은 윈도우 칸 */
static SemaphoreHandle_t lockStats;  /* 뮤텍스 (또는 실험용 바이너리 세마포어) */
static SemaphoreHandle_t semButton;  /* EXTI → MidLoad */
static SemaphoreHandle_t mtxCon;     /* VCP 콘솔 */
static QueueHandle_t qTx;            /* 송신 대기 슬롯 번호 (재전송은 맨 앞) */
static QueueHandle_t qArq;           /* Arq로 가는 사건 */
static StreamBufferHandle_t sbLink;  /* USART1 RX ISR → LinkRx */
static EventGroupHandle_t evArq;     /* ACK/NAK/TMO/TXDONE/CFG 중 먼저 온 것 (OR 대기) */
static EventGroupHandle_t evLink;    /* 링크 수립 (AND 대기 + Sync) */
static TimerHandle_t tmrRetx[LIFI_WINDOW_MAX];

#define EVA_ACK (1u << 0)
#define EVA_NAK (1u << 1)
#define EVA_TMO (1u << 2)
#define EVA_TXDONE (1u << 3)
#define EVA_SYNC (1u << 4)
#define EVA_ALL (EVA_ACK | EVA_NAK | EVA_TMO | EVA_TXDONE | EVA_SYNC)

#define LNK_UNO_OK (1u << 0)
#define LNK_ZYBO_OK (1u << 1)
#define LNK_TX_OK (1u << 2)
#define LNK_SYNC_SRC (1u << 3)
#define LNK_SYNC_ARQ (1u << 4)
#define LNK_LOST (1u << 5)

enum { AQ_ACK, AQ_NAK, AQ_TMO, AQ_TXDONE, AQ_SYNC };
typedef struct {
    uint8_t kind;
    uint8_t seq;
    uint8_t slot;
} arq_evt_t;

/* ------------------------------------------------------------------ 송신 슬롯 */
enum { SLOT_FREE = 0, SLOT_QUEUED, SLOT_SENT };
typedef struct {
    volatile uint8_t state;
    uint8_t seq;
    uint8_t len;
    uint8_t retx;
    uint32_t t_sent; /* TXDONE 시각 (tick) → RTT */
    uint8_t bytes[LIFI_MAX_FRAME];
} tx_slot_t;
static tx_slot_t slots[LIFI_WINDOW_MAX];

/* 설정 (Zybo PC 명령으로 바뀜, 그림 경계에서 적용) */
static volatile uint8_t cfg_w = LIFI_WINDOW_DEFAULT, cfg_arq = 1;
/* 기본은 2 kbps 고정. 가변저항(PA4)은 Zybo `rate pot` 명령을 받았을 때만 쓴다 (미연결 PA4는 떠서 속도가 바뀜) */
static volatile uint8_t cfg_rate_override = LIFI_RATE_DEFAULT;
static volatile uint8_t ui_rate = LIFI_RATE_DEFAULT;
static volatile uint8_t cur_rate = LIFI_RATE_DEFAULT;
static volatile uint8_t arq_on = 1;
static volatile uint8_t midload_on;
static volatile uint8_t uno_scan; /* 1: Uno가 스캐너(lifi_scan_uno) → 페이로드 = 16x16 스캔 지도 */
static volatile uint8_t uno_ok, link_state; /* 0 수립 중, 1 송신 중, 2 휴지 */
/* PC "scan once|loop|stop" → Ui가 기록, Source 태스크가 I2C(0x05)로 Uno에 전달 (I2C는 Source만 쓴다) */
#define SCAN_REQ_NONE 0xFFu
static volatile uint8_t scan_req = SCAN_REQ_NONE;
static volatile uint8_t uno_i2c; /* 1: Uno가 I2C 상태에 응답 (없으면 SPI만 사용) */
/* PC 각도 슬라이더 (Zybo LINK_SERVO_A/B) → Source 태스크가 SPI로 Uno에 전달 */
static volatile uint8_t servo_a = 90, servo_b = 90, servo_req;
static volatile uint8_t ping_id, ping_req; /* Zybo 연결 점검 (LINK_PING) / 콘솔 linktest */
static volatile uint8_t scan_range[4] = {0, 180, 0, 180}, range_req; /* 스캔 범위 D5 A0 A1, D6 B0 B1 (도) */

/* ------------------------------------------------------------------ 통계 블록 (lockStats) */
typedef struct {
    uint32_t frames, bytes, acks, naks, tmos, retx, dup_acks, underruns, images;
    uint32_t feed_max_us;   /* ISR → 반 버퍼 채움 완료 최대 지연 */
    uint32_t lockwait_max_us;
    uint32_t rtt_max_ms, rtt_sum_ms, rtt_n;
    uint32_t spi_retry, spi_err, i2c_err;
    uint8_t inherit_prio;   /* Stats가 잠금을 잡은 동안 관측된 최고 우선순위 */
} stats_t;
static stats_t stats;
static volatile uint32_t isr_underrun;
static volatile uint32_t idle_cnt;

/* ------------------------------------------------------------------ 송신 PHY 상태 */
static volatile uint8_t fill_pending, fill_half;
static volatile uint32_t isr_stamp;

/* 레이저 시험 모드: 데이터 대신 일정한 빛/깜빡임을 낸다 (눈·뷰어 수광 그래프로 확인)
 * TEST_DATA = 평소 송신, TEST_ON/OFF = 계속 켬/끔, TEST_BLINK = test_hz 로 50 % 깜빡임 */
enum { TEST_DATA = 0, TEST_ON, TEST_OFF, TEST_BLINK };
static volatile uint8_t test_mode = TEST_DATA;
static volatile uint16_t test_hz = 1;
static StreamBufferHandle_t sbCon; /* USART2(VCP) RX ISR → Ui (콘솔 명령) */

static void logln(const char *fmt, ...);
static void set_test(uint8_t mode, uint16_t hz)
{
    if (hz < 1u) hz = 1u;
    if (hz > 2000u) hz = 2000u;
    test_hz = hz;
    test_mode = mode;
    if (mode == TEST_DATA) logln("laser: data (normal transmit)");
    else if (mode == TEST_ON) logln("laser: test ON (steady)");
    else if (mode == TEST_OFF) logln("laser: test OFF (steady)");
    else logln("laser: test blink %u Hz (max %u Hz at this rate)", hz, lifi_rate_bps(cur_rate));
}

static void logln(const char *fmt, ...)
{
    char b[120];
    va_list ap;
    va_start(ap, fmt);
    mini_vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    /* 폴링 출력은 수 ms 걸리므로 임계구역이 아닌 뮤텍스로 보호 (ISR은 막지 않는다) */
    if (xSemaphoreTake(mtxCon, pdMS_TO_TICKS(100)) == pdTRUE) {
        con_puts(b);
        con_puts("\n");
        xSemaphoreGive(mtxCon);
    }
}

/* ================================================================== ISR */
void DMA1_Channel2_IRQHandler(void)
{
    uint32_t isr = DMA1->ISR;
    uint8_t half = 0;
    if (isr & DMA_ISR_HTIF2) {
        DMA1->IFCR = DMA_IFCR_CHTIF2;
        half = 0; /* 앞쪽 64칩 송출 완료 → 앞쪽을 다시 채울 차례 */
    }
    if (isr & DMA_ISR_TCIF2) {
        DMA1->IFCR = DMA_IFCR_CTCIF2;
        half = 1;
    }
    if (fill_pending) {
        isr_underrun++; /* 마감 위반: 이전 반 버퍼를 아직 못 채움 → 옛 칩이 다시 나간다 */
    }
    fill_pending = 1;
    fill_half = half;
    isr_stamp = dwt_cycles();
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(hTxFeed, &woken);
    portYIELD_FROM_ISR(woken);
}

void USART1_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t b = (uint8_t)USART1->DR; /* DR 읽기가 RXNE/ORE를 지운다 */
        xStreamBufferSendFromISR(sbLink, &b, 1, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

void USART2_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    uint32_t sr = USART2->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t b = (uint8_t)USART2->DR;
        if (sbCon) xStreamBufferSendFromISR(sbCon, &b, 1, &woken); /* 생성 전 바이트는 버림 */
    }
    portYIELD_FROM_ISR(woken);
}

void EXTI15_10_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    if (EXTI->PR & EXTI_PR_PR13) {
        EXTI->PR = EXTI_PR_PR13;
        xSemaphoreGiveFromISR(semButton, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

/* ================================================================== TxFeed (5) */
static uint8_t cur_frame[LIFI_MAX_FRAME];
static uint8_t cur_len, cur_pos, cur_slot, cur_seq;
static volatile uint8_t cur_active;

static uint8_t next_byte(void)
{
    if (cur_active && cur_pos >= cur_len) {
        /* 프레임 하나 송출 끝 → Arq에 알림 (재전송 타이머는 이때부터) */
        arq_evt_t e = {AQ_TXDONE, cur_seq, cur_slot};
        xQueueSend(qArq, &e, 0);
        xEventGroupSetBits(evArq, EVA_TXDONE);
        cur_active = 0;
    }
    if (!cur_active) {
        uint8_t s;
        if (xQueueReceive(qTx, &s, 0) == pdTRUE && slots[s].state == SLOT_QUEUED) {
            memcpy(cur_frame, slots[s].bytes, slots[s].len);
            cur_len = slots[s].len;
            cur_seq = slots[s].seq;
            cur_slot = s;
            cur_pos = 0;
            cur_active = 1;
        }
    }
    if (cur_active) {
        return cur_frame[cur_pos++];
    }
    return LIFI_PREAMBLE_BYTE; /* 유휴: 0x55 (수신기 클럭 동기 유지, 평균 밝기 일정) */
}

static void task_txfeed(void *arg)
{
    (void)arg;
    tx_phy_init(2u * lifi_rate_bps(cur_rate));
    xEventGroupSetBits(evLink, LNK_TX_OK);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint32_t t_req = isr_stamp;

        /* 통계 블록 잠금: 뮤텍스면 우선순위 상속으로 Stats가 빨리 풀어 준다 */
        uint32_t t0 = dwt_cycles();
        xSemaphoreTake(lockStats, portMAX_DELAY);
        uint32_t wait_us = cycles_to_us(dwt_cycles() - t0);

        uint32_t *dst = &tx_dma_buf[fill_half ? (TX_DMA_WORDS / 2u) : 0u];
        uint32_t nbytes = 0;
        if (test_mode != TEST_DATA) {
            /* 시험 모드: 칩 64개를 일정 빛 또는 사각파로 채운다 (프레임 송신은 잠시 멈춤) */
            static uint32_t cnt;
            static uint8_t lvl;
            uint32_t chip_hz = 2u * lifi_rate_bps(cur_rate);
            uint32_t half = chip_hz / (2u * test_hz);
            if (half < 1u) half = 1u;
            for (unsigned i = 0; i < 64; i++) {
                uint8_t on = (test_mode == TEST_ON) ? 1u : (test_mode == TEST_OFF) ? 0u : lvl;
                *dst++ = on ? tx_chip_on() : tx_chip_off();
                if (++cnt >= half) {
                    cnt = 0;
                    lvl ^= 1u;
                }
            }
        } else
        for (unsigned i = 0; i < 4; i++) { /* 4바이트 = 32비트 = 64칩 */
            uint8_t b = next_byte();
            for (int k = 7; k >= 0; k--) {
                if ((b >> k) & 1u) { /* bit 1: 꺼짐 → 켜짐 */
                    *dst++ = tx_chip_off();
                    *dst++ = tx_chip_on();
                } else { /* bit 0: 켜짐 → 꺼짐 */
                    *dst++ = tx_chip_on();
                    *dst++ = tx_chip_off();
                }
            }
            nbytes++;
        }
        taskENTER_CRITICAL();
        fill_pending = 0;
        taskEXIT_CRITICAL();

        uint32_t lat = cycles_to_us(dwt_cycles() - t_req);
        if (lat > stats.feed_max_us) stats.feed_max_us = lat;
        if (wait_us > stats.lockwait_max_us) stats.lockwait_max_us = wait_us;
        stats.bytes += cur_active ? nbytes : 0;
        stats.underruns = isr_underrun;
        xSemaphoreGive(lockStats);
    }
}

/* ================================================================== LinkRx (4) */
static void task_linkrx(void *arg)
{
    (void)arg;
    link_parser_t ps = {0};
    uint8_t buf[8];
    for (;;) {
        size_t n = xStreamBufferReceive(sbLink, buf, sizeof buf, portMAX_DELAY);
        for (size_t i = 0; i < n; i++) {
            uint8_t t, a;
            if (link_parse_byte(&ps, buf[i], &t, &a) != 1) continue;
            arq_evt_t e = {0, a, 0};
            switch (t) {
            case LINK_ACK:
                e.kind = AQ_ACK;
                xQueueSend(qArq, &e, 0);
                xEventGroupSetBits(evArq, EVA_ACK);
                break;
            case LINK_NAK:
                e.kind = AQ_NAK;
                xQueueSend(qArq, &e, 0);
                xEventGroupSetBits(evArq, EVA_NAK);
                break;
            case LINK_READY:
                xEventGroupSetBits(evLink, LNK_ZYBO_OK);
                break;
            case LINK_SET_W:
                cfg_w = (a >= 1 && a <= LIFI_WINDOW_MAX) ? a : LIFI_WINDOW_DEFAULT;
                logln("cfg: W=%u (next image)", cfg_w);
                break;
            case LINK_SET_ARQ:
                cfg_arq = a ? 1 : 0;
                logln("cfg: ARQ %s (next image)", cfg_arq ? "on" : "off");
                break;
            case LINK_SET_TEST:
                set_test(a == 0 ? TEST_DATA : a == 255 ? TEST_ON : a == 254 ? TEST_OFF : TEST_BLINK, a);
                break;
            case LINK_SCAN_CMD: /* PC -> Zybo -> 여기: Source 태스크가 I2C로 Uno에 전달 */
                if (a <= 2u) {
                    scan_req = a;
                    logln("scan: request %u from Zybo", a);
                }
                break;
            case LINK_PING:
                ping_id = a;
                ping_req = 1;
                break;
            case LINK_RANGE_A0:
            case LINK_RANGE_A1:
            case LINK_RANGE_B0:
            case LINK_RANGE_B1:
                scan_range[t - LINK_RANGE_A0] = (a > 180u) ? 180u : a;
                if (t == LINK_RANGE_B1) range_req = 1;
                break;
            case LINK_SERVO_A:
                servo_a = (a > 180u) ? 180u : a;
                break;
            case LINK_SERVO_B:
                servo_b = (a > 180u) ? 180u : a;
                servo_req = 1;
                break;
            case LINK_SET_RATE:
                cfg_rate_override = (a < LIFI_RATE_COUNT) ? a : 0xFF;
                logln("cfg: rate %s (next image)", a < LIFI_RATE_COUNT ? "fixed by PC" : "from pot");
                break;
            default:
                break;
            }
        }
    }
}

/* ================================================================== Arq (4) */
static uint8_t parked; /* 윈도우를 W로 줄이려고 Arq가 쥐고 있는 토큰 수 */

static int slot_of_seq(uint8_t seq)
{
    for (int i = 0; i < (int)LIFI_WINDOW_MAX; i++) {
        if (slots[i].state != SLOT_FREE && slots[i].seq == seq) return i;
    }
    return -1;
}

static void free_slot(int s)
{
    xTimerStop(tmrRetx[s], 0);
    slots[s].state = SLOT_FREE;
    xSemaphoreGive(semWindow);
}

static void retx_cb(TimerHandle_t t)
{
    arq_evt_t e = {AQ_TMO, 0, (uint8_t)(uintptr_t)pvTimerGetTimerID(t)};
    e.seq = slots[e.slot].seq;
    xQueueSend(qArq, &e, 0);
    xEventGroupSetBits(evArq, EVA_TMO);
}

static void requeue_front(int s)
{
    slots[s].state = SLOT_QUEUED;
    slots[s].retx++;
    xQueueSendToFront(qTx, &(uint8_t){(uint8_t)s}, 0);
    xSemaphoreTake(lockStats, portMAX_DELAY);
    stats.retx++;
    xSemaphoreGive(lockStats);
}

static void task_arq(void *arg)
{
    (void)arg;
    uint8_t consec_tmo = 0;
    for (;;) {
        /* ACK / NAK / 타임아웃 / 송출 완료 / 동기화 중 먼저 온 것 (OR) */
        xEventGroupWaitBits(evArq, EVA_ALL, pdTRUE, pdFALSE, portMAX_DELAY);
        arq_evt_t e;
        while (xQueueReceive(qArq, &e, 0) == pdTRUE) {
            int s;
            switch (e.kind) {
            case AQ_TXDONE:
                s = e.slot;
                if (slots[s].state != SLOT_QUEUED || slots[s].seq != e.seq) break;
                slots[s].state = SLOT_SENT;
                slots[s].t_sent = xTaskGetTickCount();
                if (arq_on) {
                    xTimerChangePeriod(tmrRetx[s], pdMS_TO_TICKS(RETX_TIMEOUT_MS), 0); /* 시작 */
                } else {
                    free_slot(s); /* ARQ 끔: 보낸 즉시 칸 반환 */
                }
                xSemaphoreTake(lockStats, portMAX_DELAY);
                stats.frames++;
                xSemaphoreGive(lockStats);
                break;
            case AQ_ACK:
                s = slot_of_seq(e.seq);
                xSemaphoreTake(lockStats, portMAX_DELAY);
                stats.acks++;
                if (s < 0 || slots[s].state != SLOT_SENT) {
                    stats.dup_acks++;
                } else {
                    uint32_t rtt = (xTaskGetTickCount() - slots[s].t_sent) * portTICK_PERIOD_MS;
                    if (rtt > stats.rtt_max_ms) stats.rtt_max_ms = rtt;
                    stats.rtt_sum_ms += rtt;
                    stats.rtt_n++;
                }
                xSemaphoreGive(lockStats);
                if (s >= 0 && slots[s].state == SLOT_SENT) {
                    free_slot(s);
                    consec_tmo = 0;
                }
                break;
            case AQ_NAK:
                s = slot_of_seq(e.seq);
                xSemaphoreTake(lockStats, portMAX_DELAY);
                stats.naks++;
                xSemaphoreGive(lockStats);
                if (arq_on && s >= 0 && slots[s].state == SLOT_SENT) {
                    xTimerStop(tmrRetx[s], 0);
                    requeue_front(s); /* NAK → 즉시 재전송 */
                }
                break;
            case AQ_TMO:
                s = e.slot;
                if (!arq_on || slots[s].state != SLOT_SENT) break;
                xSemaphoreTake(lockStats, portMAX_DELAY);
                stats.tmos++;
                xSemaphoreGive(lockStats);
                if (++consec_tmo >= LINK_LOST_TMO) {
                    logln("arq: %u timeouts in a row -> link lost", consec_tmo);
                    consec_tmo = 0;
                    xQueueReset(qTx);
                    for (int i = 0; i < (int)LIFI_WINDOW_MAX; i++) {
                        if (slots[i].state != SLOT_FREE) free_slot(i);
                    }
                    xEventGroupSetBits(evLink, LNK_LOST);
                } else {
                    requeue_front(s);
                }
                break;
            case AQ_SYNC:
                /* 그림 경계: 모든 칸이 비어 있다. W·ARQ 적용 후 Src와 랑데부 */
                while (parked) {
                    xSemaphoreGive(semWindow);
                    parked--;
                }
                arq_on = cfg_arq;
                while (parked < LIFI_WINDOW_MAX - cfg_w && xSemaphoreTake(semWindow, 0) == pdTRUE) parked++;
                consec_tmo = 0;
                xEventGroupSync(evLink, LNK_SYNC_ARQ, LNK_SYNC_SRC | LNK_SYNC_ARQ, pdMS_TO_TICKS(2000));
                break;
            default:
                break;
            }
        }
    }
}

/* ================================================================== Src (3) */
static int uno_status(uint8_t st[4])
{
    int r = i2c1_read(UNO_I2C_ADDR, st, 4);
    if (r || st[0] != 0xC3) {
        xSemaphoreTake(lockStats, portMAX_DELAY);
        stats.i2c_err++;
        xSemaphoreGive(lockStats);
        return -1;
    }
    return 0;
}

static int uno_cmd(uint8_t cmd, uint8_t arg)
{
    uint8_t b[2] = {cmd, arg};
    return i2c1_write(UNO_I2C_ADDR, b, 2);
}

/* Uno SPI 조각 한 번 읽기 (35 B). MOSI 0 = 0x80|idx (이 행을 이번 조각으로 보내 달라, 스캐너 Uno),
 * MOSI 1 = 0x40|a (스캔 명령, 없으면 0). MISO 0 = 0x5A 그림 Uno / 0x5B 스캔 Uno.
 * 반환: 0 정상 (out, *mark), -1 실패 (*mark = 받은 첫 바이트) */
static int uno_spi_chunk_p(uint8_t idx, uint8_t cmd, const uint8_t *par, unsigned npar, uint8_t out[32], uint8_t *mark)
{
    uint8_t b[35];
    spi2_select(1);
    delay_us(80);
    for (unsigned i = 0; i < sizeof b; i++) {
        uint8_t tx = (i == 0) ? (uint8_t)(0x80u | idx) : (i == 1) ? cmd : (i - 2u < npar) ? par[i - 2u] : 0x00u;
        b[i] = spi2_xfer(tx);
        delay_us(60); /* Uno ISR이 다음 바이트를 SPDR에 넣을 시간 */
    }
    spi2_select(0);
    *mark = b[0];
    uint8_t sum = 0;
    for (unsigned i = 1; i < 34; i++) sum = (uint8_t)(sum + b[i]);
    if ((b[0] == 0x5A || b[0] == 0x5B) && (b[1] & 0x0Fu) == idx && sum == b[34]) {
        if (out) memcpy(out, &b[2], 32);
        return 0;
    }
    return -1;
}

static int uno_spi_chunk(uint8_t idx, uint8_t cmd, uint8_t out[32], uint8_t *mark)
{
    return uno_spi_chunk_p(idx, cmd, NULL, 0, out, mark);
}

/* Uno 찾기: I2C 상태가 있으면 I2C+SPI, 없으면 SPI 조각 0이 읽히는지로 (I2C 선 없이 SPI만 연결) */
static void uno_probe(void)
{
    uint8_t st[4], mark = 0;
    uno_i2c = (uno_status(st) == 0);
    if (uno_i2c) {
        uno_ok = 1;
        uno_scan = (st[1] & 0x80u) ? 1u : 0u;
        return;
    }
    uno_ok = 0;
    for (int k = 0; k < 3 && !uno_ok; k++) {
        if (uno_spi_chunk(0, 0, NULL, &mark) == 0) uno_ok = 1;
        else vTaskDelay(pdMS_TO_TICKS(10));
    }
    uno_scan = uno_ok && mark == 0x5B;
}

/* PC 스캔 요청을 Uno에 전달 (0 정지, 1 1회, 2 연속): I2C 05 a, I2C가 없으면 SPI MOSI 0x40|a */
static void uno_forward_servo_req(void)
{
    if (!servo_req) return;
    servo_req = 0;
    if (!uno_ok) uno_probe();
    if (!uno_ok) {
        logln("servo: Uno not answering, dropped");
        return;
    }
    uint8_t mark, par[2] = {servo_a, servo_b}; /* MOSI 1 = 0x48 각도 명령, 2 = D5 도, 3 = D6 도 */
    uno_spi_chunk_p(0, 0x48u, par, 2, NULL, &mark);
    logln("servo: D5 %u deg, D6 %u deg -> Uno (SPI)", servo_a, servo_b);
}

static void link_send(uint8_t type, uint8_t arg);

/* 연결 점검: PONG(UART 양방향) + Uno SPI 16조각 읽기 결과를 Zybo에 보냄. Source 태스크에서만 호출
 * (UART 송신·SPI는 이 태스크만 쓴다) */
static void uno_link_test(void)
{
    if (!ping_req) return;
    ping_req = 0;
    link_send(LINK_PONG, ping_id);
    uint8_t st[4], buf[32], mark = 0, good = 0, any = 0, scan = 0;
    unsigned bad_mark = 0, bad_sum = 0;
    for (uint8_t row = 0; row < 16; row++) {
        if (uno_spi_chunk(row, 0, buf, &mark) == 0) good++;
        else if (mark == 0x5A || mark == 0x5B) bad_sum++;
        else bad_mark++;
        if (mark == 0x5A || mark == 0x5B) any = 1;
        if (mark == 0x5B) scan = 1;
    }
    uint8_t i2c = (uno_status(st) == 0);
    link_send(LINK_SPI_TEST, (uint8_t)(good | (scan << 5) | (i2c << 6) | (any << 7)));
    logln("linktest: UART PONG id=%u sent; SPI Uno %u/16 chunks ok (checksum/row err %u, no answer %u), %s, I2C %s",
          ping_id, good, bad_sum, bad_mark, scan ? "scanner 0x5B" : any ? "picture Uno 0x5A" : "no Uno",
          i2c ? "yes" : "no");
    if (good) {
        uno_ok = 1;
        uno_scan = scan;
    }
}

/* 스캔 범위를 Uno에 전달: MOSI 1 = 0x49, 2..5 = D5 시작, D5 끝, D6 시작, D6 끝 (도) */
static void uno_forward_range_req(void)
{
    if (!range_req) return;
    range_req = 0;
    if (!uno_ok) uno_probe();
    if (!uno_ok) {
        logln("range: Uno not answering, dropped");
        return;
    }
    uint8_t mark, par[4] = {scan_range[0], scan_range[1], scan_range[2], scan_range[3]};
    uno_spi_chunk_p(0, 0x49u, par, 4, NULL, &mark);
    logln("range: D5 %u..%u deg, D6 %u..%u deg -> Uno (SPI)", par[0], par[1], par[2], par[3]);
}

static void uno_forward_scan_req(void)
{
    uno_link_test();
    uno_forward_range_req(); /* 범위를 스캔 명령보다 먼저 보낸다 */
    uno_forward_servo_req();
    uint8_t r = scan_req;
    if (r == SCAN_REQ_NONE) return;
    scan_req = SCAN_REQ_NONE;
    static const char *const nm[3] = {"stop", "once", "loop"};
    if (!uno_ok) uno_probe(); /* 부팅 때 Uno가 없었어도 지금 다시 확인 */
    if (!uno_ok) {
        logln("scan: Uno not answering (SPI/I2C), '%s' dropped", nm[r]);
    } else if (uno_i2c) {
        if (uno_cmd(0x05, r) == 0) logln("scan: %s -> Uno (I2C)", nm[r]);
        else logln("scan: I2C write failed (%s)", nm[r]);
    } else {
        uint8_t mark;
        uno_spi_chunk(0, (uint8_t)(0x40u | r), NULL, &mark); /* 명령은 MOSI 둘째 바이트에서 바로 적용 */
        logln("scan: %s -> Uno (SPI)", nm[r]);
    }
}

/* Uno 응답 35 B: 0x5A/0x5B | (img<<4|idx) | 데이터 32 | 합계(바이트 1..33)
 * 스캐너 Uno는 MOSI로 요청한 행을 바로 보낸다. 그림 Uno는 번호가 다르면 I2C SEEK로 다시 맞춘다. */
static int uno_read_chunk(uint8_t idx, uint8_t out[32])
{
    for (int attempt = 0; attempt < 6; attempt++) {
        uint8_t mark;
        if (uno_spi_chunk(idx, 0, out, &mark) == 0) return 0;
        xSemaphoreTake(lockStats, portMAX_DELAY);
        stats.spi_retry++;
        xSemaphoreGive(lockStats);
        if (uno_i2c && (mark == 0x5A || attempt >= 2)) uno_cmd(0x04, idx); /* SEEK: 순서 어긋남/손상 복구 */
        vTaskDelay(pdMS_TO_TICKS(8 + attempt * 8)); /* Uno 태스크가 조각을 준비할 시간 (틱 ≈ 15 ms) */
    }
    xSemaphoreTake(lockStats, portMAX_DELAY);
    stats.spi_err++;
    xSemaphoreGive(lockStats);
    return -1;
}

/* Uno가 없을 때 내장 시험 패턴: 테두리 + 대각선 + 'N' */
static void builtin_chunk(uint8_t idx, uint8_t out[32])
{
    for (unsigned b = 0; b < 32; b++) {
        unsigned y = idx * 4u + b / 8u, x0 = (b % 8u) * 8u;
        uint8_t v = 0;
        for (unsigned k = 0; k < 8; k++) {
            unsigned x = x0 + k;
            int on = (x == 0 || y == 0 || x == 63 || y == 63) || (x == y) || (x + y == 63) ||
                     ((y >= 20 && y < 44) && (x == 24 || x == 39 || (x >= 24 && x < 40 && x - 24 == (y - 20) * 15 / 23)));
            if (on) v |= (uint8_t)(0x80u >> k);
        }
        out[b] = v;
    }
}

static void link_send(uint8_t type, uint8_t arg)
{
    uint8_t f[LINK_FRAME_LEN];
    link_build(f, type, arg);
    link_uart_send(f, sizeof f);
}

static int all_slots_free(void)
{
    for (unsigned i = 0; i < LIFI_WINDOW_MAX; i++) {
        if (slots[i].state != SLOT_FREE) return 0;
    }
    return uxQueueMessagesWaiting(qTx) == 0 && !cur_active;
}

static void task_src(void *arg)
{
    (void)arg;
    uint8_t tag = 0;
    for (;;) {
        /* -------------------- 링크 수립 -------------------- */
        link_state = 0;
        xEventGroupClearBits(evLink, LNK_ZYBO_OK | LNK_UNO_OK | LNK_LOST);
        uint8_t st[4];
        uno_probe();
        if (!uno_ok) logln("src: Uno not answering (I2C and SPI) -> built-in test pattern");
        else logln("src: Uno source = %s via %s", uno_scan ? "16x16 scan map (lifi_scan_uno)" : "pictures (lifi_uno)",
                   uno_i2c ? "I2C+SPI" : "SPI only");
        xEventGroupSetBits(evLink, LNK_UNO_OK);

        uint8_t rate = (cfg_rate_override < LIFI_RATE_COUNT) ? cfg_rate_override : ui_rate;
        while (!all_slots_free()) vTaskDelay(pdMS_TO_TICKS(5));
        cur_rate = rate;
        tx_phy_set_rate(2u * lifi_rate_bps(rate));

        unsigned tries = 0;
        do {
            uno_forward_scan_req(); /* 링크가 아직 안 붙어도 스캔 요청은 전달 */
            link_send(LINK_HELLO, rate);
            if ((tries++ % 10u) == 0) logln("src: HELLO rate=%u bps, waiting for Zybo READY", lifi_rate_bps(rate));
        } while (!(xEventGroupWaitBits(evLink, LNK_ZYBO_OK, pdFALSE, pdTRUE, pdMS_TO_TICKS(300)) & LNK_ZYBO_OK));

        /* 세 보드 모두 준비 (AND) */
        xEventGroupWaitBits(evLink, LNK_UNO_OK | LNK_ZYBO_OK | LNK_TX_OK, pdFALSE, pdTRUE, portMAX_DELAY);
        logln("src: link up (Uno %s, Zybo READY, TX DMA running)", uno_ok ? "OK" : "absent");

        /* -------------------- 그림 반복 송신 -------------------- */
        for (;;) {
            /* Arq와 랑데부: W/ARQ 설정 반영 */
            arq_evt_t e = {AQ_SYNC, 0, 0};
            xQueueSend(qArq, &e, portMAX_DELAY);
            xEventGroupSetBits(evArq, EVA_SYNC);
            xEventGroupSync(evLink, LNK_SYNC_SRC, LNK_SYNC_SRC | LNK_SYNC_ARQ, pdMS_TO_TICKS(2000));

            uint8_t img = 0;
            uno_forward_scan_req();
            if (uno_ok && uno_i2c && uno_status(st) == 0) {
                uno_scan = (st[1] & 0x80u) ? 1u : 0u;
                img = st[2] & 0x7Fu;
                uno_cmd(0x01, img); /* SELECT → Uno가 조각 0부터 준비 */
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            tag = (uint8_t)((tag + 1u) & 0x0Fu);
            /* Zybo에 이번 그림의 종류를 먼저 알림 (UART 0.4 ms, 첫 빛 프레임보다 훨씬 빠름) */
            link_send(LINK_IMG_KIND, (uint8_t)((((uno_ok && uno_scan) ? LIFI_KIND_SCAN : LIFI_KIND_BITMAP) << 4) | tag));
            link_state = 1;
            int lost = 0;
            for (uint8_t idx = 0; idx < LIFI_FRAMES_PER_IMG && !lost; idx++) {
                while (xSemaphoreTake(semWindow, pdMS_TO_TICKS(500)) != pdTRUE) {
                    uno_forward_scan_req();
                    if (xEventGroupGetBits(evLink) & LNK_LOST) {
                        lost = 1;
                        break;
                    }
                }
                if (lost) break;
                uint8_t pay[32];
                uno_forward_scan_req(); /* 그림 한 장(수 초) 안에서도 바로 전달 */
                if (!uno_ok || uno_read_chunk(idx, pay) != 0) builtin_chunk(idx, pay);
                int s = -1;
                for (int i = 0; i < (int)LIFI_WINDOW_MAX; i++) {
                    if (slots[i].state == SLOT_FREE) {
                        s = i;
                        break;
                    }
                }
                configASSERT(s >= 0);
                slots[s].seq = LIFI_SEQ(tag, idx);
                slots[s].len = (uint8_t)lifi_build_frame(slots[s].bytes, slots[s].seq, pay, 32);
                slots[s].retx = 0;
                slots[s].state = SLOT_QUEUED;
                xQueueSendToBack(qTx, &(uint8_t){(uint8_t)s}, portMAX_DELAY);
            }
            /* 모든 칸 ACK 대기 */
            while (!lost && !all_slots_free()) {
                if (xEventGroupGetBits(evLink) & LNK_LOST) lost = 1;
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            if (lost) break; /* 링크 재수립 */
            link_send(LINK_IMG_DONE, tag);
            xSemaphoreTake(lockStats, portMAX_DELAY);
            stats.images++;
            xSemaphoreGive(lockStats);
            link_state = 2;
            vTaskDelay(pdMS_TO_TICKS(REPEAT_GAP_MS));
            uint8_t want = (cfg_rate_override < LIFI_RATE_COUNT) ? cfg_rate_override : ui_rate;
            if (want != cur_rate) break; /* 새 속도로 HELLO 다시 */
        }
    }
}

/* ================================================================== MidLoad (2) */
static void task_midload(void *arg)
{
    (void)arg;
    for (;;) {
        if (!midload_on) {
            xSemaphoreTake(semButton, portMAX_DELAY);
            vTaskDelay(pdMS_TO_TICKS(50)); /* 채터링 */
            xSemaphoreTake(semButton, 0);
            midload_on = 1;
            logln("midload: ON (%u ms busy / 20 ms sleep)", MIDLOAD_BUSY_MS);
        }
        /* 100 ms 동안 CPU 점유 (Stats보다 높고 TxFeed보다 낮은 중간 우선순위) */
        uint32_t t0 = dwt_cycles();
        while (cycles_to_us(dwt_cycles() - t0) < MIDLOAD_BUSY_MS * 1000u) {
        }
        if (xSemaphoreTake(semButton, pdMS_TO_TICKS(20)) == pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(50));
            xSemaphoreTake(semButton, 0);
            midload_on = 0;
            logln("midload: OFF");
        }
    }
}

/* ================================================================== Ui (2) */
static void task_ui(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    unsigned blink = 0;
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(50));
        /* VCP 콘솔 명령: laser data | laser on | laser off | laser HZ (1~2000) */
        {
            static char line[24];
            static unsigned len;
            uint8_t c;
            while (xStreamBufferReceive(sbCon, &c, 1, 0) == 1) {
                if (c != '\r' && c != '\n') {
                    if (len < sizeof line - 1u) line[len++] = (char)c;
                    continue;
                }
                line[len] = 0;
                if (len >= 5 && memcmp(line, "laser", 5) == 0) {
                    const char *a = line + 5;
                    while (*a == ' ') a++;
                    if (memcmp(a, "on", 2) == 0) set_test(TEST_ON, 1);
                    else if (memcmp(a, "off", 3) == 0) set_test(TEST_OFF, 1);
                    else if (*a >= '1' && *a <= '9') {
                        unsigned hz = 0;
                        while (*a >= '0' && *a <= '9') hz = hz * 10u + (unsigned)(*a++ - '0');
                        set_test(TEST_BLINK, (uint16_t)(hz > 2000u ? 2000u : hz));
                    } else set_test(TEST_DATA, 1);
                } else if (len >= 8 && memcmp(line, "linktest", 8) == 0) {
                    ping_id = 0;
                    ping_req = 1;
                } else if (len >= 5 && memcmp(line, "range", 5) == 0) { /* range A0 A1 B0 B1 (도) */
                    const char *q = line + 5;
                    unsigned v[4] = {0, 180, 0, 180};
                    for (int k = 0; k < 4; k++) {
                        while (*q == ' ') q++;
                        if (*q >= '0' && *q <= '9') v[k] = 0;
                        while (*q >= '0' && *q <= '9') v[k] = v[k] * 10u + (unsigned)(*q++ - '0');
                        scan_range[k] = (uint8_t)(v[k] > 180u ? 180u : v[k]);
                    }
                    range_req = 1;
                } else if (len >= 5 && memcmp(line, "servo", 5) == 0) { /* servo A B (도) */
                    const char *q = line + 5;
                    unsigned v[2] = {0, 0};
                    for (int k = 0; k < 2; k++) {
                        while (*q == ' ') q++;
                        while (*q >= '0' && *q <= '9') v[k] = v[k] * 10u + (unsigned)(*q++ - '0');
                    }
                    servo_a = (uint8_t)(v[0] > 180u ? 180u : v[0]);
                    servo_b = (uint8_t)(v[1] > 180u ? 180u : v[1]);
                    servo_req = 1;
                } else if (len >= 4 && memcmp(line, "scan", 4) == 0) {
                    const char *a = line + 4;
                    while (*a == ' ') a++;
                    if (memcmp(a, "once", 4) == 0 || *a == 0) scan_req = 1;
                    else if (memcmp(a, "loop", 4) == 0) scan_req = 2;
                    else if (memcmp(a, "stop", 4) == 0) scan_req = 0;
                    else logln("scan: once | loop | stop");
                } else if (len) {
                    logln("commands: laser data | laser on | laser off | laser HZ (1..2000) | scan once|loop|stop | servo A B | range A0 A1 B0 B1 | linktest");
                }
                len = 0;
            }
        }
        /* 가변저항 0..4095 → 속도 코드 0..5 (히스테리시스 ±40) */
        uint16_t a = adc_pot_avg();
        uint32_t step = 4096u / LIFI_RATE_COUNT;
        uint8_t r = (uint8_t)(a / step);
        if (r >= LIFI_RATE_COUNT) r = LIFI_RATE_COUNT - 1;
        if (r != ui_rate) {
            uint32_t centre = r * step + step / 2u;
            if ((a > centre ? a - centre : centre - a) < step / 2u - 40u) ui_rate = r;
        }
        blink++;
        /* 상태 색: 빨강 = 링크 수립 중, 파랑 = 송신, 초록 = 휴지, 마젠타 깜빡임 = MidLoad */
        uint8_t R = 0, G = 0, B = 0;
        if (link_state == 0) R = (blink & 8u) ? 160 : 20;
        else if (link_state == 1) B = 160;
        else G = 120;
        if (midload_on && (blink & 4u)) {
            R = 160;
            B = 160;
            G = 0;
        }
        rgb_set(R, G, B);
    }
}

/* ================================================================== Stats (1) */
static void task_stats(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    unsigned n = 0;
    uint32_t idle_prev = 0, idle_max = 1;
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(200));
        /* 통계 블록을 잠그고 약 5 ms 동안 복사 (긴 임계구역 → 역전 실험의 핵심) */
        stats_t snap;
        xSemaphoreTake(lockStats, portMAX_DELAY);
        uint32_t t0 = dwt_cycles();
        uint8_t maxp = (uint8_t)uxTaskPriorityGet(NULL);
        while (cycles_to_us(dwt_cycles() - t0) < STATS_HOLD_MS * 1000u) {
            UBaseType_t p = uxTaskPriorityGet(NULL); /* 상속되면 5로 보인다 */
            if (p > maxp) maxp = (uint8_t)p;
        }
        if (maxp > stats.inherit_prio) stats.inherit_prio = maxp;
        snap = stats;
        if (++n % 5u == 0) {
            stats.feed_max_us = 0;
            stats.lockwait_max_us = 0;
            stats.rtt_max_ms = 0;
            stats.inherit_prio = 0;
        }
        xSemaphoreGive(lockStats);
        if (n % 5u) continue;

        uint32_t idle = idle_cnt - idle_prev;
        idle_prev = idle_cnt;
        if (idle > idle_max) idle_max = idle;
        uint32_t cpu = 100u - (uint32_t)((uint64_t)idle * 100u / idle_max);
        char b[200];
        mini_snprintf(b, sizeof b,
                      "N t=%u st=%u img=%u fr=%u ack=%u nak=%u tmo=%u retx=%u dupack=%u und=%u feed_us=%u "
                      "lockwait_us=%u inh=%u rtt_ms=%u/%u W=%u arq=%u rate=%u mid=%u lock=%s cpu=%u spi=%u/%u i2c_err=%u\n",
                      (unsigned)(xTaskGetTickCount() / 1000u), link_state, snap.images, snap.frames, snap.acks,
                      snap.naks, snap.tmos, snap.retx, snap.dup_acks, snap.underruns, snap.feed_max_us,
                      snap.lockwait_max_us, snap.inherit_prio, snap.rtt_n ? snap.rtt_sum_ms / snap.rtt_n : 0u,
                      snap.rtt_max_ms, cfg_w, arq_on, lifi_rate_bps(cur_rate), midload_on,
                      LOCK_BINSEM ? "BINSEM" : "MUTEX", cpu, snap.spi_retry, snap.spi_err, snap.i2c_err);
        if (xSemaphoreTake(mtxCon, pdMS_TO_TICKS(100)) == pdTRUE) {
            con_puts(b);
            xSemaphoreGive(mtxCon);
        }
    }
}

/* ================================================================== 훅 / main */
void vApplicationIdleHook(void)
{
    idle_cnt++;
}

void vApplicationStackOverflowHook(TaskHandle_t t, char *name)
{
    (void)t;
    taskDISABLE_INTERRUPTS();
    con_puts("\nFATAL stack overflow: ");
    con_puts(name);
    for (;;) {
    }
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    con_puts("\nFATAL malloc failed\n");
    for (;;) {
    }
}

void lifi_assert_failed(const char *file, int line)
{
    taskDISABLE_INTERRUPTS();
    char b[96];
    mini_snprintf(b, sizeof b, "\nASSERT %s:%d\n", file, line);
    con_puts(b);
    for (;;) {
    }
}

int main(void)
{
    board_init();
    link_uart_init();
    spi2_init();
    i2c1_init();
    adc_init();
    rgb_init();
    button_init();
    NVIC_SetPriorityGrouping(0); /* FreeRTOS: 우선순위 비트 전부 선점 */
    con_puts("\n==== PRJ3 LiFi transmitter (NUCLEO-F103RB, FreeRTOS) ====\n");
    con_puts(LOCK_BINSEM ? "stats lock: BINARY SEMAPHORE (priority inversion build)\n"
                         : "stats lock: MUTEX (priority inheritance)\n");

    semWindow = xSemaphoreCreateCounting(LIFI_WINDOW_MAX, LIFI_WINDOW_MAX);
#if LOCK_BINSEM
    lockStats = xSemaphoreCreateBinary();
    xSemaphoreGive(lockStats);
#else
    lockStats = xSemaphoreCreateMutex();
#endif
    semButton = xSemaphoreCreateBinary();
    mtxCon = xSemaphoreCreateMutex();
    qTx = xQueueCreate(LIFI_WINDOW_MAX, sizeof(uint8_t));
    qArq = xQueueCreate(24, sizeof(arq_evt_t));
    sbLink = xStreamBufferCreate(64, 1);
    sbCon = xStreamBufferCreate(32, 1);
    evArq = xEventGroupCreate();
    evLink = xEventGroupCreate();
    for (unsigned i = 0; i < LIFI_WINDOW_MAX; i++) {
        tmrRetx[i] = xTimerCreate("retx", pdMS_TO_TICKS(RETX_TIMEOUT_MS), pdFALSE, (void *)(uintptr_t)i, retx_cb);
    }

    xTaskCreate(task_txfeed, "TxFeed", 160, NULL, 5, &hTxFeed);
    xTaskCreate(task_linkrx, "LinkRx", 160, NULL, 4, NULL);
    xTaskCreate(task_arq, "Arq", 192, NULL, 4, NULL);
    xTaskCreate(task_src, "Src", 256, NULL, 3, NULL);
    xTaskCreate(task_midload, "MidLoad", 160, NULL, 2, NULL);
    xTaskCreate(task_ui, "Ui", 160, NULL, 2, NULL);
    xTaskCreate(task_stats, "Stats", 256, NULL, 1, &hStats);
    vTaskStartScheduler();
    for (;;) {
    }
}
