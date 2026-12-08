/*
 * lifi_uno.ino — Arduino Uno: 그림 원본(SPI 슬레이브) + 설정/상태(I2C 슬레이브 0x42)
 *
 * 필요 라이브러리: "FreeRTOS" by Richard Barry / Phillip Stevens (feilipu, Arduino 라이브러리 관리자)
 *   → Arduino_FreeRTOS.h. 틱은 워치독 타이머(약 15 ms), 스케줄러는 setup()이 끝나면 자동으로 시작한다.
 *
 * 역할 (docs/PROTOCOL.md)
 *   SPI 슬레이브 (D10 SS, D11 MOSI, D12 MISO, D13 SCK, 모드 0)
 *     Nucleo가 SS를 내리고 35 B를 읽는다: 0x5A | (img<<4 | idx) | 데이터 32 B | 합계(바이트 1..33)
 *     이중 버퍼: SS가 올라가면(PCINT2) ISR은 미리 준비된 다음 버퍼로 바꾸기만 하고 semSpi를 준다.
 *     SpiSrc 태스크가 그 다음 조각을 PROGMEM에서 예비 버퍼로 준비한다. 태스크가 늦으면(틱 15 ms)
 *     ISR이 직접 채우고 n_late를 센다 → Nucleo는 재시도 없이 항상 바로 읽는다.
 *   I2C 슬레이브 0x42 (A4 SDA, A5 SCL, 4.7 kΩ 풀업은 Nucleo 쪽에서 5 V로)
 *     읽기 4 B : 0xC3, n_images, sel(bit7 = 시험 패턴), chunk_idx
 *     쓰기 2 B : 0x01 SELECT n / 0x02 TESTPAT n / 0x04 SEEK idx
 *   D2 (INT0) 버튼 → 다음 그림 선택 (GND로 누름, 내부 풀업)
 *   D13은 SCK라 내장 LED를 쓸 수 없으므로 상태 LED는 D7 (220 Ω → LED → GND)
 *
 * FreeRTOS 객체
 *   semSpi (이진 세마포어) SPI 청크 완료 ISR(SS 상승) → SpiSrc: 다음 조각 준비
 *   qEvt   (큐)          ISR(TWI/SPI) → Cfg 태스크: I2C 명령·이벤트 기록
 *   semBtn (이진 세마포어) INT0 → Cfg 태스크: 그림 넘김
 *   mtxSer (뮤텍스)       Serial 출력 보호 (Cfg, SpiSrc)
 * 태스크: SpiSrc(3) 조각 미리 준비, Cfg(2) 명령·버튼·로그, Led(1) 상태 표시
 */
#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include <semphr.h>
#include <avr/pgmspace.h>

#include "images.h"

#define I2C_ADDR 0x42
#define CHUNK_LEN 35
#define FRAMES_PER_IMG 16
#define PIN_BTN 2
#define PIN_LED 7

/* ------------------------------------------------------------ 공유 상태 */
static volatile uint8_t sel_img = 0;      /* 선택된 그림 */
static volatile uint8_t testpat = 0;      /* 1이면 시험 패턴 */
static volatile uint8_t testpat_n = 0;
static volatile uint8_t chunk_idx = 0;    /* 현재 버퍼(cur)에 들어 있는 조각 번호 */
static volatile uint8_t buf[2][CHUNK_LEN];
static volatile uint8_t buf_ready[2];     /* 예비 버퍼에 다음 조각이 준비됐는가 */
static volatile uint8_t buf_idx[2];
static volatile uint8_t cur = 0;          /* SPI가 내보내는 버퍼 */
static volatile uint8_t tx_pos = 0;       /* 이번 SS 구간에서 보낸 바이트 수 */
static volatile uint16_t n_chunks = 0, n_short = 0, n_i2c = 0, n_late = 0;

enum { EV_SELECT = 1, EV_TESTPAT, EV_SEEK, EV_CHUNK_DONE, EV_SHORT, EV_BUTTON };
typedef struct {
    uint8_t kind, arg;
} evt_t;

static QueueHandle_t qEvt;
static SemaphoreHandle_t semBtn, semSpi, mtxSer;

/* ------------------------------------------------------------ 조각 준비 */
static uint8_t testpat_byte(uint8_t n, uint8_t row, uint8_t xb)
{
    switch (n & 3) {
    case 0: return 0xAA;                          /* 세로 줄무늬 */
    case 1: return (row & 1) ? 0xFF : 0x00;       /* 가로 줄무늬 (긴 1/0 연속) */
    case 2: return 0xFF;                          /* 전부 켬 */
    default: return (uint8_t)(row * 8 + xb);      /* 카운터: 바이트 위치 확인용 */
    }
}

/* 35 B 조각을 out에 만든다 (인터럽트 상태와 무관, 약 15 µs) */
static void build_chunk(volatile uint8_t *out, uint8_t img, uint8_t idx, uint8_t tp, uint8_t tpn)
{
    idx &= 0x0F;
    out[0] = 0x5A;
    out[1] = (uint8_t)((img << 4) | idx);
    uint8_t sum = out[1];
    for (uint8_t i = 0; i < 32; i++) {
        uint8_t row = idx * 4 + i / 8, xb = i % 8;
        uint8_t v = tp ? testpat_byte(tpn, row, xb) : pgm_read_byte(&IMAGES[img][row * 8 + xb]);
        out[2 + i] = v;
        sum += v;
    }
    out[34] = sum;
}

/* 현재 버퍼를 idx로 다시 채우고 예비 버퍼는 무효화 (ISR 또는 인터럽트 금지 상태에서 호출) */
static void load_current_locked(uint8_t idx)
{
    chunk_idx = idx & 0x0F;
    build_chunk(buf[cur], sel_img, chunk_idx, testpat, testpat_n);
    buf_ready[cur ^ 1] = 0;
    tx_pos = 0;
    SPDR = buf[cur][0]; /* 첫 바이트는 SS가 내려오기 전에 미리 넣어 둔다 */
}

/* ------------------------------------------------------------ SPI 슬레이브 */
ISR(SPI_STC_vect)
{
    uint8_t p = tx_pos + 1;
    tx_pos = p;
    SPDR = (p < CHUNK_LEN) ? buf[cur][p] : 0x00;
}

/* SS(D10 = PB2) 상승 = 한 번의 읽기 끝 (SPI 청크 완료) */
ISR(PCINT0_vect)
{
    if (!(PINB & _BV(PB2))) return; /* 하강은 무시 */
    if (tx_pos >= CHUNK_LEN) {
        n_chunks++;
        uint8_t next = (chunk_idx + 1) & 0x0F, o = cur ^ 1;
        if (!(buf_ready[o] && buf_idx[o] == next)) { /* SpiSrc가 아직 못 했으면 직접 */
            build_chunk(buf[o], sel_img, next, testpat, testpat_n);
            n_late++;
        }
        buf_ready[cur] = 0;
        cur = o;
        chunk_idx = next;
        buf_ready[o] = 0;
        if (next == 0) {
            evt_t e = {EV_CHUNK_DONE, FRAMES_PER_IMG - 1};
            xQueueSendFromISR(qEvt, &e, NULL);
        }
    } else {
        n_short++; /* 중간에 끊김: 같은 조각을 처음부터 */
        evt_t e = {EV_SHORT, tx_pos};
        xQueueSendFromISR(qEvt, &e, NULL);
    }
    tx_pos = 0;
    SPDR = buf[cur][0];
    xSemaphoreGiveFromISR(semSpi, NULL); /* SpiSrc: 그 다음 조각을 예비 버퍼에 */
}

/* ------------------------------------------------------------ I2C 슬레이브 (TWI 레지스터 직접 제어) */
static volatile uint8_t i2c_rx[4], i2c_rx_n, i2c_tx[4], i2c_tx_i;

static void i2c_command(uint8_t cmd, uint8_t arg)
{
    evt_t e = {0, arg};
    switch (cmd) {
    case 0x01: /* SELECT n: 그림 고르고 조각 0부터 */
        sel_img = (arg < N_IMAGES) ? arg : 0;
        testpat = 0;
        chunk_idx = 0;
        e.kind = EV_SELECT;
        break;
    case 0x02: /* TESTPAT n */
        testpat = 1;
        testpat_n = arg;
        chunk_idx = 0;
        e.kind = EV_TESTPAT;
        break;
    case 0x04: /* SEEK idx: Nucleo가 순서를 다시 맞출 때 */
        chunk_idx = arg & 0x0F;
        e.kind = EV_SEEK;
        break;
    default:
        return;
    }
    load_current_locked(chunk_idx);
    xQueueSendFromISR(qEvt, &e, NULL);
    xSemaphoreGiveFromISR(semSpi, NULL);
}

#define TWCR_ACK (_BV(TWINT) | _BV(TWEA) | _BV(TWEN) | _BV(TWIE))

ISR(TWI_vect)
{
    switch (TWSR & 0xF8) {
    case 0x60: /* SLA+W 수신 */
    case 0x68:
        i2c_rx_n = 0;
        break;
    case 0x80: /* 데이터 수신, ACK 보냄 */
        if (i2c_rx_n < sizeof i2c_rx) i2c_rx[i2c_rx_n++] = TWDR;
        break;
    case 0xA0: /* STOP 또는 반복 START */
        if (i2c_rx_n >= 2) i2c_command(i2c_rx[0], i2c_rx[1]);
        i2c_rx_n = 0;
        break;
    case 0xA8: /* SLA+R: 상태 4 B 스냅숏 */
    case 0xB0:
        i2c_tx[0] = 0xC3;
        i2c_tx[1] = N_IMAGES;
        i2c_tx[2] = (uint8_t)(sel_img | (testpat ? 0x80 : 0));
        i2c_tx[3] = chunk_idx;
        i2c_tx_i = 0;
        n_i2c++;
        /* fallthrough */
    case 0xB8: /* 데이터 보냄, ACK 받음 → 다음 바이트 */
        TWDR = (i2c_tx_i < sizeof i2c_tx) ? i2c_tx[i2c_tx_i++] : 0xFF;
        break;
    case 0x00: /* 버스 오류: STOP으로 복구 */
        TWCR = TWCR_ACK | _BV(TWSTO);
        return;
    default: /* 0xC0, 0xC8, 0x88 등 */
        break;
    }
    TWCR = TWCR_ACK;
}

/* ------------------------------------------------------------ 버튼 INT0 (코어가 INT0_vect를 이미 정의하므로 attachInterrupt 사용) */
static void on_button(void)
{
    static uint32_t last;
    uint32_t now = millis();
    if (now - last < 150) return; /* 채터링 */
    last = now;
    xSemaphoreGiveFromISR(semBtn, NULL);
}

/* ------------------------------------------------------------ 태스크 */
static void serial_line(const char *s)
{
    if (xSemaphoreTake(mtxSer, pdMS_TO_TICKS(50)) == pdTRUE) {
        Serial.println(s);
        xSemaphoreGive(mtxSer);
    }
}

/* SpiSrc(3): 조각이 하나 나갈 때마다 그 다음 조각을 예비 버퍼에 미리 만든다 */
static void task_spisrc(void *arg)
{
    (void)arg;
    static uint8_t tmp[CHUNK_LEN];
    for (;;) {
        xSemaphoreTake(semSpi, portMAX_DELAY);
        taskENTER_CRITICAL();
        uint8_t next = (chunk_idx + 1) & 0x0F, o = cur ^ 1;
        uint8_t img = sel_img, tp = testpat, tpn = testpat_n;
        taskEXIT_CRITICAL();
        build_chunk(tmp, img, next, tp, tpn); /* 인터럽트 허용 상태에서 PROGMEM 읽기 */
        taskENTER_CRITICAL();
        /* 그사이 ISR이 버퍼를 바꿨거나 명령이 와서 상황이 달라졌으면 버린다 (다음 신호에서 다시) */
        if (o == (cur ^ 1) && next == ((chunk_idx + 1) & 0x0F) && img == sel_img && tp == testpat) {
            for (uint8_t i = 0; i < CHUNK_LEN; i++) buf[o][i] = tmp[i];
            buf_idx[o] = next;
            buf_ready[o] = 1;
        }
        taskEXIT_CRITICAL();
    }
}

static void task_cfg(void *arg)
{
    (void)arg;
    char b[56];
    for (;;) {
        evt_t e;
        if (xQueueReceive(qEvt, &e, pdMS_TO_TICKS(30)) == pdTRUE) {
            switch (e.kind) {
            case EV_SELECT: snprintf(b, sizeof b, "SELECT img=%u", e.arg); serial_line(b); break;
            case EV_TESTPAT: snprintf(b, sizeof b, "TESTPAT n=%u", e.arg); serial_line(b); break;
            case EV_SEEK: snprintf(b, sizeof b, "SEEK idx=%u", e.arg); serial_line(b); break;
            case EV_SHORT: snprintf(b, sizeof b, "SPI short read (%u B)", e.arg); serial_line(b); break;
            case EV_CHUNK_DONE:
                if (e.arg == FRAMES_PER_IMG - 1) {
                    snprintf(b, sizeof b, "image sent: chunks=%u short=%u late=%u i2c=%u", n_chunks, n_short, n_late, n_i2c);
                    serial_line(b);
                }
                break;
            }
        }
        if (xSemaphoreTake(semBtn, 0) == pdTRUE) {
            taskENTER_CRITICAL();
            sel_img = (uint8_t)((sel_img + 1) % N_IMAGES);
            testpat = 0;
            if (PINB & _BV(PB2)) load_current_locked(chunk_idx); /* SPI 전송 중이 아닐 때만 즉시 반영 */
            taskEXIT_CRITICAL();
            xSemaphoreGive(semSpi);
            snprintf(b, sizeof b, "button: image %u (used from next image)", sel_img);
            serial_line(b);
        }
    }
}

/* 상태 LED: 선택된 그림 번호만큼 짧게 깜박이고 쉰다. 시험 패턴이면 빠르게 계속 깜박임 */
static void task_led(void *arg)
{
    (void)arg;
    for (;;) {
        if (testpat) {
            PORTD ^= _BV(PD7); /* D7 상태 LED: PORT 레지스터 직접 */
            vTaskDelay(pdMS_TO_TICKS(60));
            continue;
        }
        for (uint8_t i = 0; i <= sel_img; i++) {
            PORTD |= _BV(PD7);
            vTaskDelay(pdMS_TO_TICKS(90));
            PORTD &= ~_BV(PD7);
            vTaskDelay(pdMS_TO_TICKS(180));
        }
        vTaskDelay(pdMS_TO_TICKS(900));
    }
}

/* ------------------------------------------------------------ setup */
void setup()
{
    Serial.begin(115200);
    DDRD |= _BV(PD7); /* PIN_LED = D7 */
    pinMode(PIN_BTN, INPUT_PULLUP);

    qEvt = xQueueCreate(8, sizeof(evt_t));
    semBtn = xSemaphoreCreateBinary();
    semSpi = xSemaphoreCreateBinary();
    mtxSer = xSemaphoreCreateMutex();

    /* SPI 슬레이브: MISO 출력, 나머지 입력. SPIE로 바이트마다 인터럽트 */
    DDRB = (DDRB & ~(_BV(PB2) | _BV(PB3) | _BV(PB5))) | _BV(PB4);
    PORTB |= _BV(PB2); /* SS 풀업: Nucleo가 꺼져 있어도 슬레이브 비선택 */
    SPCR = _BV(SPE) | _BV(SPIE);
    noInterrupts();
    load_current_locked(0);
    interrupts();

    /* SS 상승 감지: PCINT2 (PB2) */
    PCICR |= _BV(PCIE0);
    PCMSK0 = _BV(PCINT2);

    /* TWI 슬레이브 0x42. 내부 풀업 끔 (외부 4.7 kΩ → 5 V) */
    PORTC &= ~(_BV(PC4) | _BV(PC5));
    TWAR = (I2C_ADDR << 1);
    TWCR = TWCR_ACK;

    attachInterrupt(digitalPinToInterrupt(PIN_BTN), on_button, FALLING);

    xTaskCreate(task_spisrc, "SpiSrc", 128, NULL, 3, NULL);
    xTaskCreate(task_cfg, "Cfg", 256, NULL, 2, NULL);
    xTaskCreate(task_led, "Led", 96, NULL, 1, NULL);

    Serial.print(F("LiFi Uno ready: images="));
    Serial.print(N_IMAGES);
    Serial.println(F(" I2C 0x42, SPI slave"));
}

void loop()
{
    /* Arduino_FreeRTOS에서 loop()는 Idle 태스크 안에서 돈다: 비워 둔다 */
}
