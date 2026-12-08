/*
 * lifi_proto.h — PRJ3 LiFi 광통신 공통 프로토콜 (Nucleo / Zybo PS / 호스트 테스트 공용)
 *
 * 빛 프레임 (Nucleo -> Zybo, 맨체스터, MSB first)
 *   0x55 0x55 | 0xD5 | SEQ | LEN | PAYLOAD(0..32) | CRC16(H) | CRC16(L)
 *   CRC16 = CRC-16/CCITT-FALSE(poly 0x1021, init 0xFFFF), 범위 SEQ..PAYLOAD
 *   SEQ = (tag << 4) | idx : tag = 그림 번호(전송할 때마다 +1, 4비트), idx = 그림 안 조각(0..15)
 *
 * 링크 프레임 (UART 115200 8N1, 양방향)
 *   0xAA 0x55 | TYPE | ARG | CRC8(TYPE,ARG; poly 0x07, init 0x00)
 *
 * 맨체스터: bit 1 = 꺼짐→켜짐(칩 0,1), bit 0 = 켜짐→꺼짐(칩 1,0)
 */
#ifndef LIFI_PROTO_H
#define LIFI_PROTO_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LIFI_PREAMBLE_BYTE 0x55u
#define LIFI_PREAMBLE_LEN 2u
#define LIFI_SFD 0xD5u
#define LIFI_MAX_PAYLOAD 32u
#define LIFI_HDR_LEN 2u /* SEQ, LEN */
#define LIFI_CRC_LEN 2u
/* 수신기가 SFD 뒤에서 저장하는 최대 길이: SEQ+LEN+32+CRC2 = 36 B */
#define LIFI_MAX_BODY (LIFI_HDR_LEN + LIFI_MAX_PAYLOAD + LIFI_CRC_LEN)
/* 빛으로 나가는 최대 길이: 프리앰블 2 + SFD 1 + 36 = 39 B */
#define LIFI_MAX_FRAME (LIFI_PREAMBLE_LEN + 1u + LIFI_MAX_BODY)

/* 그림: 64x64 흑백 1bpp = 512 B = 32 B 조각 16개. 1행 = 8 B, 조각 1개 = 4행 */
#define LIFI_IMG_W 64u
#define LIFI_IMG_H 64u
#define LIFI_IMG_BYTES 512u
#define LIFI_ROW_BYTES 8u
#define LIFI_FRAMES_PER_IMG 16u
#define LIFI_SEQ(tag, idx) ((uint8_t)((((tag) & 0x0Fu) << 4) | ((idx) & 0x0Fu)))
#define LIFI_SEQ_TAG(s) ((uint8_t)(((s) >> 4) & 0x0Fu))
#define LIFI_SEQ_IDX(s) ((uint8_t)((s) & 0x0Fu))

/* 전송 속도 코드 (가변저항 또는 PC 명령으로 선택) */
#define LIFI_RATE_COUNT 6u
#define LIFI_RATE_DEFAULT 2u /* 2 kbps */
uint16_t lifi_rate_bps(uint8_t code);

/* 수신 측 미세 샘플: 비트당 32개 (칩당 16개) */
#define LIFI_SAMPLES_PER_BIT 32u

/* 링크(UART) 프레임 */
#define LINK_SOF0 0xAAu
#define LINK_SOF1 0x55u
#define LINK_FRAME_LEN 5u

enum link_type {
    LINK_ACK = 0x01,      /* Z->N  ARG = SEQ (CRC 정상)                  */
    LINK_NAK = 0x02,      /* Z->N  ARG = SEQ (CRC 오류/중단, 추정 SEQ)    */
    LINK_HELLO = 0x10,    /* N->Z  ARG = 속도 코드, 링크 수립 요청       */
    LINK_READY = 0x11,    /* Z->N  ARG = 속도 코드, 수신기 준비 완료     */
    LINK_SET_W = 0x20,    /* Z->N  ARG = 윈도우 크기 1..8               */
    LINK_SET_ARQ = 0x21,  /* Z->N  ARG = 0 끔 / 1 켬                     */
    LINK_SET_RATE = 0x22, /* Z->N  ARG = 속도 코드, 0xFF = 가변저항 사용 */
    LINK_SET_TEST = 0x23, /* Z->N  레이저 시험: 0 데이터, 255 계속 켬, 254 계속 끔, 1..253 깜빡임 Hz */
    LINK_SCAN_CMD = 0x24, /* Z->N  Uno 스캐너 제어: 0 정지, 1 스캔 1회, 2 연속 (Nucleo가 I2C 05 a 로 전달) */
    LINK_SERVO_A = 0x25,  /* Z->N  Uno D5 서보 각도 0..180 (다음 LINK_SERVO_B 와 함께 적용) */
    LINK_SERVO_B = 0x26,  /* Z->N  Uno D6 서보 각도 0..180 → Nucleo가 SPI로 (A, B) 전달 */
    LINK_PING = 0x27,     /* Z->N  연결 점검 ARG = id → Nucleo가 PONG + SPI 점검 결과로 답함 */
    LINK_RANGE_A0 = 0x28, /* Z->N  스캔 범위 D5 시작 각도 0..180 */
    LINK_RANGE_A1 = 0x29, /* Z->N  스캔 범위 D5 끝 각도 */
    LINK_RANGE_B0 = 0x2A, /* Z->N  스캔 범위 D6 시작 각도 */
    LINK_RANGE_B1 = 0x2B, /* Z->N  스캔 범위 D6 끝 각도 → 받으면 Nucleo가 SPI로 네 값을 Uno에 전달 */
    LINK_IMG_DONE = 0x30, /* N->Z  ARG = tag, 그림 1장 송신 완료(정보용) */
    LINK_IMG_KIND = 0x31, /* N->Z  ARG = (kind<<4)|tag, 그림 첫 조각 전에 보냄: 0 그림 64x64 1bpp, 1 스캔 지도 */
    LINK_PONG = 0x32,     /* N->Z  ARG = PING id (UART 양방향 정상) */
    LINK_SPI_TEST = 0x33, /* N->Z  Uno SPI 점검: bit0-4 정상 조각 수 0..16, bit5 스캐너(0x5B), bit6 I2C 응답, bit7 Uno 응답 있음 */
};

/* 페이로드 종류 (LINK_IMG_KIND) */
#define LIFI_KIND_BITMAP 0u /* 64x64 흑백 1bpp (512 B) */
#define LIFI_KIND_SCAN 1u   /* Uno 스캐너 16x16 uint16 LE (512 B), 조각 idx = 스캔 행, 0xFFFF = 아직 안 잰 칸 */
#define LIFI_SCAN_N 16u
#define LIFI_SCAN_NONE 0xFFFFu

#define LIFI_WINDOW_MAX 8u
#define LIFI_WINDOW_DEFAULT 4u

uint16_t lifi_crc16(const uint8_t *p, size_t n);
uint8_t lifi_crc8(const uint8_t *p, size_t n);

/* 빛 프레임 전체(프리앰블 포함)를 out[LIFI_MAX_FRAME]에 만든다. 반환: 바이트 수 */
size_t lifi_build_frame(uint8_t *out, uint8_t seq, const uint8_t *payload, uint8_t len);

/* 수신 본문(SEQ..CRC) 검사. 1 = CRC 정상. seq/len은 n>=2이면 채운다 */
int lifi_check_body(const uint8_t *body, size_t n, uint8_t *seq, uint8_t *len);

void link_build(uint8_t out[LINK_FRAME_LEN], uint8_t type, uint8_t arg);

typedef struct {
    uint8_t state;
    uint8_t type;
    uint8_t arg;
} link_parser_t;

/* 1 = 정상 프레임 완성(type/arg 채움), -1 = CRC 오류, 0 = 진행 중 */
int link_parse_byte(link_parser_t *ps, uint8_t b, uint8_t *type, uint8_t *arg);

/* 맨체스터 칩 생성기: 바이트 배열을 칩(0/1) 열로 바꾼다. out 크기 >= 16*n. 반환: 칩 수 */
size_t lifi_manchester_chips(const uint8_t *bytes, size_t n, uint8_t *out);

#ifdef __cplusplus
}
#endif

#endif
