/*
 * lifi_mdec.h — 소프트웨어 맨체스터 복호기 (Zybo PS 비교용 + 호스트 테스트)
 *
 * PL 복호기(zybo/rtl/lifi_rx_core.v)와 같은 알고리즘이다.
 *   1) 적응 임계값: thr += (x - thr) / 2^k  (EMA, 12.12 고정소수점)
 *   2) 슬라이서 + 3샘플 다수결 글리치 필터
 *   3) 클럭 복원: 비트당 32샘플 위상 카운터. 위상 8..24 안의 전환 = 비트 중앙 전환
 *      → 비트값 = 새 레벨, 위상 오차의 절반만큼 보정. 위상 25까지 중앙 전환이 없으면 위반,
 *      연속 2회 위반이면 동기 해제
 *   4) 0x55 0xD5 (프리앰블 끝 + SFD) 검출 후 SEQ, LEN, PAYLOAD, CRC 수집
 */
#ifndef LIFI_MDEC_H
#define LIFI_MDEC_H

#include <stdint.h>

#include "lifi_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* 설정 */
    uint8_t ema_k;      /* 임계값 EMA 시상수 2^k 샘플 (기본 5) */
    uint8_t fixed_mode; /* 1 = 고정 임계값 */
    uint16_t fixed_thr;
    uint8_t invert;
    uint16_t min_amp; /* 반송파 판정 최소 진폭 (스켈치) */

    /* 상태 */
    int32_t thr_q; /* 12.12 */
    int32_t amp_q;
    uint8_t primed;
    uint8_t h1, h0; /* 직전 슬라이서 값 2개 */
    uint8_t s;      /* 필터된 레벨 */
    uint8_t phase;
    uint8_t got_mid;
    uint8_t locked;
    uint8_t viol_run;
    uint16_t sr;
    uint8_t in_frame;
    uint8_t bitcnt;
    uint8_t cur;
    uint8_t nbytes;
    uint8_t need;
    uint8_t frame[LIFI_MAX_BODY];

    /* 결과: mdec_push()가 1을 반환하면 유효 */
    uint8_t out[LIFI_MAX_BODY];
    uint8_t out_len;
    uint8_t out_abort;

    /* 통계 */
    uint32_t cnt_bits, cnt_viol, cnt_sfd, cnt_abort, cnt_badlen, cnt_frames;
} mdec_t;

void mdec_init(mdec_t *d);
uint16_t mdec_threshold(const mdec_t *d);
uint16_t mdec_amplitude(const mdec_t *d);

/* 미세 샘플 1개(12비트) 처리. 1 = 프레임 하나 완료(out/out_len/out_abort) */
int mdec_push(mdec_t *d, uint16_t x);

#ifdef __cplusplus
}
#endif

#endif
