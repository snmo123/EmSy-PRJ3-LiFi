/*
 * scan_cnn.h — 16x16 스캔 지도 분류 CNN (PS 추론, float)
 *
 * 구조 (pc/scan_ml/train_cnn.py 의 TinyScanCNN 과 같다)
 *   입력 [1,16,16] = ADC / 1023, 또는 (SCAN_CNN_INPUT_ROI) qqq.py ROI Highlight 표시값 / 1023
 *   Conv 1->8 3x3 pad1 → ReLU → MaxPool2 → [8,8,8]
 *   Conv 8->16 3x3 pad1 → ReLU → MaxPool2 → [16,4,4]
 *   Flatten (c*16 + y*4 + x) → Linear 256 -> classes
 * 가중치: scan_cnn_weights.h (pc/scan_ml/export_weights.py 가 model_fp32.pt 또는 model_int8.onnx 에서 만든다)
 */
#ifndef SCAN_CNN_H
#define SCAN_CNN_H

#include <stdint.h>

#define SCAN_CNN_MAX_CLASSES 8

typedef struct {
    int cls;              /* -1: 학습된 가중치 없음 */
    unsigned conf_pct;    /* softmax 확률 % */
    float logits[SCAN_CNN_MAX_CLASSES];
    unsigned prob_pct[SCAN_CNN_MAX_CLASSES]; /* 클래스별 softmax 확률 % */
    int n_classes;
} scan_result_t;

/* map[y][x] = ADC 0..1023 (0xFFFF 칸은 호출 전에 걸러야 함). 반환: 0 정상, -1 가중치 없음 */
int scan_cnn_run(const uint16_t map[16][16], scan_result_t *r);
const char *scan_cnn_class_name(int cls);
int scan_cnn_trained(void);
int scan_cnn_input_roi(void); /* 1: ROI Highlight 전처리 후 추론 */

/* 0..1 → RGB444 (검정-파랑-초록-노랑, 뷰어와 같은 색) */
uint16_t scan_color444(float t);
/* 지도 → 화면 칸 색 RGB444 [256]. 가중치가 ROI 입력이면 qqq.py "ROI Highlight" 와 같은 색
 * (윤곽 안 = 600..1023 → 주황~빨강, 밖 = 바닥 0..300 → 남색~청록, 경계 halo 로 부드럽게), 아니면 최솟값~최댓값.
 * 0xFFFF(안 잰 칸) = 회색 0x333 */
void scan_display_444(const uint16_t map[16][16], uint16_t out[256]);
/* 클래스 → 화면 상자 색 RGB888 */
uint32_t scan_class_rgb(int cls);

#endif
