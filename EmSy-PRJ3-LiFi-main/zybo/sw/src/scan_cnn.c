/*
 * scan_cnn.c — 16x16 스캔 지도 CNN 추론 (PS, float, 약 9만 곱셈 = A9 에서 1 ms 미만 예상)
 * 수학 라이브러리 없이 동작 (softmax 의 exp 는 아래 근사)
 */
#include "scan_cnn.h"

#include "scan_cnn_weights.h"

#ifndef SCAN_CNN_INPUT_ROI
#define SCAN_CNN_INPUT_ROI 0 /* 0: 입력 = ADC/1023, 1: qqq.py ROI Highlight 표시값/1023 */
#endif

#if SCAN_CNN_CLASSES > SCAN_CNN_MAX_CLASSES
#error "too many classes"
#endif

static float relu(float v) { return v > 0.0f ? v : 0.0f; }

/* exp(x), x <= 0 (softmax 에서 최댓값을 뺀 뒤): 2^(x*log2e) 를 정수부 + 다항식으로 */
static float exp_neg(float x)
{
    if (x < -80.0f) return 0.0f;
    float y = x * 1.44269504f;
    int i = (int)y;
    if ((float)i > y) i--;
    float f = y - (float)i; /* 0..1 */
    float p = 1.0f + f * (0.6931472f + f * (0.2402265f + f * (0.0555041f + f * 0.0096181f)));
    while (i < 0) {
        p *= 0.5f;
        i++;
    }
    return p;
}

int scan_cnn_trained(void) { return SCAN_CNN_TRAINED; }

int scan_cnn_input_roi(void) { return SCAN_CNN_INPUT_ROI; }

#if SCAN_CNN_INPUT_ROI
/* qqq.py render_roi() 와 같은 계산 (학습 입력이 "ROI Highlight · synthetic background" 표시값).
 *   윤곽 밖: 배경 난수(0..300) + (600 - 배경) * halo
 *   윤곽 안: 600 + 423 * clip((v - p5) / (p95 - p5)) * core      (p5/p95 = 안쪽 칸 백분위수, numpy linear)
 * 마스크·core·halo 표는 export_weights.py 가 scan_cnn_weights.h 에 넣는다. 배경은 고정 시드 난수라 결과가 매번 같다. */
static float percentile(const float *v, int n, float q)
{
    float pos = q * (float)(n - 1);
    int lo = (int)pos;
    if (lo >= n - 1) return v[n - 1];
    return v[lo] + (v[lo + 1] - v[lo]) * (pos - (float)lo);
}

static void roi_render(const uint16_t map[16][16], float out[16][16])
{
    static float vals[256];
    int n = 0;
    for (int y = 0; y < 16; y++)
        for (int x = 0; x < 16; x++)
            if (scan_roi_mask[y][x] && map[y][x] <= 1023u) { /* 안 잰 칸은 백분위에서 뺀다 (표시용) */
                float v = (float)map[y][x];
                int i = n++;
                while (i > 0 && vals[i - 1] > v) { /* 삽입 정렬 (안쪽 칸 100개 안팎) */
                    vals[i] = vals[i - 1];
                    i--;
                }
                vals[i] = v;
            }
    float low = 0.0f, high = 0.0f;
    if (n) {
        low = percentile(vals, n, 0.05f);
        high = percentile(vals, n, 0.95f);
        if (!(high > low)) {
            low = vals[0];
            high = vals[n - 1];
        }
    }
    uint32_t rng = 0x2545F491u;
    for (int y = 0; y < 16; y++)
        for (int x = 0; x < 16; x++) {
            if (scan_roi_mask[y][x]) {
                float t = (high > low) ? ((float)map[y][x] - low) / (high - low) : 0.5f;
                if (t < 0.0f) t = 0.0f;
                if (t > 1.0f) t = 1.0f;
                out[y][x] = 600.0f + 423.0f * t * scan_roi_core[y][x];
            } else {
                rng ^= rng << 13;
                rng ^= rng >> 17;
                rng ^= rng << 5;
                float bg = (float)(rng % 301u);
                out[y][x] = bg + (600.0f - bg) * scan_roi_halo[y][x];
            }
        }
}
#endif

const char *scan_cnn_class_name(int cls)
{
    if (cls < 0 || cls >= SCAN_CNN_CLASSES) return "untrained";
    return scan_cnn_names[cls];
}

int scan_cnn_run(const uint16_t map[16][16], scan_result_t *r)
{
    static float in[16][16], c1[8][16][16], p1[8][8][8], c2[16][8][8], p2[16][4][4];
    r->n_classes = SCAN_CNN_CLASSES;
    r->cls = -1;
    r->conf_pct = 0;
    if (!SCAN_CNN_TRAINED) return -1;

#if SCAN_CNN_INPUT_ROI
    roi_render(map, in);
    for (int y = 0; y < 16; y++)
        for (int x = 0; x < 16; x++) in[y][x] /= 1023.0f;
#else
    for (int y = 0; y < 16; y++)
        for (int x = 0; x < 16; x++) in[y][x] = (float)map[y][x] / 1023.0f;
#endif

    for (int o = 0; o < 8; o++)
        for (int y = 0; y < 16; y++)
            for (int x = 0; x < 16; x++) {
                float s = scan_conv1_b[o];
                for (int ky = 0; ky < 3; ky++)
                    for (int kx = 0; kx < 3; kx++) {
                        int yy = y + ky - 1, xx = x + kx - 1;
                        if (yy >= 0 && yy < 16 && xx >= 0 && xx < 16) s += scan_conv1_w[o][0][ky][kx] * in[yy][xx];
                    }
                c1[o][y][x] = relu(s);
            }
    for (int o = 0; o < 8; o++)
        for (int y = 0; y < 8; y++)
            for (int x = 0; x < 8; x++) {
                float m = c1[o][2 * y][2 * x];
                if (c1[o][2 * y][2 * x + 1] > m) m = c1[o][2 * y][2 * x + 1];
                if (c1[o][2 * y + 1][2 * x] > m) m = c1[o][2 * y + 1][2 * x];
                if (c1[o][2 * y + 1][2 * x + 1] > m) m = c1[o][2 * y + 1][2 * x + 1];
                p1[o][y][x] = m;
            }
    for (int o = 0; o < 16; o++)
        for (int y = 0; y < 8; y++)
            for (int x = 0; x < 8; x++) {
                float s = scan_conv2_b[o];
                for (int i = 0; i < 8; i++)
                    for (int ky = 0; ky < 3; ky++)
                        for (int kx = 0; kx < 3; kx++) {
                            int yy = y + ky - 1, xx = x + kx - 1;
                            if (yy >= 0 && yy < 8 && xx >= 0 && xx < 8) s += scan_conv2_w[o][i][ky][kx] * p1[i][yy][xx];
                        }
                c2[o][y][x] = relu(s);
            }
    for (int o = 0; o < 16; o++)
        for (int y = 0; y < 4; y++)
            for (int x = 0; x < 4; x++) {
                float m = c2[o][2 * y][2 * x];
                if (c2[o][2 * y][2 * x + 1] > m) m = c2[o][2 * y][2 * x + 1];
                if (c2[o][2 * y + 1][2 * x] > m) m = c2[o][2 * y + 1][2 * x];
                if (c2[o][2 * y + 1][2 * x + 1] > m) m = c2[o][2 * y + 1][2 * x + 1];
                p2[o][y][x] = m;
            }
    const float *flat = &p2[0][0][0]; /* c*16 + y*4 + x, PyTorch Flatten 과 같은 순서 */
    int best = 0;
    for (int k = 0; k < SCAN_CNN_CLASSES; k++) {
        float s = scan_fc_b[k];
        for (int j = 0; j < 256; j++) s += scan_fc_w[k][j] * flat[j];
        r->logits[k] = s;
        if (s > r->logits[best]) best = k;
    }
    float sum = 0.0f;
    float e[SCAN_CNN_CLASSES];
    for (int k = 0; k < SCAN_CNN_CLASSES; k++) sum += (e[k] = exp_neg(r->logits[k] - r->logits[best]));
    for (int k = 0; k < SCAN_CNN_CLASSES; k++) r->prob_pct[k] = (unsigned)(100.0f * e[k] / sum + 0.5f);
    r->cls = best;
    r->conf_pct = (unsigned)(100.0f / sum + 0.5f);
    return 0;
}

uint16_t scan_color444(float t)
{
    static const float st[4][4] = {{0.0f, 0, 0, 0}, {0.33f, 30, 80, 200}, {0.66f, 40, 180, 90}, {1.0f, 250, 230, 60}};
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    int k = 0;
    while (k < 2 && t > st[k + 1][0]) k++;
    float f = (t - st[k][0]) / (st[k + 1][0] - st[k][0]);
    unsigned c[3];
    for (int i = 0; i < 3; i++) c[i] = (unsigned)(st[k][i + 1] + (st[k + 1][i + 1] - st[k][i + 1]) * f);
    return (uint16_t)(((c[0] >> 4) << 8) | ((c[1] >> 4) << 4) | (c[2] >> 4));
}

/* qqq.py ROI_PALETTE: 0 #121d46, 300 #258d9c, 450 #eda04c, 600 #ee3f32, 859 #cb151c, 1023 #850619 */
static uint16_t roi_color444(float v)
{
    static const float st[6][4] = {{0.0f, 0x12, 0x1d, 0x46},   {300.0f, 0x25, 0x8d, 0x9c}, {450.0f, 0xed, 0xa0, 0x4c},
                                   {600.0f, 0xee, 0x3f, 0x32}, {859.0f, 0xcb, 0x15, 0x1c}, {1023.0f, 0x85, 0x06, 0x19}};
    if (v < 0.0f) v = 0.0f;
    if (v > 1023.0f) v = 1023.0f;
    int k = 0;
    while (k < 4 && v > st[k + 1][0]) k++;
    float f = (v - st[k][0]) / (st[k + 1][0] - st[k][0]);
    unsigned c[3];
    for (int i = 0; i < 3; i++) c[i] = (unsigned)(st[k][i + 1] + (st[k + 1][i + 1] - st[k][i + 1]) * f);
    return (uint16_t)(((c[0] >> 4) << 8) | ((c[1] >> 4) << 4) | (c[2] >> 4));
}

void scan_display_444(const uint16_t map[16][16], uint16_t out[256])
{
#if SCAN_CNN_INPUT_ROI
    static float disp[16][16];
    roi_render(map, disp);
    for (int i = 0; i < 256; i++) out[i] = (map[i / 16][i % 16] > 1023u) ? 0x333u : roi_color444(disp[i / 16][i % 16]);
#else
    uint16_t lo = 0xFFFF, hi = 0;
    for (int i = 0; i < 256; i++) {
        uint16_t v = map[i / 16][i % 16];
        if (v <= 1023u) {
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
    }
    float span = (hi > lo) ? (float)(hi - lo) : 1.0f;
    for (int i = 0; i < 256; i++) {
        uint16_t v = map[i / 16][i % 16];
        out[i] = (v > 1023u) ? 0x333u : scan_color444((float)(v - lo) / span);
    }
#endif
}

uint32_t scan_class_rgb(int cls)
{
    static const uint32_t pal[8] = {0x3070C0, 0xD04040, 0x40B040, 0xE0A020, 0x9040C0, 0x20B0B0, 0xC0C0C0, 0x806040};
    return (cls < 0) ? 0x202020u : pal[cls & 7];
}
