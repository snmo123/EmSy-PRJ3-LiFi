#include "lifi_mdec.h"

#define MID_LO 8u
#define MID_HI 24u

void mdec_init(mdec_t *d)
{
    uint8_t *p = (uint8_t *)d;
    for (unsigned i = 0; i < sizeof(*d); i++) {
        p[i] = 0;
    }
    d->ema_k = 5;
    d->fixed_thr = 2048;
    d->min_amp = 20;
}

uint16_t mdec_threshold(const mdec_t *d)
{
    return (uint16_t)(d->thr_q >> 12);
}

uint16_t mdec_amplitude(const mdec_t *d)
{
    return (uint16_t)(d->amp_q >> 12);
}

static int finish(mdec_t *d, uint8_t abort)
{
    for (unsigned i = 0; i < d->nbytes; i++) {
        d->out[i] = d->frame[i];
    }
    d->out_len = d->nbytes;
    d->out_abort = abort;
    d->in_frame = 0;
    d->sr = 0;
    if (abort) {
        d->cnt_abort++;
    } else {
        d->cnt_frames++;
    }
    return 1;
}

static int on_bit(mdec_t *d, uint8_t b)
{
    d->cnt_bits++;
    if (!d->in_frame) {
        d->sr = (uint16_t)((d->sr << 1) | b);
        if (d->sr == 0x55D5u) {
            d->in_frame = 1;
            d->nbytes = 0;
            d->bitcnt = 0;
            d->need = LIFI_MAX_BODY;
            d->cnt_sfd++;
        }
        return 0;
    }
    d->cur = (uint8_t)((d->cur << 1) | b);
    if (++d->bitcnt < 8) {
        return 0;
    }
    d->bitcnt = 0;
    d->frame[d->nbytes++] = d->cur;
    if (d->nbytes == 2) {
        if (d->cur > LIFI_MAX_PAYLOAD) {
            d->cnt_badlen++;
            return finish(d, 1);
        }
        d->need = (uint8_t)(d->cur + LIFI_HDR_LEN + LIFI_CRC_LEN);
    } else if (d->nbytes >= 3 && d->nbytes == d->need) {
        return finish(d, 0);
    }
    return 0;
}

int mdec_push(mdec_t *d, uint16_t x)
{
    if (!d->primed) {
        d->thr_q = (int32_t)x << 12;
        d->amp_q = 0;
        d->primed = 1;
    }
    int32_t thr = d->thr_q >> 12;
    int32_t thr_used = d->fixed_mode ? (int32_t)d->fixed_thr : thr;
    int32_t dev = (int32_t)x - thr;
    int32_t adev = dev < 0 ? -dev : dev;
    int carrier = (d->amp_q >> 12) >= (int32_t)d->min_amp;

    d->thr_q += (((int32_t)x << 12) - d->thr_q) >> d->ema_k;
    d->amp_q += ((adev << 12) - d->amp_q) >> d->ema_k;

    uint8_t sraw = (uint8_t)(((int32_t)x > thr_used) ^ (d->invert & 1u));
    uint8_t sm = (uint8_t)((d->h1 & d->h0) | (d->h1 & sraw) | (d->h0 & sraw));
    d->h1 = d->h0;
    d->h0 = sraw;
    uint8_t edge = (uint8_t)(sm != d->s);
    d->s = sm;

    uint8_t ph = (uint8_t)((d->phase + 1u) & 31u);
    uint8_t gm = d->got_mid;
    int bit_valid = 0;
    int abort_req = 0;

    if (ph == 0) {
        gm = 0;
    }
    if (!carrier) {
        if (d->locked) {
            abort_req = 1;
        }
        d->locked = 0;
    } else if (edge) {
        if (!d->locked) {
            d->locked = 1;
            ph = 16;
            gm = 1;
            d->viol_run = 0;
            bit_valid = 1;
        } else if (ph >= MID_LO && ph <= MID_HI) {
            int err = (int)ph - 16;
            ph = (uint8_t)(ph - (err >> 1));
            gm = 1;
            d->viol_run = 0;
            bit_valid = 1;
        }
    }
    if (d->locked && ph == MID_HI + 1u && !gm) {
        d->cnt_viol++;
        if (d->in_frame) {
            abort_req = 1; /* 엄격한 맨체스터: 비트 하나라도 빠지면 프레임 중단 */
        }
        if (++d->viol_run >= 2) {
            d->locked = 0;
        }
    }
    d->got_mid = gm;
    d->phase = ph;

    if (abort_req && d->in_frame) {
        return finish(d, 1);
    }
    if (bit_valid) {
        return on_bit(d, sm);
    }
    return 0;
}
