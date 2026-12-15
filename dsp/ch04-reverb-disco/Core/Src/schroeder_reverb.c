#include "schroeder_reverb.h"

#include <math.h>
#include <string.h>

/* Mutually-prime delays from Chapter 4 (ch04-iir.tex §4.6, fs = 22050 Hz);
 * right channel adds +23 samples (~1.04 ms) for stereo decorrelation. */
static const uint16_t k_comb_delays_l[REVERB_NUM_COMBS] = { 655U, 818U, 906U, 964U };
static const uint16_t k_comb_delays_r[REVERB_NUM_COMBS] = { 678U, 841U, 929U, 987U };
static const uint16_t k_ap_delays_l[REVERB_NUM_ALLPASS] = { 110U, 37U };
static const uint16_t k_ap_delays_r[REVERB_NUM_ALLPASS] = { 133U, 60U };

static const char *const k_mode_names[REVERB_MODE_COUNT] = {
    "Dry Bypass",
    "1 Comb Filter (metallic echo)",
    "4 Parallel Combs",
    "Schroeder Classic (4C + 2AP)",
    "Damped Schroeder (4 LPF-C + 2AP)"
};

#define REVERB_ALLPASS_GAIN 0.7f

static inline float flush_denormal(float v)
{
    if (fabsf(v) < 1e-20f) {
        return 0.0f;
    }
    return v;
}

static inline float comb_step(reverb_comb_t *c, float x, float damp)
{
    float y_del = c->buf[c->idx];
    float fb;

    if (damp > 0.0f) {
        c->lp = flush_denormal((1.0f - damp) * y_del + damp * c->lp);
        fb = c->lp;
    } else {
        fb = y_del;
    }

    float y_new = flush_denormal(x + c->gain * fb);
    c->buf[c->idx] = y_new;
    if (++c->idx >= c->len) {
        c->idx = 0U;
    }
    return y_del;
}

static inline float allpass_step(reverb_allpass_t *ap, float x)
{
    float w_del = ap->buf[ap->idx];
    float w_now = flush_denormal(x + ap->gain * w_del);
    float y = -ap->gain * w_now + w_del;

    ap->buf[ap->idx] = w_now;
    if (++ap->idx >= ap->len) {
        ap->idx = 0U;
    }
    return y;
}

static float process_channel(reverb_channel_t *ch, float x, reverb_mode_t mode, float damp)
{
    if (mode == REVERB_ONE_COMB) {
        return comb_step(&ch->combs[3], x, 0.0f) * 0.7f;
    }

    float d = (mode == REVERB_DAMPED) ? damp : 0.0f;
    float sum = 0.0f;
    for (uint32_t i = 0U; i < REVERB_NUM_COMBS; i++) {
        sum += comb_step(&ch->combs[i], x, d);
    }
    sum *= 0.25f;

    if (mode == REVERB_FOUR_COMBS) {
        return sum;
    }

    /* REVERB_SCHROEDER or REVERB_DAMPED: cascade 2 series allpass diffusers */
    float y = allpass_step(&ch->allpass[0], sum);
    y = allpass_step(&ch->allpass[1], y);
    return y;
}

static void update_gains(schroeder_reverb_t *rv)
{
    float rt60 = rv->rt60_sec;
    if (rt60 < 0.05f) rt60 = 0.05f;
    if (rt60 > 20.0f) rt60 = 20.0f;

    for (uint32_t i = 0U; i < REVERB_NUM_COMBS; i++) {
        float gl = powf(10.0f, -3.0f * (float)rv->ch_l.combs[i].len / (REVERB_FS * rt60));
        float gr = powf(10.0f, -3.0f * (float)rv->ch_r.combs[i].len / (REVERB_FS * rt60));
        if (gl > 0.995f) gl = 0.995f;
        if (gr > 0.995f) gr = 0.995f;
        rv->ch_l.combs[i].gain = gl;
        rv->ch_r.combs[i].gain = gr;
    }
}

static void clear_channel(reverb_channel_t *ch)
{
    for (uint32_t i = 0U; i < REVERB_NUM_COMBS; i++) {
        memset(ch->combs[i].buf, 0, sizeof(ch->combs[i].buf));
        ch->combs[i].idx = 0U;
        ch->combs[i].lp = 0.0f;
    }
    for (uint32_t i = 0U; i < REVERB_NUM_ALLPASS; i++) {
        memset(ch->allpass[i].buf, 0, sizeof(ch->allpass[i].buf));
        ch->allpass[i].idx = 0U;
    }
}

void reverb_init(schroeder_reverb_t *rv)
{
    memset(rv, 0, sizeof(*rv));

    for (uint32_t i = 0U; i < REVERB_NUM_COMBS; i++) {
        rv->ch_l.combs[i].len = k_comb_delays_l[i];
        rv->ch_r.combs[i].len = k_comb_delays_r[i];
    }
    for (uint32_t i = 0U; i < REVERB_NUM_ALLPASS; i++) {
        rv->ch_l.allpass[i].len = k_ap_delays_l[i];
        rv->ch_l.allpass[i].gain = REVERB_ALLPASS_GAIN;
        rv->ch_r.allpass[i].len = k_ap_delays_r[i];
        rv->ch_r.allpass[i].gain = REVERB_ALLPASS_GAIN;
    }

    rv->mode = REVERB_SCHROEDER;
    rv->rt60_sec = 1.5f;
    rv->wet = 0.45f;
    rv->damp = 0.45f;
    rv->stereo_en = 1U;
    update_gains(rv);
}

void reverb_clear(schroeder_reverb_t *rv)
{
    clear_channel(&rv->ch_l);
    clear_channel(&rv->ch_r);
}

void reverb_set_mode(schroeder_reverb_t *rv, reverb_mode_t mode)
{
    if ((uint32_t)mode >= REVERB_MODE_COUNT) {
        mode = REVERB_SCHROEDER;
    }
    rv->mode = mode;
}

void reverb_set_rt60(schroeder_reverb_t *rv, float rt60_sec)
{
    if (rt60_sec < 0.05f) rt60_sec = 0.05f;
    if (rt60_sec > 20.0f) rt60_sec = 20.0f;
    rv->rt60_sec = rt60_sec;
    update_gains(rv);
}

void reverb_set_wet(schroeder_reverb_t *rv, float wet)
{
    if (wet < 0.0f) wet = 0.0f;
    if (wet > 1.0f) wet = 1.0f;
    rv->wet = wet;
}

void reverb_set_damp(schroeder_reverb_t *rv, float damp)
{
    if (damp < 0.0f) damp = 0.0f;
    if (damp > 0.90f) damp = 0.90f;
    rv->damp = damp;
}

void reverb_set_stereo(schroeder_reverb_t *rv, uint8_t enable)
{
    rv->stereo_en = enable ? 1U : 0U;
}

void reverb_process_block(schroeder_reverb_t *rv, const float *in_mono,
                          float *out_l, float *out_r, uint32_t len)
{
    reverb_mode_t mode = rv->mode;
    if (mode == REVERB_DRY) {
        for (uint32_t i = 0U; i < len; i++) {
            float x = in_mono[i];
            out_l[i] = x;
            out_r[i] = x;
        }
        return;
    }

    float wet = rv->wet;
    float dry = 1.0f - wet;
    float damp = rv->damp;
    uint8_t stereo = rv->stereo_en;

    for (uint32_t i = 0U; i < len; i++) {
        float x = in_mono[i];
        float wl = process_channel(&rv->ch_l, x, mode, damp);
        float yl = dry * x + wet * wl;
        out_l[i] = yl;

        if (stereo) {
            float wr = process_channel(&rv->ch_r, x, mode, damp);
            out_r[i] = dry * x + wet * wr;
        } else {
            out_r[i] = yl;
        }
    }
}

const char *reverb_mode_name(reverb_mode_t mode)
{
    if ((uint32_t)mode >= REVERB_MODE_COUNT) {
        return k_mode_names[0];
    }
    return k_mode_names[mode];
}
