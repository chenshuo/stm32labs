#include "dtmf_decoder.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* 4 low-group row frequencies (0..3) + 3 high-group col frequencies (4..6) */
const uint16_t dtmf_tone_freqs_hz[DTMF_NUM_TONES] = {
    697U, 770U, 852U, 941U, 1209U, 1336U, 1477U
};

static const char k_dtmf_keys[DTMF_NUM_LOW][DTMF_NUM_HIGH] = {
    { '1', '2', '3' },
    { '4', '5', '6' },
    { '7', '8', '9' },
    { '*', '0', '#' }
};

/* Required consecutive matching hops to accept (~25-38 ms) and silent hops to release */
#define DTMF_HIT_CONFIRM    2U
#define DTMF_MISS_RELEASE   2U

/* Validation thresholds */
#define DTMF_SELECTIVITY_RATIO  6.31f   /* >= 8 dB margin over runner-up in same group */
#define DTMF_TWIST_RATIO        10.0f   /* |dB(row) - dB(col)| <= 10 dB */
#define DTMF_ENERGY_DOM_RATIO   0.45f   /* in-band pair >= 45% of total frame energy */
#define DTMF_HARM2_MAX_RATIO    0.25f   /* 2nd harmonic <= -6 dB below fundamental */

static float clamp_db(float db)
{
    if (db < DTMF_MIN_DB) return DTMF_MIN_DB;
    if (db > DTMF_MAX_DB) return DTMF_MAX_DB;
    return db;
}

static float power_to_db(float p)
{
    return clamp_db(10.0f * log10f(p + 1e-10f));
}

static float goertzel_power(const float *x, uint32_t n, float coeff)
{
    float s1 = 0.0f;
    float s2 = 0.0f;
    for (uint32_t i = 0; i < n; i++) {
        float s0 = x[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    float mag2 = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    if (mag2 < 0.0f) {
        mag2 = 0.0f;
    }
    /* Normalize to squared sinusoidal peak amplitude (A^2 when x = A sin(wn)) */
    return mag2 * (4.0f / (float)(n * n));
}

static void find_top2(const float *vals, uint32_t start, uint32_t count,
                      uint32_t *idx1, uint32_t *idx2)
{
    uint32_t best1 = start;
    uint32_t best2 = start;
    float max1 = -1.0f;
    float max2 = -1.0f;

    for (uint32_t k = start; k < start + count; k++) {
        float v = vals[k];
        if (v > max1) {
            max2 = max1;
            best2 = best1;
            max1 = v;
            best1 = k;
        } else if (v > max2) {
            max2 = v;
            best2 = k;
        }
    }

    *idx1 = best1;
    *idx2 = best2;
}

static void append_history(dtmf_decoder_t *dec, char digit)
{
    if (dec->history_len >= DTMF_HISTORY_MAX) {
        memmove(&dec->history[0], &dec->history[1], DTMF_HISTORY_MAX - 1U);
        dec->history_len = (uint8_t)(DTMF_HISTORY_MAX - 1U);
    }
    dec->history[dec->history_len++] = digit;
    dec->history[dec->history_len] = '\0';
    dec->history_seq++;
    dec->total_digits++;
    dec->new_digit = digit;
}

static void analyze_frame(dtmf_decoder_t *dec)
{
    const float *x = dec->frame;

    /* 1. Compute total frame energy scaled to match goertzel_power() units */
    float e_sum = 0.0f;
    for (uint32_t n = 0; n < DTMF_N; n++) {
        e_sum += x[n] * x[n];
    }
    float e_norm = (2.0f / (float)DTMF_N) * e_sum;

    /* 2. Run 7 fundamental + 7 second-harmonic Goertzel resonators */
    float p_fund[DTMF_NUM_TONES];
    float p_harm[DTMF_NUM_TONES];
    for (uint32_t k = 0; k < DTMF_NUM_TONES; k++) {
        p_fund[k] = goertzel_power(x, DTMF_N, dec->coeff_fund[k]);
        p_harm[k] = goertzel_power(x, DTMF_N, dec->coeff_harm[k]);
        dec->tone_db[k] = power_to_db(p_fund[k]);
        dec->harm_db[k] = power_to_db(p_harm[k]);
    }

    /* 3. Find strongest and runner-up in low group (0..3) and high group (4..6) */
    uint32_t r1 = 0, r2 = 0, c1 = 4, c2 = 4;
    find_top2(p_fund, 0U, DTMF_NUM_LOW, &r1, &r2);
    find_top2(p_fund, DTMF_NUM_LOW, DTMF_NUM_HIGH, &c1, &c2);

    /* 4. ITU-T Q.24 inspired DTMF criteria (A..D) + 2nd-harmonic guard (E) */
    uint8_t pass_level = (dec->tone_db[r1] >= DTMF_THRESH_DB) &&
                         (dec->tone_db[c1] >= DTMF_THRESH_DB);
    uint8_t pass_sel   = (p_fund[r1] >= p_fund[r2] * DTMF_SELECTIVITY_RATIO) &&
                         (p_fund[c1] >= p_fund[c2] * DTMF_SELECTIVITY_RATIO);
    uint8_t pass_twist = (p_fund[r1] <= p_fund[c1] * DTMF_TWIST_RATIO) &&
                         (p_fund[c1] <= p_fund[r1] * DTMF_TWIST_RATIO);
    uint8_t pass_dom   = ((p_fund[r1] + p_fund[c1]) >= DTMF_ENERGY_DOM_RATIO * e_norm);

    uint8_t pass_abcd = pass_level && pass_sel && pass_twist && pass_dom;
    uint8_t pass_harm = (p_harm[r1] <= p_fund[r1] * DTMF_HARM2_MAX_RATIO) &&
                        (p_harm[c1] <= p_fund[c1] * DTMF_HARM2_MAX_RATIO);

    if (pass_abcd && !pass_harm) {
        dec->harm_rejected = 1U;
        if (dec->harm_check_en) {
            dec->harm_reject_cnt++;
        }
    } else {
        dec->harm_rejected = 0U;
    }

    char cand = '\0';
    if (pass_abcd && (!dec->harm_check_en || pass_harm)) {
        cand = k_dtmf_keys[r1][c1 - DTMF_NUM_LOW];
    }

    /* 5. Debounce & inter-digit pause state machine */
    if (cand != '\0') {
        dec->miss_cnt = 0U;
        if (cand == dec->cur_cand) {
            if (dec->hit_cnt < 255U) {
                dec->hit_cnt++;
            }
        } else {
            dec->cur_cand = cand;
            dec->hit_cnt = 1U;
        }

        if (dec->hit_cnt >= DTMF_HIT_CONFIRM) {
            dec->active_row = (int8_t)r1;
            dec->active_col = (int8_t)(c1 - DTMF_NUM_LOW);
            dec->active_digit = cand;

            if (cand != dec->latched_digit) {
                dec->latched_digit = cand;
                append_history(dec, cand);
            }
        }
    } else {
        dec->cur_cand = '\0';
        dec->hit_cnt = 0U;
        if (dec->miss_cnt < 255U) {
            dec->miss_cnt++;
        }

        if (dec->miss_cnt >= DTMF_MISS_RELEASE) {
            dec->latched_digit = '\0';
            dec->active_row = -1;
            dec->active_col = -1;
            dec->active_digit = '\0';
        }
    }
}

void dtmf_decoder_init(dtmf_decoder_t *dec)
{
    memset(dec, 0, sizeof(*dec));
    dec->harm_check_en = 1U;
    dec->active_row = -1;
    dec->active_col = -1;

    for (uint32_t k = 0; k < DTMF_NUM_TONES; k++) {
        float f = (float)dtmf_tone_freqs_hz[k];
        dec->coeff_fund[k] = 2.0f * cosf((float)(2.0 * M_PI) * f / DTMF_FS);
        dec->coeff_harm[k] = 2.0f * cosf((float)(2.0 * M_PI) * (2.0f * f) / DTMF_FS);
        dec->tone_db[k] = DTMF_MIN_DB;
        dec->harm_db[k] = DTMF_MIN_DB;
    }
}

void dtmf_decoder_clear_history(dtmf_decoder_t *dec)
{
    memset(dec->history, 0, sizeof(dec->history));
    dec->history_len = 0U;
    dec->history_seq++;
    dec->total_digits = 0U;
    dec->new_digit = '\0';
}

void dtmf_decoder_set_harm_check(dtmf_decoder_t *dec, uint8_t enable)
{
    dec->harm_check_en = enable ? 1U : 0U;
}

void dtmf_decoder_process(dtmf_decoder_t *dec, const float *samples, uint32_t count)
{
    for (uint32_t i = 0; i < count; i++) {
        dec->frame[dec->fill++] = samples[i];
        if (dec->fill >= DTMF_N) {
            analyze_frame(dec);
            memmove(&dec->frame[0], &dec->frame[DTMF_HOP],
                    (DTMF_N - DTMF_HOP) * sizeof(float));
            dec->fill = (uint16_t)(DTMF_N - DTMF_HOP);
        }
    }
}

char dtmf_decoder_pop_new_digit(dtmf_decoder_t *dec)
{
    char d = dec->new_digit;
    dec->new_digit = '\0';
    return d;
}
