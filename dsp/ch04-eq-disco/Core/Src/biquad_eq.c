#include "biquad_eq.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

const eq_band_spec_t k_eq_bands[EQ_NUM_BANDS] = {
    { "125",  125.0f, 0.707f, EQ_BAND_LOW_SHELF  },
    { "250",  250.0f, 1.414f, EQ_BAND_PEAKING    },
    { "500",  500.0f, 1.414f, EQ_BAND_PEAKING    },
    { "1k",  1000.0f, 1.414f, EQ_BAND_PEAKING    },
    { "2k",  2000.0f, 1.414f, EQ_BAND_PEAKING    },
    { "4k",  4000.0f, 1.414f, EQ_BAND_PEAKING    },
    { "8k",  8000.0f, 0.707f, EQ_BAND_HIGH_SHELF },
};

const char *const k_eq_preset_names[EQ_PRESET_COUNT] = {
    "Flat (0 dB)",
    "Bass Boost",
    "Vocal Presence",
    "V-Shape (Loudness)",
    "Telephone (Lo-Fi)"
};

static const float k_eq_presets[EQ_PRESET_COUNT][EQ_NUM_BANDS] = {
    {  0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f,   0.0f }, /* Flat */
    { +9.0f, +5.0f, +1.0f,  0.0f,  0.0f,  0.0f,   0.0f }, /* Bass Boost */
    { -4.0f, -2.0f, +2.0f, +5.0f, +6.0f, +3.0f,  -2.0f }, /* Vocal Presence */
    { +7.0f, +3.0f, -3.0f, -4.0f, -2.0f, +4.0f,  +7.0f }, /* V-Shape */
    {-12.0f, -6.0f, +4.0f, +6.0f, +4.0f, -9.0f, -12.0f }, /* Telephone */
};

/* Robert Bristow-Johnson Audio EQ Cookbook closed-form biquad design.
 * Stores normalized coeffs in CMSIS-DSP DF2T sign convention:
 *   y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] + a1_c*y[n-1] + a2_c*y[n-2]
 * where a1_c = -a1/a0 and a2_c = -a2/a0.
 */
static void compute_band_coeffs(const eq_band_spec_t *spec,
                                float fs,
                                float gain_db,
                                float *dst5)
{
    double A = pow(10.0, (double)gain_db / 40.0);
    double w0 = 2.0 * M_PI * (double)spec->freq_hz / (double)fs;
    double cw = cos(w0);
    double sw = sin(w0);

    double b0, b1, b2, a0, a1, a2;

    if (spec->type == EQ_BAND_PEAKING) {
        double alpha = sw / (2.0 * (double)spec->q_or_s);
        b0 = 1.0 + alpha * A;
        b1 = -2.0 * cw;
        b2 = 1.0 - alpha * A;
        a0 = 1.0 + alpha / A;
        a1 = -2.0 * cw;
        a2 = 1.0 - alpha / A;
    } else if (spec->type == EQ_BAND_LOW_SHELF) {
        double S = (double)spec->q_or_s;
        double alpha = (sw * 0.5) * sqrt((A + 1.0 / A) * (1.0 / S - 1.0) + 2.0);
        double two_sqrtA_alpha = 2.0 * sqrt(A) * alpha;
        b0 =       A * ((A + 1.0) - (A - 1.0) * cw + two_sqrtA_alpha);
        b1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * cw);
        b2 =       A * ((A + 1.0) - (A - 1.0) * cw - two_sqrtA_alpha);
        a0 =            (A + 1.0) + (A - 1.0) * cw + two_sqrtA_alpha;
        a1 =    -2.0 * ((A - 1.0) + (A + 1.0) * cw);
        a2 =            (A + 1.0) + (A - 1.0) * cw - two_sqrtA_alpha;
    } else {
        /* EQ_BAND_HIGH_SHELF */
        double S = (double)spec->q_or_s;
        double alpha = (sw * 0.5) * sqrt((A + 1.0 / A) * (1.0 / S - 1.0) + 2.0);
        double two_sqrtA_alpha = 2.0 * sqrt(A) * alpha;
        b0 =        A * ((A + 1.0) + (A - 1.0) * cw + two_sqrtA_alpha);
        b1 = -2.0 * A * ((A - 1.0) + (A + 1.0) * cw);
        b2 =        A * ((A + 1.0) + (A - 1.0) * cw - two_sqrtA_alpha);
        a0 =             (A + 1.0) - (A - 1.0) * cw + two_sqrtA_alpha;
        a1 =      2.0 * ((A - 1.0) - (A + 1.0) * cw);
        a2 =             (A + 1.0) - (A - 1.0) * cw - two_sqrtA_alpha;
    }

    double inv_a0 = 1.0 / a0;
    dst5[0] = (float)(b0 * inv_a0);
    dst5[1] = (float)(b1 * inv_a0);
    dst5[2] = (float)(b2 * inv_a0);
    dst5[3] = (float)(-a1 * inv_a0);
    dst5[4] = (float)(-a2 * inv_a0);
}

void biquad_eq_init(biquad_eq_t *eq, float sample_rate_hz)
{
    memset(eq, 0, sizeof(*eq));
    eq->fs = sample_rate_hz;
    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        eq->gain_db[b] = 0.0f;
        compute_band_coeffs(&k_eq_bands[b], eq->fs, 0.0f, &eq->coeffs[b * 5U]);
    }
#ifndef HOST_SIM
    arm_biquad_cascade_df2T_init_f32(&eq->inst_l, EQ_NUM_BANDS, eq->coeffs, eq->state_l);
    arm_biquad_cascade_df2T_init_f32(&eq->inst_r, EQ_NUM_BANDS, eq->coeffs, eq->state_r);
#endif
}

void biquad_eq_reset_state(biquad_eq_t *eq)
{
    memset(eq->state_l, 0, sizeof(eq->state_l));
    memset(eq->state_r, 0, sizeof(eq->state_r));
}

void biquad_eq_set_band_db(biquad_eq_t *eq, uint32_t band, float gain_db)
{
    if (band >= EQ_NUM_BANDS) {
        return;
    }
    if (gain_db < EQ_GAIN_MIN_DB) gain_db = EQ_GAIN_MIN_DB;
    if (gain_db > EQ_GAIN_MAX_DB) gain_db = EQ_GAIN_MAX_DB;
    eq->gain_db[band] = gain_db;
    compute_band_coeffs(&k_eq_bands[band], eq->fs, gain_db, &eq->coeffs[band * 5U]);
}

void biquad_eq_apply_preset(biquad_eq_t *eq, eq_preset_t preset)
{
    if (preset >= EQ_PRESET_COUNT) {
        return;
    }
    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        biquad_eq_set_band_db(eq, b, k_eq_presets[preset][b]);
    }
}

void biquad_eq_process_stereo(biquad_eq_t *eq,
                              const float *in_l, const float *in_r,
                              float *out_l, float *out_r,
                              uint32_t block_size)
{
#ifdef HOST_SIM
    memcpy(out_l, in_l, block_size * sizeof(float));
    memcpy(out_r, in_r, block_size * sizeof(float));
    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        const float *c = &eq->coeffs[b * 5U];
        float b0 = c[0], b1 = c[1], b2 = c[2], a1 = c[3], a2 = c[4];
        float s1l = eq->state_l[b * 2U], s2l = eq->state_l[b * 2U + 1U];
        float s1r = eq->state_r[b * 2U], s2r = eq->state_r[b * 2U + 1U];
        for (uint32_t i = 0; i < block_size; i++) {
            float xl = out_l[i], yl = b0 * xl + s1l;
            s1l = b1 * xl + a1 * yl + s2l; s2l = b2 * xl + a2 * yl; out_l[i] = yl;
            float xr = out_r[i], yr = b0 * xr + s1r;
            s1r = b1 * xr + a1 * yr + s2r; s2r = b2 * xr + a2 * yr; out_r[i] = yr;
        }
        eq->state_l[b * 2U] = s1l; eq->state_l[b * 2U + 1U] = s2l;
        eq->state_r[b * 2U] = s1r; eq->state_r[b * 2U + 1U] = s2r;
    }
#else
    arm_biquad_cascade_df2T_f32(&eq->inst_l, in_l, out_l, block_size);
    arm_biquad_cascade_df2T_f32(&eq->inst_r, in_r, out_r, block_size);
#endif
}

float biquad_eq_eval_mag_db(const biquad_eq_t *eq, float freq_hz)
{
    double w = 2.0 * M_PI * (double)freq_hz / (double)eq->fs;
    double c1 = cos(w);
    double s1 = sin(w);
    double c2 = cos(2.0 * w);
    double s2 = sin(2.0 * w);

    double total_mag2 = 1.0;
    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        const float *c = &eq->coeffs[b * 5U];
        double b0 = (double)c[0];
        double b1 = (double)c[1];
        double b2 = (double)c[2];
        double a1 = -(double)c[3]; /* undo CMSIS sign flip */
        double a2 = -(double)c[4];

        double nr = b0 + b1 * c1 + b2 * c2;
        double ni = -(b1 * s1 + b2 * s2);
        double dr = 1.0 + a1 * c1 + a2 * c2;
        double di = -(a1 * s1 + a2 * s2);

        double num2 = nr * nr + ni * ni;
        double den2 = dr * dr + di * di;
        if (den2 > 1e-20) {
            total_mag2 *= (num2 / den2);
        }
    }
    if (total_mag2 < 1e-12) {
        return -120.0f;
    }
    return (float)(10.0 * log10(total_mag2));
}
