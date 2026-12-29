#include "samp_engine.h"

#include <math.h>
#include <string.h>

#ifdef HOST_SIM
#include "host_rfft.h"
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

const char *const k_samp_mode_names[SAMP_MODE_COUNT] = {
    "9A: Physical Aliasing (fs=8kHz)",
    "9B: (-1)^m Spectral Inversion",
    "9B: Quantization Truncation",
    "9B: Quantization + TPDF Dither",
    "9B: 1st-Order Noise Shaping"
};

const char *const k_samp_mode_short[SAMP_MODE_COUNT] = {
    "ALIAS", "INVERT", "QUANT", "DITHER", "NSHAPE"
};

/* Analytical aliasing fold into [0, fs/2] */
float samp_fold_freq(float f_in, float fs)
{
    if (f_in < 0.0f) f_in = -f_in;
    float rem = fmodf(f_in, fs);
    return (rem <= fs * 0.5f) ? rem : (fs - rem);
}

static void init_butterworth_lpf(samp_biquad_t *q, float fc, float fs)
{
    memset(q, 0, sizeof(*q));
    double k = tan(M_PI * (double)fc / (double)fs);
    double k2 = k * k;
    double norm = 1.0 / (1.0 + sqrt(2.0) * k + k2);
    q->b0 = (float)(k2 * norm);
    q->b1 = (float)(2.0 * k2 * norm);
    q->b2 = (float)(k2 * norm);
    q->a1 = (float)(2.0 * (k2 - 1.0) * norm);
    q->a2 = (float)((1.0 - sqrt(2.0) * k + k2) * norm);
}

static inline float biquad_step(samp_biquad_t *q, float x)
{
    float y = q->b0 * x + q->s1;
    q->s1 = q->b1 * x - q->a1 * y + q->s2;
    q->s2 = q->b2 * x - q->a2 * y;
    return y;
}

/* Uniform float in [0, 1) from xorshift32 */
static inline float rand_u01(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return (float)(x >> 8) * (1.0f / 16777216.0f);
}

static inline float quantize_mid_tread(float x, float step, float inv_step)
{
    if (x > 1.0f)  x = 1.0f;
    if (x < -1.0f) x = -1.0f;
    float q = floorf(x * inv_step + 0.5f) * step;
    if (q > 1.0f)  q = 1.0f;
    if (q < -1.0f) q = -1.0f;
    return q;
}

static void run_hann_fft(samp_engine_t *eng, const float *in, uint32_t N, float fs)
{
    const float *win = (N == SAMP_ALIAS_FFT_N) ? eng->win512 : eng->win1024;
    for (uint32_t i = 0; i < N; i++) {
        eng->fft_in[i] = in[i] * win[i];
    }

#ifdef HOST_SIM
    host_rfft_packed(eng->fft_in, eng->fft_out, N, 0U);
#else
    if (N == SAMP_ALIAS_FFT_N) {
        arm_rfft_fast_f32(&eng->rfft512, eng->fft_in, eng->fft_out, 0);
    } else {
        arm_rfft_fast_f32(&eng->rfft1024, eng->fft_in, eng->fft_out, 0);
    }
#endif

    /* Hann coherent gain = N / 4 for single-sided sine amplitude */
    const float inv_g = 4.0f / (float)N;
    const float inv_g2 = inv_g * inv_g;
    const uint32_t half = N / 2U;

    float p0 = eng->fft_out[0] * eng->fft_out[0] * (inv_g2 * 0.25f);
    eng->mag_db[0] = (p0 > 1e-10f) ? (10.0f * log10f(p0)) : SAMP_MIN_DB;
    if (eng->mag_db[0] < SAMP_MIN_DB) eng->mag_db[0] = SAMP_MIN_DB;

    float pn = eng->fft_out[1] * eng->fft_out[1] * (inv_g2 * 0.25f);
    eng->mag_db[half] = (pn > 1e-10f) ? (10.0f * log10f(pn)) : SAMP_MIN_DB;
    if (eng->mag_db[half] < SAMP_MIN_DB) eng->mag_db[half] = SAMP_MIN_DB;

    for (uint32_t k = 1U; k < half; k++) {
        float re = eng->fft_out[2U * k];
        float im = eng->fft_out[2U * k + 1U];
        float p = (re * re + im * im) * inv_g2;
        float db = (p > 1e-10f) ? (10.0f * log10f(p)) : SAMP_MIN_DB;
        if (db < SAMP_MIN_DB) db = SAMP_MIN_DB;
        eng->mag_db[k] = db;
    }

    eng->active_fft_n = N;
    eng->active_fs = fs;
}

/* ---------- Public API ---------- */

void samp_engine_init(samp_engine_t *eng)
{
    memset(eng, 0, sizeof(*eng));
    eng->mode = SAMP_MODE_ALIAS;
    eng->bits = 4U;
    eng->auto_sweep = 0U;
    eng->dac_freq_hz = 6000.0f; /* 6 kHz @ 8 kHz -> folds cleanly to 2 kHz! */
    eng->alias_theory_hz = samp_fold_freq(eng->dac_freq_hz, SAMP_ADC_FS);
    eng->rng_state = 0x12345678UL;
    eng->inv_sign = 1;
    eng->active_fft_n = SAMP_ALIAS_FFT_N;
    eng->active_fs = SAMP_ADC_FS;

    init_butterworth_lpf(&eng->inv_lpf_in, 3500.0f, SAMP_AUDIO_FS);
    init_butterworth_lpf(&eng->inv_lpf_out, 3500.0f, SAMP_AUDIO_FS);

    for (uint32_t i = 0; i < SAMP_ALIAS_FFT_N; i++) {
        eng->win512[i] = (float)(0.5 * (1.0 - cos(2.0 * M_PI * (double)i / (double)SAMP_ALIAS_FFT_N)));
    }
    for (uint32_t i = 0; i < SAMP_AUDIO_FFT_N; i++) {
        eng->win1024[i] = (float)(0.5 * (1.0 - cos(2.0 * M_PI * (double)i / (double)SAMP_AUDIO_FFT_N)));
    }
    for (uint32_t k = 0; k < SAMP_MAX_BINS; k++) {
        eng->mag_db[k] = SAMP_MIN_DB;
    }

#ifndef HOST_SIM
    arm_rfft_fast_init_f32(&eng->rfft512, SAMP_ALIAS_FFT_N);
    arm_rfft_fast_init_f32(&eng->rfft1024, SAMP_AUDIO_FFT_N);
#endif
}

void samp_engine_set_mode(samp_engine_t *eng, samp_mode_t mode)
{
    if (mode >= SAMP_MODE_COUNT) mode = SAMP_MODE_ALIAS;
    eng->mode = mode;
    eng->ns_err = 0.0f;
    eng->audio_ema_valid = 0U;
}

void samp_engine_set_bits(samp_engine_t *eng, uint8_t bits)
{
    if (bits < 4U) bits = 4U;
    if (bits > 6U) bits = 6U;
    eng->bits = bits;
    eng->ns_err = 0.0f;
    eng->audio_ema_valid = 0U;
}

void samp_engine_cycle_bits(samp_engine_t *eng)
{
    uint8_t next = (eng->bits >= 6U) ? 4U : (uint8_t)(eng->bits + 1U);
    samp_engine_set_bits(eng, next);
}

void samp_engine_set_dac_freq(samp_engine_t *eng, float freq_hz)
{
    if (freq_hz < 500.0f)   freq_hz = 500.0f;
    if (freq_hz > 11500.0f) freq_hz = 11500.0f;
    eng->dac_freq_hz = freq_hz;
    eng->alias_theory_hz = samp_fold_freq(freq_hz, SAMP_ADC_FS);
}

void samp_engine_step_sweep(samp_engine_t *eng, float dt_sec)
{
    if (!eng->auto_sweep || eng->mode != SAMP_MODE_ALIAS) return;
    float f = eng->dac_freq_hz + 1000.0f * dt_sec; /* 1 kHz / sec smooth sweep */
    if (f > 11500.0f) f = 500.0f;
    samp_engine_set_dac_freq(eng, f);
}

void samp_engine_process_audio(samp_engine_t *eng,
                               const float *in_blk,
                               float *out_blk)
{
    const float levels = (float)((1U << eng->bits) - 1U);
    const float step = 2.0f / levels;
    const float inv_step = 1.0f / step;
    const uint32_t mask = SAMP_AUDIO_FFT_N - 1U;

    if (eng->mode == SAMP_MODE_ALIAS) {
        /* Gentle audible preview of the folded alias frequency on headphones */
        float f_aud = (eng->alias_meas_hz > 40.0f) ? eng->alias_meas_hz : eng->alias_theory_hz;
        float inc = f_aud / SAMP_AUDIO_FS;
        for (uint32_t i = 0; i < SAMP_AUDIO_BLOCK; i++) {
            float s = 0.12f * sinf(2.0f * (float)M_PI * eng->alias_aud_phase);
            eng->alias_aud_phase += inc;
            if (eng->alias_aud_phase >= 1.0f) eng->alias_aud_phase -= 1.0f;
            out_blk[i] = s;
        }
        return;
    }

    for (uint32_t i = 0; i < SAMP_AUDIO_BLOCK; i++) {
        float x = in_blk[i];
        float y = x;

        if (eng->mode == SAMP_MODE_INVERT) {
            /* 8 kHz (-1)^m spectral inversion ("alien speech"): LPF -> 6x decim -> (-1)^m -> LPF */
            float xf = biquad_step(&eng->inv_lpf_in, x);
            if (eng->inv_decim_cnt == 0U) {
                eng->inv_held = (float)eng->inv_sign * xf;
                eng->inv_sign = (int8_t)(-eng->inv_sign);
            }
            eng->inv_decim_cnt++;
            if (eng->inv_decim_cnt >= 6U) eng->inv_decim_cnt = 0U;
            y = biquad_step(&eng->inv_lpf_out, eng->inv_held * 1.15f);
        } else if (eng->mode == SAMP_MODE_QUANT) {
            y = quantize_mid_tread(x, step, inv_step);
        } else if (eng->mode == SAMP_MODE_DITHER) {
            /* TPDF dither in (-step, +step) */
            float d = (rand_u01(&eng->rng_state) - rand_u01(&eng->rng_state)) * step;
            y = quantize_mid_tread(x + d, step, inv_step);
        } else if (eng->mode == SAMP_MODE_NSHAPE) {
            /* 1st-order error-feedback noise shaping: H_n(z) = 1 - z^-1.
             * With +/-1 step TPDF dither + +/-0.5 step rounding, normal
             * quantization error v - y spans [-1.5*step, +1.5*step]. */
            float v = x + eng->ns_err;
            float d = (rand_u01(&eng->rng_state) - rand_u01(&eng->rng_state)) * step;
            y = quantize_mid_tread(v + d, step, inv_step);
            const float max_err = 1.5f * step;
            float e = v - y;
            if (e > max_err)  e = max_err;
            if (e < -max_err) e = -max_err;
            eng->ns_err = e;
        }

        out_blk[i] = y;
        eng->audio_ring[eng->audio_wr] = y;
        eng->audio_wr = (eng->audio_wr + 1U) & mask;
    }
}

void samp_engine_analyze_alias(samp_engine_t *eng, const float *adc_512)
{
    if (adc_512 != NULL) {
        /* Remove DC offset and check if PA4->PA6 jumper is physically connected */
        float mean = 0.0f;
        for (uint32_t i = 0; i < SAMP_ALIAS_FFT_N; i++) mean += adc_512[i];
        mean /= (float)SAMP_ALIAS_FFT_N;

        float pwr = 0.0f;
        for (uint32_t i = 0; i < SAMP_ALIAS_FFT_N; i++) {
            float v = adc_512[i] - mean;
            eng->alias_buf[i] = v;
            pwr += v * v;
        }
        float rms = sqrtf(pwr / (float)SAMP_ALIAS_FFT_N);
        eng->hw_jumper_ok = (rms > 0.04f) ? 1U : 0U;
    } else {
        eng->hw_jumper_ok = 0U;
    }

    if (!eng->hw_jumper_ok) {
        /* Simulate exact continuous-time sampling of sin(2*pi*f_in*t) at fs = 8000 Hz + tiny 12-bit noise */
        double dphi = (double)eng->dac_freq_hz / (double)SAMP_ADC_FS;
        double ph = (double)eng->alias_sim_phase;
        for (uint32_t i = 0; i < SAMP_ALIAS_FFT_N; i++) {
            float n = (rand_u01(&eng->rng_state) - 0.5f) * 0.0008f;
            eng->alias_buf[i] = 0.72f * (float)sin(2.0 * M_PI * ph) + n;
            ph += dphi;
            if (ph >= 1.0) ph -= floor(ph);
        }
        eng->alias_sim_phase = (float)ph;
    }

    run_hann_fft(eng, eng->alias_buf, SAMP_ALIAS_FFT_N, SAMP_ADC_FS);

    /* Find dominant aliased peak (parabolic interpolation in dB) */
    const uint32_t half = SAMP_ALIAS_FFT_N / 2U;
    uint32_t best_k = 2U;
    float best_db = SAMP_MIN_DB;
    for (uint32_t k = 2U; k < half - 1U; k++) {
        if (eng->mag_db[k] > best_db) {
            best_db = eng->mag_db[k];
            best_k = k;
        }
    }
    float alpha = eng->mag_db[best_k - 1U];
    float beta  = eng->mag_db[best_k];
    float gamma = eng->mag_db[best_k + 1U];
    float denom = alpha - 2.0f * beta + gamma;
    float delta = 0.0f;
    if (fabsf(denom) > 1e-6f) {
        delta = 0.5f * (alpha - gamma) / denom;
        if (delta > 0.5f) delta = 0.5f;
        if (delta < -0.5f) delta = -0.5f;
    }
    eng->alias_meas_hz = ((float)best_k + delta) * (SAMP_ADC_FS / (float)SAMP_ALIAS_FFT_N);
    eng->alias_peak_db = best_db;
}

void samp_engine_analyze_audio(samp_engine_t *eng)
{
    static float ordered[SAMP_AUDIO_FFT_N];
    const uint32_t mask = SAMP_AUDIO_FFT_N - 1U;
    uint32_t start = eng->audio_wr;
    for (uint32_t i = 0; i < SAMP_AUDIO_FFT_N; i++) {
        ordered[i] = eng->audio_ring[(start + i) & mask];
    }
    run_hann_fft(eng, ordered, SAMP_AUDIO_FFT_N, SAMP_AUDIO_FS);

    /* Light Welch/EMA power averaging stabilizes random TPDF/shaped noise floor */
    const uint32_t nbins = SAMP_AUDIO_FFT_N / 2U + 1U;
    const float alpha = 0.18f;
    for (uint32_t k = 0; k < nbins; k++) {
        float pwr = powf(10.0f, eng->mag_db[k] * 0.1f);
        if (!eng->audio_ema_valid) {
            eng->audio_pwr_ema[k] = pwr;
        } else {
            eng->audio_pwr_ema[k] = (1.0f - alpha) * eng->audio_pwr_ema[k] + alpha * pwr;
        }
        float db = 10.0f * log10f(eng->audio_pwr_ema[k] + 1e-12f);
        if (db < SAMP_MIN_DB) db = SAMP_MIN_DB;
        if (db > 0.0f) db = 0.0f;
        eng->mag_db[k] = db;
    }
    eng->audio_ema_valid = 1U;
}
