#include "fft_analyzer.h"

#ifdef HOST_SIM
#include "host_rfft.h"
#else
#include "main.h"
#endif

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

const uint32_t k_fft_sizes[FFT_SIZE_COUNT] = { 512U, 1024U, 2048U, 4096U };

const char *const k_fft_win_names[FFT_WIN_COUNT] = {
    "RECT", "HANN", "HAMM"
};

const char *const k_fft_peak_mode_names[FFT_PEAK_MODE_COUNT] = {
    "DECAY", "HOLD", "OFF"
};

static const char *const k_note_names[12] = {
    "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
};

static inline uint32_t dwt_cycles(void)
{
#ifdef HOST_SIM
    return 0U;
#else
    return DWT->CYCCNT;
#endif
}

static void build_window(fft_analyzer_t *an)
{
    const uint32_t N = an->fft_size;
    double sum = 0.0;
    const double two_pi_over_n = 2.0 * M_PI / (double)N;

    for (uint32_t n = 0; n < N; n++) {
        double w = 1.0;
        if (an->win_type == FFT_WIN_HANN) {
            w = 0.5 * (1.0 - cos(two_pi_over_n * (double)n));
        } else if (an->win_type == FFT_WIN_HAMMING) {
            w = 0.54 - 0.46 * cos(two_pi_over_n * (double)n);
        }
        an->win[n] = (float)w;
        sum += w;
    }
    an->coherent_gain = (float)(sum * 0.5); /* Single-sided sine amplitude scale */
}

void fft_analyzer_clear_peak_hold(fft_analyzer_t *an)
{
    for (uint32_t i = 0; i < FFT_MAX_BINS; i++) {
        an->peak_db[i] = FFT_MIN_DB;
    }
}

void fft_analyzer_configure(fft_analyzer_t *an, fft_size_idx_t size_idx, fft_win_t win)
{
    if (size_idx >= FFT_SIZE_COUNT) size_idx = FFT_SIZE_1024;
    if (win >= FFT_WIN_COUNT) win = FFT_WIN_HANN;

    an->size_idx = size_idx;
    an->fft_size = k_fft_sizes[size_idx];
    an->win_type = win;

#ifndef HOST_SIM
    arm_rfft_fast_init_f32(&an->rfft, (uint16_t)an->fft_size);
#endif
    build_window(an);
    fft_analyzer_clear_peak_hold(an);
}

void fft_analyzer_init(fft_analyzer_t *an, float sample_rate_hz)
{
    memset(an, 0, sizeof(*an));
    an->fs = sample_rate_hz;
    an->peak_mode = FFT_PEAK_DECAY;
    for (uint32_t i = 0; i < FFT_MAX_BINS; i++) {
        an->mag_db[i] = FFT_MIN_DB;
        an->peak_db[i] = FFT_MIN_DB;
    }
    strcpy(an->res.note_name, "--");
    fft_analyzer_configure(an, FFT_SIZE_1024, FFT_WIN_HANN);
}

void fft_analyzer_push_block(fft_analyzer_t *an, const float *samples, uint32_t len)
{
    uint32_t wr = an->ring_wr;
    for (uint32_t i = 0; i < len; i++) {
        an->ring[wr] = samples[i];
        wr = (wr + 1U) & (FFT_MAX_SIZE - 1U);
    }
    an->ring_wr = wr;
}

static void freq_to_note(float f_hz, char out_name[8], int32_t *out_cents)
{
    if (f_hz < 20.0f || f_hz > 20000.0f) {
        strcpy(out_name, "--");
        *out_cents = 0;
        return;
    }
    float midi_f = 69.0f + 12.0f * log2f(f_hz / 440.0f);
    int32_t midi = (int32_t)lroundf(midi_f);
    int32_t cents = (int32_t)lroundf((midi_f - (float)midi) * 100.0f);
    if (cents > 50) cents = 50;
    if (cents < -50) cents = -50;

    int32_t note_idx = ((midi % 12) + 12) % 12;
    int32_t octave = (midi / 12) - 1;
    if (octave < -1) octave = -1;
    if (octave > 10) octave = 10;
    snprintf(out_name, 8, "%s%d", k_note_names[note_idx], (int)octave);
    *out_cents = cents;
}

void fft_analyzer_compute(fft_analyzer_t *an)
{
    const uint32_t N = an->fft_size;
    const uint32_t n_bins = N / 2U;
    const float inv_gain = 1.0f / an->coherent_gain;
    const float inv_gain2 = inv_gain * inv_gain;

    /* Copy latest N samples from circular ring buffer */
    uint32_t start = (an->ring_wr - N) & (FFT_MAX_SIZE - 1U);
    if (start + N <= FFT_MAX_SIZE) {
        memcpy(an->fft_in, &an->ring[start], N * sizeof(float));
    } else {
        uint32_t first = FFT_MAX_SIZE - start;
        memcpy(an->fft_in, &an->ring[start], first * sizeof(float));
        memcpy(&an->fft_in[first], &an->ring[0], (N - first) * sizeof(float));
    }

    /* Timed core: window multiplication + real FFT */
    uint32_t t0 = dwt_cycles();
#ifdef HOST_SIM
    for (uint32_t i = 0; i < N; i++) {
        an->fft_in[i] *= an->win[i];
    }
    host_rfft_packed(an->fft_in, an->fft_out, N, 0U);
#else
    arm_mult_f32(an->fft_in, an->win, an->fft_in, N);
    arm_rfft_fast_f32(&an->rfft, an->fft_in, an->fft_out, 0);
#endif
    an->res.fft_cycles = dwt_cycles() - t0;

    /* Compute single-sided magnitude spectrum in dBFS:
     * CMSIS-DSP packed format: out[0] = DC, out[1] = Nyquist,
     * out[2*k], out[2*k+1] = Re(X[k]), Im(X[k]) for k = 1 .. N/2-1. */
    float p0 = an->fft_out[0] * an->fft_out[0] * (inv_gain2 * 0.25f);
    an->mag_db[0] = (p0 > 1e-10f) ? (10.0f * log10f(p0)) : FFT_MIN_DB;

    float pn = an->fft_out[1] * an->fft_out[1] * (inv_gain2 * 0.25f);
    an->mag_db[n_bins] = (pn > 1e-10f) ? (10.0f * log10f(pn)) : FFT_MIN_DB;

    uint32_t k_min = (uint32_t)ceilf(50.0f * (float)N / an->fs);
    uint32_t k_max = (uint32_t)floorf(12000.0f * (float)N / an->fs);
    if (k_min < 2U) k_min = 2U;
    if (k_max >= n_bins - 1U) k_max = n_bins - 2U;

    uint32_t best_k = k_min;
    float best_db = FFT_MIN_DB;

    for (uint32_t k = 1U; k < n_bins; k++) {
        float re = an->fft_out[2U * k];
        float im = an->fft_out[2U * k + 1U];
        float p = (re * re + im * im) * inv_gain2;
        float db = (p > 1e-10f) ? (10.0f * log10f(p)) : FFT_MIN_DB;
        if (db < FFT_MIN_DB) db = FFT_MIN_DB;
        an->mag_db[k] = db;

        if (k >= k_min && k <= k_max && db > best_db) {
            best_db = db;
            best_k = k;
        }
    }

    /* Update peak hold envelope (called at ~18 Hz UI refresh -> ~1.0 dB/frame = ~18 dB/s) */
    if (an->peak_mode == FFT_PEAK_DECAY) {
        const float decay_db = 1.0f;
        for (uint32_t k = 0; k <= n_bins; k++) {
            float decayed = an->peak_db[k] - decay_db;
            if (decayed < FFT_MIN_DB) decayed = FFT_MIN_DB;
            an->peak_db[k] = (an->mag_db[k] > decayed) ? an->mag_db[k] : decayed;
        }
    } else if (an->peak_mode == FFT_PEAK_HOLD) {
        for (uint32_t k = 0; k <= n_bins; k++) {
            if (an->mag_db[k] > an->peak_db[k]) {
                an->peak_db[k] = an->mag_db[k];
            }
        }
    }

    /* Chapter 7.2 parabolic peak interpolation in log-magnitude (dB) */
    an->res.peak_bin = best_k;
    an->res.peak_db = best_db;
    if (best_db > -55.0f && best_k > 1U && best_k < n_bins - 1U) {
        float alpha = an->mag_db[best_k - 1U];
        float beta  = an->mag_db[best_k];
        float gamma = an->mag_db[best_k + 1U];
        float denom = (alpha - 2.0f * beta + gamma);
        float delta = 0.0f;
        if (fabsf(denom) > 1e-6f) {
            delta = 0.5f * (alpha - gamma) / denom;
            if (delta > 0.5f) delta = 0.5f;
            if (delta < -0.5f) delta = -0.5f;
        }
        float f0 = ((float)best_k + delta) * (an->fs / (float)N);
        an->res.peak_freq_hz = f0;
        an->res.has_tone = 1U;
        freq_to_note(f0, an->res.note_name, &an->res.cents);

        /* Estimate THD from harmonics 2..5 when fundamental is strong (> -45 dBFS) */
        if (best_db > -45.0f && (2.0f * f0) < (an->fs * 0.48f)) {
            float fund_p = powf(10.0f, best_db * 0.1f);
            float harm_p = 0.0f;
            for (uint32_t h = 2U; h <= 5U; h++) {
                float fh = f0 * (float)h;
                if (fh >= an->fs * 0.48f) break;
                uint32_t kh = (uint32_t)lroundf(fh * (float)N / an->fs);
                if (kh < 2U || kh >= n_bins - 1U) break;
                /* Take local max within +-1 bin */
                float hdb = an->mag_db[kh];
                if (an->mag_db[kh - 1U] > hdb) hdb = an->mag_db[kh - 1U];
                if (an->mag_db[kh + 1U] > hdb) hdb = an->mag_db[kh + 1U];
                harm_p += powf(10.0f, hdb * 0.1f);
            }
            an->res.thd_pct = (fund_p > 1e-12f) ? (100.0f * sqrtf(harm_p / fund_p)) : 0.0f;
            an->res.has_thd = 1U;
        } else {
            an->res.thd_pct = 0.0f;
            an->res.has_thd = 0U;
        }
    } else {
        an->res.peak_freq_hz = 0.0f;
        an->res.has_tone = 0U;
        an->res.has_thd = 0U;
        an->res.thd_pct = 0.0f;
        strcpy(an->res.note_name, "--");
        an->res.cents = 0;
    }
}

#ifndef HOST_SIM
uint32_t fft_analyzer_bench_rfft(fft_analyzer_t *an, uint32_t fft_size)
{
    arm_rfft_fast_instance_f32 inst;
    float *bench_in = an->fft_in;
    float *bench_out = an->fft_out;

    if (fft_size > FFT_MAX_SIZE) fft_size = FFT_MAX_SIZE;
    for (uint32_t i = 0; i < fft_size; i++) {
        bench_in[i] = sinf(0.13f * (float)i);
    }
    arm_rfft_fast_init_f32(&inst, (uint16_t)fft_size);
    /* Warm up cache */
    arm_rfft_fast_f32(&inst, bench_in, bench_out, 0);

    for (uint32_t i = 0; i < fft_size; i++) {
        bench_in[i] = sinf(0.13f * (float)i);
    }
    __disable_irq();
    uint32_t t0 = dwt_cycles();
    arm_rfft_fast_f32(&inst, bench_in, bench_out, 0);
    uint32_t cyc = dwt_cycles() - t0;
    __enable_irq();
    return cyc;
}
#endif
