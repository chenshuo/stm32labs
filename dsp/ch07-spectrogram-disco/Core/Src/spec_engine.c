#include "spec_engine.h"

#include <math.h>
#include <string.h>

#ifndef HOST_SIM
#include "main.h"
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define NOISE_LEARN_TARGET_FRAMES   20U     /* ~232 ms @ 22.05 kHz, hop=256 */
#define SPEC_SUB_ALPHA              1.8f    /* Over-subtraction factor */
#define SPEC_SUB_FLOOR              0.08f   /* Spectral floor beta (reduces musical noise) */

const uint32_t k_spec_fft_sizes[SPEC_N_COUNT] = { 256U, 512U, 1024U, 2048U };

/* ---------- Portable Radix-2 Real FFT for HOST_SIM (matches CMSIS-DSP packed layout) ---------- */
#ifdef HOST_SIM

static void host_cfft(float *re, float *im, uint32_t n, int inverse)
{
    for (uint32_t i = 1, j = 0; i < n; i++) {
        uint32_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    const double sign = inverse ? +1.0 : -1.0;
    for (uint32_t len = 2; len <= n; len <<= 1) {
        double ang = sign * 2.0 * M_PI / (double)len;
        float wlr = (float)cos(ang);
        float wli = (float)sin(ang);
        for (uint32_t i = 0; i < n; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (uint32_t j = 0; j < len / 2U; j++) {
                float ur = re[i + j];
                float ui = im[i + j];
                float vr = re[i + j + len / 2U] * wr - im[i + j + len / 2U] * wi;
                float vi = re[i + j + len / 2U] * wi + im[i + j + len / 2U] * wr;
                re[i + j] = ur + vr;
                im[i + j] = ui + vi;
                re[i + j + len / 2U] = ur - vr;
                im[i + j + len / 2U] = ui - vi;
                float nwr = wr * wlr - wi * wli;
                wi = wr * wli + wi * wlr;
                wr = nwr;
            }
        }
    }
    if (inverse) {
        float inv_n = 1.0f / (float)n;
        for (uint32_t i = 0; i < n; i++) {
            re[i] *= inv_n;
            im[i] *= inv_n;
        }
    }
}

/* Pack forward/inverse real FFT in CMSIS-DSP arm_rfft_fast_f32 layout */
static void host_rfft_packed(const float *in, float *out, uint32_t n, int inverse)
{
    static float re[SPEC_MAX_FFT];
    static float im[SPEC_MAX_FFT];

    if (!inverse) {
        for (uint32_t i = 0; i < n; i++) {
            re[i] = in[i];
            im[i] = 0.0f;
        }
        host_cfft(re, im, n, 0);
        out[0] = re[0];
        out[1] = re[n / 2U];
        for (uint32_t k = 1U; k < n / 2U; k++) {
            out[2U * k]      = re[k];
            out[2U * k + 1U] = im[k];
        }
    } else {
        re[0] = in[0]; im[0] = 0.0f;
        re[n / 2U] = in[1]; im[n / 2U] = 0.0f;
        for (uint32_t k = 1U; k < n / 2U; k++) {
            re[k] = in[2U * k];
            im[k] = in[2U * k + 1U];
            re[n - k] =  re[k];
            im[n - k] = -im[k];
        }
        host_cfft(re, im, n, 1);
        for (uint32_t i = 0; i < n; i++) {
            out[i] = re[i];
        }
    }
}

static inline uint32_t read_cycles(void) { return 0U; }

#else /* STM32 Cortex-M7 */

static inline uint32_t read_cycles(void) { return DWT->CYCCNT; }

#endif

static void build_wf_window(spec_engine_t *eng)
{
    const uint32_t N = eng->fft_size;
    double sum = 0.0;
    const double two_pi_n = 2.0 * M_PI / (double)N;
    for (uint32_t n = 0; n < N; n++) {
        double w = 0.5 * (1.0 - cos(two_pi_n * (double)n));
        eng->win[n] = (float)w;
        sum += w;
    }
    eng->coherent_gain = (float)(sum * 0.5);
}

void spec_engine_set_size(spec_engine_t *eng, spec_size_idx_t size_idx)
{
    if (size_idx >= SPEC_N_COUNT) size_idx = SPEC_N_512;
    eng->size_idx = size_idx;
    eng->fft_size = k_spec_fft_sizes[size_idx];
#ifndef HOST_SIM
    arm_rfft_fast_init_f32(&eng->rfft_wf, (uint16_t)eng->fft_size);
#endif
    build_wf_window(eng);
}

void spec_engine_start_noise_learn(spec_engine_t *eng)
{
    memset(eng->noise_acc, 0, sizeof(eng->noise_acc));
    eng->noise_learn_frames = 0;
    eng->noise_learning = 1U;
}

void spec_engine_set_denoise(spec_engine_t *eng, uint8_t enable)
{
    eng->denoise_en = enable ? 1U : 0U;
    memset(eng->dn_ola_tail, 0, sizeof(eng->dn_ola_tail));
}

void spec_engine_init(spec_engine_t *eng, float sample_rate_hz)
{
    memset(eng, 0, sizeof(*eng));
    eng->fs = sample_rate_hz;
    for (uint32_t i = 0; i < SPEC_MAX_BINS; i++) {
        eng->mag_db[i] = SPEC_MIN_DB;
    }
    /* Periodic sqrt-Hann window for exact 50%-overlap WOLA perfect reconstruction */
    for (uint32_t n = 0; n < SPEC_DENOISE_FFT; n++) {
        double hann = 0.5 * (1.0 - cos(2.0 * M_PI * (double)n / (double)SPEC_DENOISE_FFT));
        eng->dn_win[n] = (float)sqrt(hann);
    }
#ifndef HOST_SIM
    arm_rfft_fast_init_f32(&eng->rfft_dn, SPEC_DENOISE_FFT);
#endif
    spec_engine_set_size(eng, SPEC_N_512);
}

/* ---------- 7B: 512-pt WOLA Spectral Subtraction Denoiser ---------- */

static void process_denoiser_hop(spec_engine_t *eng,
                                 const float *in_hop,
                                 float *out_hop)
{
    /* Assemble 512-sample frame = [prev 256 | current 256] and apply sqrt-Hann */
    for (uint32_t i = 0; i < SPEC_HOP_SIZE; i++) {
        eng->dn_fft_in[i] = eng->dn_prev_in[i] * eng->dn_win[i];
        eng->dn_fft_in[SPEC_HOP_SIZE + i] = in_hop[i] * eng->dn_win[SPEC_HOP_SIZE + i];
    }
    memcpy(eng->dn_prev_in, in_hop, SPEC_HOP_SIZE * sizeof(float));

    if (!eng->denoise_en && !eng->noise_learning) {
        memcpy(out_hop, in_hop, SPEC_HOP_SIZE * sizeof(float));
        return;
    }

    /* Forward 512-pt real FFT */
#ifdef HOST_SIM
    host_rfft_packed(eng->dn_fft_in, eng->dn_fft_out, SPEC_DENOISE_FFT, 0);
#else
    arm_rfft_fast_f32(&eng->rfft_dn, eng->dn_fft_in, eng->dn_fft_out, 0);
#endif

    /* Noise profile capture (average magnitude over NOISE_LEARN_TARGET_FRAMES) */
    if (eng->noise_learning) {
        eng->noise_acc[0] += fabsf(eng->dn_fft_out[0]);
        eng->noise_acc[SPEC_DENOISE_FFT / 2U] += fabsf(eng->dn_fft_out[1]);
        for (uint32_t k = 1U; k < SPEC_DENOISE_FFT / 2U; k++) {
            float re = eng->dn_fft_out[2U * k];
            float im = eng->dn_fft_out[2U * k + 1U];
            eng->noise_acc[k] += sqrtf(re * re + im * im);
        }
        eng->noise_learn_frames++;
        if (eng->noise_learn_frames >= NOISE_LEARN_TARGET_FRAMES) {
            float inv = 1.0f / (float)NOISE_LEARN_TARGET_FRAMES;
            for (uint32_t k = 0; k < SPEC_DENOISE_BINS; k++) {
                eng->noise_mag[k] = eng->noise_acc[k] * inv;
            }
            eng->noise_learning = 0U;
            eng->noise_ready = 1U;
        }
    }

    if (!eng->denoise_en) {
        memcpy(out_hop, in_hop, SPEC_HOP_SIZE * sizeof(float));
        return;
    }

    /* Apply spectral subtraction (preserve phase, enforce spectral floor) */
    if (eng->noise_ready) {
        /* DC & Nyquist */
        float m0 = fabsf(eng->dn_fft_out[0]);
        if (m0 > 1e-9f) {
            float g = 1.0f - (SPEC_SUB_ALPHA * eng->noise_mag[0]) / m0;
            if (g < SPEC_SUB_FLOOR) g = SPEC_SUB_FLOOR;
            eng->dn_fft_out[0] *= g;
        }
        float mn = fabsf(eng->dn_fft_out[1]);
        if (mn > 1e-9f) {
            float g = 1.0f - (SPEC_SUB_ALPHA * eng->noise_mag[SPEC_DENOISE_FFT / 2U]) / mn;
            if (g < SPEC_SUB_FLOOR) g = SPEC_SUB_FLOOR;
            eng->dn_fft_out[1] *= g;
        }
        for (uint32_t k = 1U; k < SPEC_DENOISE_FFT / 2U; k++) {
            float re = eng->dn_fft_out[2U * k];
            float im = eng->dn_fft_out[2U * k + 1U];
            float mag = sqrtf(re * re + im * im);
            if (mag > 1e-9f) {
                float g = 1.0f - (SPEC_SUB_ALPHA * eng->noise_mag[k]) / mag;
                if (g < SPEC_SUB_FLOOR) g = SPEC_SUB_FLOOR;
                eng->dn_fft_out[2U * k]      = re * g;
                eng->dn_fft_out[2U * k + 1U] = im * g;
            }
        }
    }

    /* Inverse 512-pt real FFT + synthesis sqrt-Hann + overlap-add */
#ifdef HOST_SIM
    host_rfft_packed(eng->dn_fft_out, eng->dn_fft_in, SPEC_DENOISE_FFT, 1);
#else
    arm_rfft_fast_f32(&eng->rfft_dn, eng->dn_fft_out, eng->dn_fft_in, 1);
#endif
    for (uint32_t i = 0; i < SPEC_HOP_SIZE; i++) {
        out_hop[i] = eng->dn_fft_in[i] * eng->dn_win[i] + eng->dn_ola_tail[i];
        eng->dn_ola_tail[i] = eng->dn_fft_in[SPEC_HOP_SIZE + i] * eng->dn_win[SPEC_HOP_SIZE + i];
    }
}

void spec_engine_process_hop(spec_engine_t *eng,
                             const float *in_hop,
                             float *out_hop)
{
    /* 1. Run 7B denoiser (or pass-through) */
    process_denoiser_hop(eng, in_hop, out_hop);

    /* 2. Push active signal (denoised when ON, raw when OFF) into waterfall ring buffer */
    const float *vis = eng->denoise_en ? out_hop : in_hop;
    uint32_t wr = eng->ring_wr;
    for (uint32_t i = 0; i < SPEC_HOP_SIZE; i++) {
        eng->ring[wr] = vis[i];
        wr = (wr + 1U) & (SPEC_MAX_FFT - 1U);
    }
    eng->ring_wr = wr;

    /* 3. Extract latest N samples, apply Hann window, compute forward real FFT */
    const uint32_t N = eng->fft_size;
    const uint32_t n_bins = N / 2U;
    uint32_t start = (wr - N) & (SPEC_MAX_FFT - 1U);
    if (start + N <= SPEC_MAX_FFT) {
        memcpy(eng->fft_in, &eng->ring[start], N * sizeof(float));
    } else {
        uint32_t first = SPEC_MAX_FFT - start;
        memcpy(eng->fft_in, &eng->ring[start], first * sizeof(float));
        memcpy(&eng->fft_in[first], &eng->ring[0], (N - first) * sizeof(float));
    }

    uint32_t t0 = read_cycles();
#ifdef HOST_SIM
    for (uint32_t i = 0; i < N; i++) {
        eng->fft_in[i] *= eng->win[i];
    }
    host_rfft_packed(eng->fft_in, eng->fft_out, N, 0);
#else
    arm_mult_f32(eng->fft_in, eng->win, eng->fft_in, N);
    arm_rfft_fast_f32(&eng->rfft_wf, eng->fft_in, eng->fft_out, 0);
#endif
    eng->last_stft_cycles = read_cycles() - t0;

    /* 4. Convert packed spectrum to dBFS */
    const float inv_g = 1.0f / eng->coherent_gain;
    const float inv_g2 = inv_g * inv_g;

    float p0 = eng->fft_out[0] * eng->fft_out[0] * (inv_g2 * 0.25f);
    eng->mag_db[0] = (p0 > 1e-10f) ? (10.0f * log10f(p0)) : SPEC_MIN_DB;

    float pn = eng->fft_out[1] * eng->fft_out[1] * (inv_g2 * 0.25f);
    eng->mag_db[n_bins] = (pn > 1e-10f) ? (10.0f * log10f(pn)) : SPEC_MIN_DB;

    for (uint32_t k = 1U; k < n_bins; k++) {
        float re = eng->fft_out[2U * k];
        float im = eng->fft_out[2U * k + 1U];
        float p = (re * re + im * im) * inv_g2;
        float db = (p > 1e-10f) ? (10.0f * log10f(p)) : SPEC_MIN_DB;
        if (db < SPEC_MIN_DB) db = SPEC_MIN_DB;
        if (db > SPEC_MAX_DB) db = SPEC_MAX_DB;
        eng->mag_db[k] = db;
    }
}
