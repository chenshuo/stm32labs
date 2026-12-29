#include "fft_lab.h"

#include "arm_const_structs.h"
#include "arm_math.h"
#include "main.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

const char *const k_fft_demo_titles[DEMO_COUNT] = {
    "Fourier Square Synthesis (adjustable K odd harmonics vs Ideal Square)",
    "Gibbs Corner Overshoot (16 odd harmonics up to 31*f0 vs Ideal Square)",
    "Parseval & Phase: Zero-Phase vs Schroeder-Phase 16-Tone (exact same |X| & RMS!)",
    "Parseval & Phase: Zero-Phase vs Random-Phase 16-Tone (exact same |X| & RMS!)",
    "Fourier Sawtooth Synthesis (adjustable K harmonics vs Ideal Sawtooth)",
    "DFT Circular Delay: Pulse x[n] vs Freq-Domain Phase-Ramp Shift (N/4)",
    "Convolution Theorem: Circular Wrap-Around vs Zero-Padded Linear Conv"
};

const char *const k_fft_demo_ch1[DEMO_COUNT] = {
    "Square partial sum (K odd)",
    "Square partial sum (16 odd)",
    "Zero-phase 16-tone (high CF)",
    "Zero-phase 16-tone (high CF)",
    "Sawtooth partial sum (K harm)",
    "Original asymmetric pulse",
    "Circular conv (unpadded wrap)"
};

const char *const k_fft_demo_ch2[DEMO_COUNT] = {
    "Ideal 187.5 Hz Square",
    "Ideal 187.5 Hz Square",
    "Schroeder-phase 16-tone (low CF)",
    "Random-phase 16-tone",
    "Ideal 187.5 Hz Sawtooth",
    "Circular shift N/4 via DFT",
    "Linear conv (zero-padded)"
};

/* ---------- Shared static scratch buffers ----------
 *
 * All of .bss must stay below 0x20020000, the end of the 128 KB zero-wait-state
 * DTCM-RAM. D-Cache is off, so an array that spills into SRAM1 costs about 6 extra
 * cycles per float read and distorts the cycle counts. Check with:
 *   arm-none-eabi-nm build/Release/ch06-fft-nucleo.elf | grep _ebss
 */

static float g_real_in[FFT_LAB_MAX_N];
static float g_real_in2[256];               /* Benchmark 2 only, N = 256 */
static float g_real_out[FFT_LAB_MAX_N];
static float g_cplx_b[FFT_LAB_MAX_N * 2U];
static float g_twiddle_cos[FFT_LAB_MAX_N];
static float g_twiddle_sin[FFT_LAB_MAX_N];

/* Q15 scratch buffers for arm_rfft_q15 benchmark */
static q15_t g_q15_in[FFT_LAB_MAX_N];
static q15_t g_q15_tmp[FFT_LAB_MAX_N];
static q15_t g_q15_out[FFT_LAB_MAX_N * 2U];

/* OLA vs Direct FIR scratch buffers */
#define OLA_MAX_TAPS    512U
#define OLA_MAX_BLK     2048U

/* Benchmarks 1 and 2 use the complex arrays; benchmark 3 and the waveform demos use
 * the FIR/OLA ones. They never run at the same time, so they share memory. */
static union {
    float cplx_a[FFT_LAB_MAX_N * 2U];
    struct {
        float H[OLA_MAX_BLK];               /* Packed RFFT spectrum of h */
        float ref[OLA_MAX_BLK];
    } ola;
} g_shared_a;

static union {
    float cplx_ref[FFT_LAB_MAX_N * 2U];
    struct {
        float h[OLA_MAX_TAPS];
        float h_rev[OLA_MAX_TAPS];
        float overlap[OLA_MAX_TAPS];
        float state[OLA_MAX_TAPS + OLA_MAX_BLK];
    } fir;
} g_shared_ref;

#define g_cplx_a        (g_shared_a.cplx_a)
#define g_ola_H         (g_shared_a.ola.H)
#define g_ola_ref       (g_shared_a.ola.ref)
#define g_cplx_ref      (g_shared_ref.cplx_ref)
#define g_fir_h         (g_shared_ref.fir.h)
#define g_fir_h_rev     (g_shared_ref.fir.h_rev)
#define g_ola_overlap   (g_shared_ref.fir.overlap)
#define g_fir_state     (g_shared_ref.fir.state)

static float g_ola_X[OLA_MAX_BLK];
static float g_ola_Y[OLA_MAX_BLK];
static float g_ola_time[OLA_MAX_BLK];

static inline uint32_t dwt_cycles(void)
{
    return DWT->CYCCNT;
}

/* ---------- Textbook Section 6.5 Algorithms ---------- */

/* Precompute N-point unit-circle twiddle table: cos(2*pi*m/N), sin(2*pi*m/N) */
static void init_twiddles(uint32_t N)
{
    double step = 2.0 * M_PI / (double)N;
    for (uint32_t m = 0U; m < N; m++) {
        g_twiddle_cos[m] = (float)cos(step * (double)m);
        g_twiddle_sin[m] = (float)sin(step * (double)m);
    }
}

/* Direct O(N^2) complex DFT using precomputed twiddle LUT (no trig inside loop) */
static void dft_naive_f32(const float *in_cplx, float *out_cplx, uint32_t N)
{
    const uint32_t mask = N - 1U;
    for (uint32_t k = 0U; k < N; k++) {
        float sr = 0.0f;
        float si = 0.0f;
        uint32_t idx = 0U;
        for (uint32_t n = 0U; n < N; n++) {
            float xr = in_cplx[2U * n];
            float xi = in_cplx[2U * n + 1U];
            float wr = g_twiddle_cos[idx];
            float wi = -g_twiddle_sin[idx];
            sr += xr * wr - xi * wi;
            si += xr * wi + xi * wr;
            idx = (idx + k) & mask;
        }
        out_cplx[2U * k]      = sr;
        out_cplx[2U * k + 1U] = si;
    }
}

/* Textbook ~35-line iterative Radix-2 Cooley-Tukey CFFT (Section 6.5) */
static void fft_radix2_f32(float *buf_cplx, uint32_t N)
{
    /* 1. Bit-reversal permutation */
    for (uint32_t i = 1U, j = 0U; i < N; i++) {
        uint32_t bit = N >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            float tr = buf_cplx[2U * i];
            float ti = buf_cplx[2U * i + 1U];
            buf_cplx[2U * i]      = buf_cplx[2U * j];
            buf_cplx[2U * i + 1U] = buf_cplx[2U * j + 1U];
            buf_cplx[2U * j]      = tr;
            buf_cplx[2U * j + 1U] = ti;
        }
    }

    /* 2. log2(N) butterfly stages */
    for (uint32_t len = 2U; len <= N; len <<= 1) {
        uint32_t half = len >> 1;
        uint32_t tw_step = N / len;
        for (uint32_t i = 0U; i < N; i += len) {
            uint32_t tw = 0U;
            for (uint32_t j = 0U; j < half; j++) {
                float wr = g_twiddle_cos[tw];
                float wi = -g_twiddle_sin[tw];
                uint32_t u = i + j;
                uint32_t v = u + half;
                float ur = buf_cplx[2U * u];
                float ui = buf_cplx[2U * u + 1U];
                float vr = buf_cplx[2U * v];
                float vi = buf_cplx[2U * v + 1U];
                float tr = vr * wr - vi * wi;
                float ti = vr * wi + vi * wr;
                buf_cplx[2U * u]      = ur + tr;
                buf_cplx[2U * u + 1U] = ui + ti;
                buf_cplx[2U * v]      = ur - tr;
                buf_cplx[2U * v + 1U] = ui - ti;
                tw += tw_step;
            }
        }
    }
}

static const arm_cfft_instance_f32 *get_cmsis_cfft(uint32_t N)
{
    switch (N) {
    case 16U:   return &arm_cfft_sR_f32_len16;
    case 32U:   return &arm_cfft_sR_f32_len32;
    case 64U:   return &arm_cfft_sR_f32_len64;
    case 128U:  return &arm_cfft_sR_f32_len128;
    case 256U:  return &arm_cfft_sR_f32_len256;
    case 512U:  return &arm_cfft_sR_f32_len512;
    case 1024U: return &arm_cfft_sR_f32_len1024;
    case 2048U: return &arm_cfft_sR_f32_len2048;
    default:    return NULL;
    }
}

/* ---------- Benchmark 1: Direct DFT vs Radix-2 vs CMSIS CFFT vs RFFT f32/q15 ---------- */

void fft_lab_run_fft_bench(void)
{
    static const uint32_t k_sizes[] = { 16U, 32U, 64U, 128U, 256U, 512U, 1024U, 2048U };
    const uint32_t n_sizes = (uint32_t)(sizeof(k_sizes) / sizeof(k_sizes[0]));

    printf("\n=== Benchmark 1: DFT vs FFT Complexity & Real-FFT Packing (Cortex-M7 @ 216 MHz) ===\n");
    printf("   N | Naive DFT(cyc) | Radix2 C(cyc) | CMSIS CFFT | CMSIS RFFT | RFFT Q15 | DFT/RFFT | MaxErr\n");
    printf("-----+----------------+---------------+------------+------------+----------+----------+---------\n");

    for (uint32_t si = 0U; si < n_sizes; si++) {
        uint32_t N = k_sizes[si];
        init_twiddles(N);

        /* Deterministic multi-tone real test vector */
        for (uint32_t n = 0U; n < N; n++) {
            float x = 0.50f * sinf(2.0f * (float)M_PI * 3.0f * (float)n / (float)N)
                    + 0.30f * cosf(2.0f * (float)M_PI * 7.0f * (float)n / (float)N + 0.4f);
            g_real_in[n] = x;
            g_cplx_a[2U * n] = x;
            g_cplx_a[2U * n + 1U] = 0.0f;
            g_q15_in[n] = (q15_t)(x * 16384.0f);
        }

        /* 1. Direct O(N^2) DFT */
        uint32_t t0 = dwt_cycles();
        dft_naive_f32(g_cplx_a, g_cplx_ref, N);
        uint32_t cyc_dft = dwt_cycles() - t0;

        /* 2. Textbook iterative Radix-2 FFT */
        memcpy(g_cplx_b, g_cplx_a, 2U * N * sizeof(float));
        t0 = dwt_cycles();
        fft_radix2_f32(g_cplx_b, N);
        uint32_t cyc_rad2 = dwt_cycles() - t0;

        /* Verify Radix-2 vs Naive DFT */
        float max_err = 0.0f;
        for (uint32_t k = 0U; k < 2U * N; k++) {
            float e = fabsf(g_cplx_b[k] - g_cplx_ref[k]);
            if (e > max_err) max_err = e;
        }
        max_err /= (float)N;

        /* 3. CMSIS-DSP arm_cfft_f32 (average over reps for short N) */
        const arm_cfft_instance_f32 *cfft = get_cmsis_cfft(N);
        uint32_t reps = (N <= 128U) ? 16U : 4U;
        uint32_t cyc_cfft = 0U;
        for (uint32_t r = 0U; r < reps; r++) {
            memcpy(g_cplx_b, g_cplx_a, 2U * N * sizeof(float));
            t0 = dwt_cycles();
            arm_cfft_f32(cfft, g_cplx_b, 0, 1);
            cyc_cfft += (dwt_cycles() - t0);
        }
        cyc_cfft /= reps;

        /* 4. CMSIS-DSP arm_rfft_fast_f32 (supports N >= 32) */
        uint32_t cyc_rfft = 0U;
        if (N >= 32U) {
            arm_rfft_fast_instance_f32 rfft;
            arm_rfft_fast_init_f32(&rfft, (uint16_t)N);
            for (uint32_t r = 0U; r < reps; r++) {
                memcpy(g_ola_time, g_real_in, N * sizeof(float));
                t0 = dwt_cycles();
                arm_rfft_fast_f32(&rfft, g_ola_time, g_real_out, 0);
                cyc_rfft += (dwt_cycles() - t0);
            }
            cyc_rfft /= reps;
        }

        /* 5. CMSIS-DSP arm_rfft_q15 (supports N >= 32) */
        uint32_t cyc_q15 = 0U;
        if (N >= 32U) {
            arm_rfft_instance_q15 rq15;
            if (arm_rfft_init_q15(&rq15, N, 0, 1) == ARM_MATH_SUCCESS) {
                for (uint32_t r = 0U; r < reps; r++) {
                    memcpy(g_q15_tmp, g_q15_in, N * sizeof(q15_t));
                    t0 = dwt_cycles();
                    arm_rfft_q15(&rq15, g_q15_tmp, g_q15_out);
                    cyc_q15 += (dwt_cycles() - t0);
                }
                cyc_q15 /= reps;
            }
        }

        if (cyc_rfft > 0U) {
            float ratio = (float)cyc_dft / (float)cyc_rfft;
            printf("%4lu | %14lu | %13lu | %10lu | %10lu | %8lu | %7.1fx | %.1e\n",
                   (unsigned long)N,
                   (unsigned long)cyc_dft,
                   (unsigned long)cyc_rad2,
                   (unsigned long)cyc_cfft,
                   (unsigned long)cyc_rfft,
                   (unsigned long)cyc_q15,
                   (double)ratio,
                   (double)max_err);
        } else {
            float ratio = (float)cyc_dft / (float)cyc_cfft;
            printf("%4lu | %14lu | %13lu | %10lu |        N/A |      N/A | %7.1fx | %.1e\n",
                   (unsigned long)N,
                   (unsigned long)cyc_dft,
                   (unsigned long)cyc_rad2,
                   (unsigned long)cyc_cfft,
                   (double)ratio,
                   (double)max_err);
        }
    }
    printf("Note: MaxErr = max(|Radix2 - DFT|) / N; N=16 RFFT N/A (CMSIS RFFT starts at N=32).\n");
}

/* ---------- Benchmark 2: Section 6.4.4 Two Real FFTs in One Complex FFT ---------- */

void fft_lab_run_dual_real_bench(void)
{
    const uint32_t N = 256U;
    const arm_cfft_instance_f32 *cfft = &arm_cfft_sR_f32_len256;

    for (uint32_t n = 0U; n < N; n++) {
        g_real_in[n]  = 0.6f * sinf(2.0f * (float)M_PI * 5.0f * (float)n / (float)N)
                      + 0.25f * cosf(2.0f * (float)M_PI * 19.0f * (float)n / (float)N);
        g_real_in2[n] = 0.5f * cosf(2.0f * (float)M_PI * 11.0f * (float)n / (float)N)
                      - 0.35f * sinf(2.0f * (float)M_PI * 29.0f * (float)n / (float)N);
    }

    /* Method A: Two separate N-point complex FFTs */
    uint32_t t0 = dwt_cycles();
    for (uint32_t n = 0U; n < N; n++) {
        g_cplx_a[2U * n] = g_real_in[n];
        g_cplx_a[2U * n + 1U] = 0.0f;
        g_cplx_b[2U * n] = g_real_in2[n];
        g_cplx_b[2U * n + 1U] = 0.0f;
    }
    arm_cfft_f32(cfft, g_cplx_a, 0, 1);
    arm_cfft_f32(cfft, g_cplx_b, 0, 1);
    uint32_t cyc_two_cfft = dwt_cycles() - t0;

    /* Method B: Pack z = x + j*y -> ONE complex FFT + conjugate-symmetry unpack */
    t0 = dwt_cycles();
    for (uint32_t n = 0U; n < N; n++) {
        g_cplx_ref[2U * n]      = g_real_in[n];
        g_cplx_ref[2U * n + 1U] = g_real_in2[n];
    }
    arm_cfft_f32(cfft, g_cplx_ref, 0, 1);

    /* Unpack X[k] = 0.5*(Z[k] + Z*[N-k]), Y[k] = -0.5j*(Z[k] - Z*[N-k]) for k = 0..N/2 */
    float max_err = 0.0f;
    for (uint32_t k = 0U; k <= N / 2U; k++) {
        uint32_t km = (k == 0U) ? 0U : (N - k);
        float zr  = g_cplx_ref[2U * k];
        float zi  = g_cplx_ref[2U * k + 1U];
        float zmr = g_cplx_ref[2U * km];
        float zmi = g_cplx_ref[2U * km + 1U];

        float xr = 0.5f * (zr + zmr);
        float xi = 0.5f * (zi - zmi);
        float yr = 0.5f * (zi + zmi);
        float yi = 0.5f * (zmr - zr);

        g_ola_X[2U * k] = xr;
        g_ola_X[2U * k + 1U] = xi;
        g_ola_Y[2U * k] = yr;
        g_ola_Y[2U * k + 1U] = yi;
    }
    uint32_t cyc_packed = dwt_cycles() - t0;

    for (uint32_t k = 0U; k <= N / 2U; k++) {
        float exr = fabsf(g_ola_X[2U * k]     - g_cplx_a[2U * k]);
        float exi = fabsf(g_ola_X[2U * k + 1U] - g_cplx_a[2U * k + 1U]);
        float eyr = fabsf(g_ola_Y[2U * k]     - g_cplx_b[2U * k]);
        float eyi = fabsf(g_ola_Y[2U * k + 1U] - g_cplx_b[2U * k + 1U]);
        if (exr > max_err) max_err = exr;
        if (exi > max_err) max_err = exi;
        if (eyr > max_err) max_err = eyr;
        if (eyi > max_err) max_err = eyi;
    }

    printf("\n=== Benchmark 2: Two 256-pt Real FFTs in One Complex FFT (Section 6.4.4) ===\n");
    printf("  2x arm_cfft_f32(256) : %lu cycles\n", (unsigned long)cyc_two_cfft);
    printf("  1x packed + unpack   : %lu cycles (%.2fx faster, max err = %.2e)\n",
           (unsigned long)cyc_packed,
           (double)((float)cyc_two_cfft / (float)cyc_packed),
           (double)(max_err / (float)N));
}

/* ---------- Benchmark 3: Section 6.7 Direct FIR vs OLA FFT Convolution Crossover ---------- */

static void multiply_packed_rfft(const float *X, const float *H, float *Y, uint32_t N)
{
    /* CMSIS arm_rfft_fast_f32 packs DC in [0], Nyquist in [1], complex bins 1..N/2-1 in [2..N-1] */
    Y[0] = X[0] * H[0];
    Y[1] = X[1] * H[1];
    arm_cmplx_mult_cmplx_f32(&X[2], &H[2], &Y[2], (N / 2U) - 1U);
}

void fft_lab_run_ola_bench(void)
{
    static const struct {
        uint32_t M;     /* Filter taps */
        uint32_t N;     /* Optimal OLA FFT size >= 2*M */
    } k_cases[] = {
        {  16U,  128U },
        {  32U,  256U },
        {  64U,  512U },
        { 128U,  512U },
        { 256U, 1024U },
        { 512U, 2048U },
    };
    const uint32_t n_cases = (uint32_t)(sizeof(k_cases) / sizeof(k_cases[0]));

    printf("\n=== Benchmark 3: Direct FIR (arm_fir_f32) vs OLA FFT Convolution Crossover (Section 6.7) ===\n");
    printf("  Taps M | OLA FFT N | Block L | Direct cyc/smp | OLA cyc/smp | Speedup | Max |FIR-OLA|\n");
    printf("---------+-----------+---------+----------------+-------------+---------+--------------\n");

    for (uint32_t ci = 0U; ci < n_cases; ci++) {
        uint32_t M = k_cases[ci].M;
        uint32_t N = k_cases[ci].N;
        uint32_t L = N - M + 1U;

        /* Design a normalized Hann-windowed low-pass impulse response of length M */
        float sum = 0.0f;
        for (uint32_t m = 0U; m < M; m++) {
            float t = (float)m - 0.5f * (float)(M - 1U);
            float sinc = (fabsf(t) < 1e-6f) ? 0.25f : (sinf((float)M_PI * 0.25f * t) / ((float)M_PI * t));
            float w = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * (float)m / (float)(M - 1U)));
            g_fir_h[m] = sinc * w;
            sum += g_fir_h[m];
        }
        for (uint32_t m = 0U; m < M; m++) {
            g_fir_h[m] /= sum;
            g_fir_h_rev[M - 1U - m] = g_fir_h[m];
        }

        /* Generate 2-block continuous test input */
        for (uint32_t i = 0U; i < L; i++) {
            g_real_in[i] = 0.6f * sinf(0.11f * (float)i) + 0.3f * cosf(0.73f * (float)i);
        }

        /* 1. Direct time-domain FIR (arm_fir_f32) */
        arm_fir_instance_f32 fir;
        arm_fir_init_f32(&fir, (uint16_t)M, g_fir_h_rev, g_fir_state, L);
        /* Warm up 1 block so steady-state matches OLA second block */
        arm_fir_f32(&fir, g_real_in, g_ola_ref, L);
        uint32_t t0 = dwt_cycles();
        arm_fir_f32(&fir, g_real_in, g_ola_ref, L);
        uint32_t cyc_fir = dwt_cycles() - t0;

        /* 2. OLA FFT convolution (precompute H[k] once) */
        arm_rfft_fast_instance_f32 rfft;
        arm_rfft_fast_init_f32(&rfft, (uint16_t)N);
        memset(g_ola_time, 0, N * sizeof(float));
        memcpy(g_ola_time, g_fir_h, M * sizeof(float));
        arm_rfft_fast_f32(&rfft, g_ola_time, g_ola_H, 0);
        memset(g_ola_overlap, 0, (M - 1U) * sizeof(float));

        /* Warm up block 1 */
        memset(g_ola_time, 0, N * sizeof(float));
        memcpy(g_ola_time, g_real_in, L * sizeof(float));
        arm_rfft_fast_f32(&rfft, g_ola_time, g_ola_X, 0);
        multiply_packed_rfft(g_ola_X, g_ola_H, g_ola_Y, N);
        arm_rfft_fast_f32(&rfft, g_ola_Y, g_ola_time, 1);
        for (uint32_t i = 0U; i < M - 1U; i++) {
            g_ola_overlap[i] = g_ola_time[L + i];
        }

        /* Timed block 2 (steady-state OLA) */
        t0 = dwt_cycles();
        memcpy(g_ola_time, g_real_in, L * sizeof(float));
        memset(&g_ola_time[L], 0, (N - L) * sizeof(float));
        arm_rfft_fast_f32(&rfft, g_ola_time, g_ola_X, 0);
        multiply_packed_rfft(g_ola_X, g_ola_H, g_ola_Y, N);
        arm_rfft_fast_f32(&rfft, g_ola_Y, g_ola_time, 1);
        for (uint32_t i = 0U; i < M - 1U; i++) {
            g_ola_time[i] += g_ola_overlap[i];
            g_ola_overlap[i] = g_ola_time[L + i];
        }
        uint32_t cyc_ola = dwt_cycles() - t0;

        float max_diff = 0.0f;
        for (uint32_t i = 0U; i < L; i++) {
            float d = fabsf(g_ola_ref[i] - g_ola_time[i]);
            if (d > max_diff) max_diff = d;
        }

        float fir_cps = (float)cyc_fir / (float)L;
        float ola_cps = (float)cyc_ola / (float)L;
        printf("  %6lu | %9lu | %7lu | %14.1f | %11.1f | %6.2fx | %.2e\n",
               (unsigned long)M,
               (unsigned long)N,
               (unsigned long)L,
               (double)fir_cps,
               (double)ola_cps,
               (double)(fir_cps / ola_cps),
               (double)max_diff);
    }
    printf("Note: Speedup > 1.0x means OLA FFT beats time-domain arm_fir_f32 on Cortex-M7.\n");
}

/* ---------- Dual-DAC 256-Point Waveform Synthesis (187.5 Hz @ 48 kHz) ---------- */

static void compute_stats(const float *buf, uint32_t N, float *rms, float *peak, float *cf)
{
    double sum2 = 0.0;
    float pk = 0.0f;
    for (uint32_t i = 0U; i < N; i++) {
        float a = fabsf(buf[i]);
        if (a > pk) pk = a;
        sum2 += (double)buf[i] * (double)buf[i];
    }
    float r = (float)sqrt(sum2 / (double)N);
    *rms = r;
    *peak = pk;
    *cf = (r > 1e-6f) ? (pk / r) : 0.0f;
}

static void synth_multisine_ifft(uint32_t K, const float *phases, float *out_256)
{
    /* Synthesize K equal-amplitude harmonics k = 1..K via 256-pt inverse RFFT */
    arm_rfft_fast_instance_f32 rfft;
    arm_rfft_fast_init_f32(&rfft, FFT_LAB_WAVE_N);

    memset(g_ola_X, 0, FFT_LAB_WAVE_N * sizeof(float));
    /* Scale so K=16 zero-phase peak reaches ~0.88 (leaves headroom in DAC [-1, +1]) */
    float bin_amp = 0.88f * ((float)FFT_LAB_WAVE_N * 0.5f) / (float)K;
    for (uint32_t k = 1U; k <= K; k++) {
        g_ola_X[2U * k]      = bin_amp * cosf(phases[k - 1U]);
        g_ola_X[2U * k + 1U] = bin_amp * sinf(phases[k - 1U]);
    }
    arm_rfft_fast_f32(&rfft, g_ola_X, out_256, 1);
}

void fft_lab_build_wave(fft_demo_t demo,
                        uint16_t num_harmonics,
                        float *ch1_256,
                        float *ch2_256,
                        fft_wave_stats_t *stats)
{
    const uint32_t N = FFT_LAB_WAVE_N;
    arm_rfft_fast_instance_f32 rfft;
    arm_rfft_fast_init_f32(&rfft, N);

    if (num_harmonics < 1U) num_harmonics = 1U;
    if (num_harmonics > 31U) num_harmonics = 31U;

    switch (demo) {
    case DEMO_SQ_PARTIAL:
    case DEMO_SQ_GIBBS: {
        uint32_t K = (demo == DEMO_SQ_GIBBS) ? 16U : (uint32_t)num_harmonics;
        if (K > 31U) K = 31U;
        for (uint32_t n = 0U; n < N; n++) {
            float phase0 = 2.0f * (float)M_PI * (float)n / (float)N;
            float sum = 0.0f;
            for (uint32_t m = 0U; m < K; m++) {
                float k = (float)(2U * m + 1U);
                sum += sinf(k * phase0) / k;
            }
            /* Scale by 0.78 so Gibbs ~9% overshoot stays cleanly within [-1, +1] */
            ch1_256[n] = (4.0f / (float)M_PI) * 0.78f * sum;
            ch2_256[n] = (n < N / 2U) ? 0.78f : -0.78f;
        }
        break;
    }

    case DEMO_PHASE_SCHROEDER:
    case DEMO_PHASE_RANDOM: {
        const uint32_t K = 16U;
        float ph_zero[16];
        float ph_alt[16];
        uint32_t rng = 0x5A17C3D1UL;
        for (uint32_t i = 0U; i < K; i++) {
            ph_zero[i] = 0.0f;
            if (demo == DEMO_PHASE_SCHROEDER) {
                /* Schroeder (1970) low crest-factor multisine phase formula */
                ph_alt[i] = -(float)M_PI * (float)i * (float)(i + 1U) / (float)K;
            } else {
                rng ^= rng << 13;
                rng ^= rng >> 17;
                rng ^= rng << 5;
                ph_alt[i] = ((float)(rng & 0xFFFFU) / 65536.0f) * 2.0f * (float)M_PI;
            }
        }
        synth_multisine_ifft(K, ph_zero, ch1_256);
        synth_multisine_ifft(K, ph_alt,  ch2_256);
        break;
    }

    case DEMO_SAW_PARTIAL: {
        uint32_t K = (uint32_t)num_harmonics;
        if (K > 31U) K = 31U;
        for (uint32_t n = 0U; n < N; n++) {
            float phase0 = 2.0f * (float)M_PI * (float)n / (float)N;
            float sum = 0.0f;
            for (uint32_t k = 1U; k <= K; k++) {
                float sign = (k & 1U) ? 1.0f : -1.0f;
                sum += sign * sinf((float)k * phase0) / (float)k;
            }
            ch1_256[n] = (2.0f / (float)M_PI) * 0.78f * sum;
            /* Ideal sawtooth centered around 0 */
            float frac = (float)n / (float)N;
            ch2_256[n] = (frac < 0.5f) ? (1.56f * frac) : (1.56f * (frac - 1.0f));
        }
        break;
    }

    case DEMO_CIRC_SHIFT: {
        /* CH1: Smooth asymmetric pulse; CH2: Shifted by N/4 PURELY via DFT phase ramp */
        for (uint32_t n = 0U; n < N; n++) {
            float u = (float)n - 40.0f;
            float p1 = expf(-0.5f * (u / 10.0f) * (u / 10.0f));
            float u2 = (float)n - 72.0f;
            float p2 = -0.55f * expf(-0.5f * (u2 / 14.0f) * (u2 / 14.0f));
            ch1_256[n] = 0.85f * (p1 + p2);
        }
        memcpy(g_ola_time, ch1_256, N * sizeof(float));
        arm_rfft_fast_f32(&rfft, g_ola_time, g_ola_X, 0);

        /* Multiply X[k] by exp(-j * 2*pi*k * shift / N), shift = N/4 = 64 samples */
        const uint32_t shift = N / 4U;
        g_ola_Y[0] = g_ola_X[0];
        g_ola_Y[1] = g_ola_X[1] * ((shift & 1U) ? -1.0f : 1.0f);
        for (uint32_t k = 1U; k < N / 2U; k++) {
            float ang = -2.0f * (float)M_PI * (float)k * (float)shift / (float)N;
            float cr = cosf(ang);
            float ci = sinf(ang);
            float xr = g_ola_X[2U * k];
            float xi = g_ola_X[2U * k + 1U];
            g_ola_Y[2U * k]      = xr * cr - xi * ci;
            g_ola_Y[2U * k + 1U] = xr * ci + xi * cr;
        }
        arm_rfft_fast_f32(&rfft, g_ola_Y, ch2_256, 1);
        break;
    }

    case DEMO_CIRC_VS_LIN_CONV:
    default: {
        /* Input x[n]: rectangular pulse near the END of the 256-pt frame (n = 210..235)
         * Filter h[n]: 64-sample exponential decay (length M = 64)
         *   CH1: 256-pt unpadded circular FFT conv -> tail WRAPS AROUND to n = 0..45!
         *   CH2: 512-pt zero-padded linear FFT conv (first 256 samples) -> clean, zero wrap! */
        static float x_sig[FFT_LAB_WAVE_N];
        static float h_sig[64];
        memset(x_sig, 0, sizeof(x_sig));
        for (uint32_t n = 205U; n < 235U; n++) {
            x_sig[n] = 1.0f;
        }
        float hsum = 0.0f;
        for (uint32_t m = 0U; m < 64U; m++) {
            h_sig[m] = expf(-(float)m / 18.0f);
            hsum += h_sig[m];
        }
        for (uint32_t m = 0U; m < 64U; m++) {
            h_sig[m] /= hsum;
        }

        /* CH1: Unpadded 256-pt circular convolution */
        memcpy(g_ola_time, x_sig, N * sizeof(float));
        arm_rfft_fast_f32(&rfft, g_ola_time, g_ola_X, 0);
        memset(g_ola_time, 0, N * sizeof(float));
        memcpy(g_ola_time, h_sig, 64U * sizeof(float));
        arm_rfft_fast_f32(&rfft, g_ola_time, g_ola_H, 0);
        multiply_packed_rfft(g_ola_X, g_ola_H, g_ola_Y, N);
        arm_rfft_fast_f32(&rfft, g_ola_Y, ch1_256, 1);

        /* CH2: Zero-padded 512-pt linear convolution (display samples 0..255) */
        arm_rfft_fast_instance_f32 rfft512;
        arm_rfft_fast_init_f32(&rfft512, 512U);
        memset(g_ola_time, 0, sizeof(g_ola_time));
        memcpy(g_ola_time, x_sig, N * sizeof(float));
        arm_rfft_fast_f32(&rfft512, g_ola_time, g_ola_X, 0);
        memset(g_ola_time, 0, sizeof(g_ola_time));
        memcpy(g_ola_time, h_sig, 64U * sizeof(float));
        arm_rfft_fast_f32(&rfft512, g_ola_time, g_ola_H, 0);
        multiply_packed_rfft(g_ola_X, g_ola_H, g_ola_Y, 512U);
        arm_rfft_fast_f32(&rfft512, g_ola_Y, g_ola_time, 1);
        memcpy(ch2_256, g_ola_time, N * sizeof(float));

        /* Scale cleanly to ~0.85 peak (unipolar 0..+0.85 -> easy to see wrap at n=0!) */
        float pk = 0.0f;
        for (uint32_t n = 0U; n < N; n++) {
            if (fabsf(ch1_256[n]) > pk) pk = fabsf(ch1_256[n]);
            if (fabsf(ch2_256[n]) > pk) pk = fabsf(ch2_256[n]);
        }
        if (pk > 1e-6f) {
            float sc = 0.85f / pk;
            for (uint32_t n = 0U; n < N; n++) {
                ch1_256[n] = ch1_256[n] * sc - 0.35f;
                ch2_256[n] = ch2_256[n] * sc - 0.35f;
            }
        }
        break;
    }
    }

    if (stats != NULL) {
        compute_stats(ch1_256, N, &stats->ch1_rms, &stats->ch1_peak, &stats->ch1_cf);
        compute_stats(ch2_256, N, &stats->ch2_rms, &stats->ch2_peak, &stats->ch2_cf);
    }
}
