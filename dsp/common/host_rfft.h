#ifndef DSP_COMMON_HOST_RFFT_H
#define DSP_COMMON_HOST_RFFT_H

/*
 * Portable radix-2 real FFT / IFFT matching CMSIS-DSP arm_rfft_fast_f32 packed
 * format for native Linux/macOS host simulation (-DHOST_SIM):
 *   out[0]     = Re(X[0])     (DC)
 *   out[1]     = Re(X[N/2])   (Nyquist)
 *   out[2*k]   = Re(X[k]), out[2*k+1] = Im(X[k])   for k = 1 .. N/2 - 1
 *
 * Supports power-of-two sizes up to HOST_RFFT_MAX_N (4096).
 */

#include <math.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define HOST_RFFT_MAX_N     4096U

static inline void host_cfft_radix2(float *re, float *im, uint32_t N, int inv)
{
    /* Bit-reversal permutation */
    for (uint32_t i = 1U, j = 0U; i < N; i++) {
        uint32_t bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }

    for (uint32_t len = 2U; len <= N; len <<= 1) {
        double ang = (inv ? 2.0 : -2.0) * M_PI / (double)len;
        float wlen_r = (float)cos(ang);
        float wlen_i = (float)sin(ang);
        uint32_t half = len >> 1;
        for (uint32_t i = 0; i < N; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (uint32_t j = 0; j < half; j++) {
                uint32_t u = i + j;
                uint32_t v = u + half;
                float vr = re[v] * wr - im[v] * wi;
                float vi = re[v] * wi + im[v] * wr;
                re[v] = re[u] - vr;
                im[v] = im[u] - vi;
                re[u] += vr;
                im[u] += vi;
                float nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
        }
    }

    if (inv) {
        float inv_n = 1.0f / (float)N;
        for (uint32_t i = 0; i < N; i++) {
            re[i] *= inv_n;
            im[i] *= inv_n;
        }
    }
}

static inline void host_rfft_packed(const float *in, float *out, uint32_t N, uint8_t ifft_flag)
{
    static float re[HOST_RFFT_MAX_N];
    static float im[HOST_RFFT_MAX_N];

    if (N > HOST_RFFT_MAX_N) return;

    if (!ifft_flag) {
        for (uint32_t i = 0; i < N; i++) {
            re[i] = in[i];
            im[i] = 0.0f;
        }
        host_cfft_radix2(re, im, N, 0);
        out[0] = re[0];
        out[1] = re[N / 2U];
        for (uint32_t k = 1U; k < N / 2U; k++) {
            out[2U * k]      = re[k];
            out[2U * k + 1U] = im[k];
        }
    } else {
        re[0] = in[0]; im[0] = 0.0f;
        re[N / 2U] = in[1]; im[N / 2U] = 0.0f;
        for (uint32_t k = 1U; k < N / 2U; k++) {
            re[k] = in[2U * k];
            im[k] = in[2U * k + 1U];
            re[N - k] = in[2U * k];
            im[N - k] = -in[2U * k + 1U];
        }
        host_cfft_radix2(re, im, N, 1);
        for (uint32_t i = 0; i < N; i++) {
            out[i] = re[i];
        }
    }
}

#endif /* DSP_COMMON_HOST_RFFT_H */
