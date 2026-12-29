#ifndef SPEC_ENGINE_H
#define SPEC_ENGINE_H

#include <stdint.h>

#ifndef HOST_SIM
#include "arm_math.h"
#endif

#define SPEC_MAX_FFT        2048U
#define SPEC_MAX_BINS       (SPEC_MAX_FFT / 2U + 1U)
#define SPEC_HOP_SIZE       256U        /* 50% overlap for 512-pt denoiser WOLA */
#define SPEC_DENOISE_FFT    512U
#define SPEC_DENOISE_BINS   (SPEC_DENOISE_FFT / 2U + 1U)
#define SPEC_MIN_DB         (-85.0f)
#define SPEC_MAX_DB         (-5.0f)

typedef enum {
    SPEC_N_256 = 0,
    SPEC_N_512,
    SPEC_N_1024,
    SPEC_N_2048,
    SPEC_N_COUNT
} spec_size_idx_t;

typedef struct {
    float           fs;
    spec_size_idx_t size_idx;
    uint32_t        fft_size;
    float           coherent_gain;

    /* 8A: Sliding ring buffer for waterfall STFT (256..2048) */
    float           ring[SPEC_MAX_FFT];
    uint32_t        ring_wr;
    float           win[SPEC_MAX_FFT];
    float           fft_in[SPEC_MAX_FFT];
    float           fft_out[SPEC_MAX_FFT];
    float           mag_db[SPEC_MAX_BINS];
    uint32_t        last_stft_cycles;
    uint32_t        last_mag_cycles;
    uint32_t        last_dn_cycles;
    uint32_t        last_hop_cycles;

    /* 8B: 512-pt 50%-overlap sqrt-Hann WOLA spectral subtraction denoiser */
    uint8_t         denoise_en;
    uint8_t         noise_ready;
    uint8_t         noise_learning;
    uint32_t        noise_learn_frames;
    float           dn_win[SPEC_DENOISE_FFT];
    float           dn_prev_in[SPEC_HOP_SIZE];
    float           dn_ola_tail[SPEC_HOP_SIZE];
    float           dn_fft_in[SPEC_DENOISE_FFT];
    float           dn_fft_out[SPEC_DENOISE_FFT];
    float           noise_mag[SPEC_DENOISE_BINS];
    float           noise_acc[SPEC_DENOISE_BINS];

#ifndef HOST_SIM
    arm_rfft_fast_instance_f32 rfft_wf;
    arm_rfft_fast_instance_f32 rfft_dn;
#endif
} spec_engine_t;

extern const uint32_t k_spec_fft_sizes[SPEC_N_COUNT];

void spec_engine_init(spec_engine_t *eng, float sample_rate_hz);
void spec_engine_set_size(spec_engine_t *eng, spec_size_idx_t size_idx);
void spec_engine_start_noise_learn(spec_engine_t *eng);
void spec_engine_set_denoise(spec_engine_t *eng, uint8_t enable);

/* Process one 256-sample hop: updates waterfall mag_db[] and produces denoised/pass-through audio */
void spec_engine_process_hop(spec_engine_t *eng,
                             const float *in_hop,
                             float *out_hop);

#endif /* SPEC_ENGINE_H */
