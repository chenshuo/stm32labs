#ifndef SAMP_ENGINE_H
#define SAMP_ENGINE_H

/*
 * Portable Chapter 9 Sampling, Aliasing & Quantization Engine.
 *   - 8A: Physical PA4 (DAC1 @ 180 kHz) -> PA6 (ADC1 @ 8 kHz) aliasing FFT (or host/sim fallback)
 *   - 8B: 48 kHz real-time (-1)^m 8 kHz spectral inversion, 4-6 bit truncation,
 *         TPDF dither, and 1st-order error-feedback noise shaping.
 *
 * Compiles identically on STM32F769I-DISCO and native Linux/macOS (-DHOST_SIM).
 */

#include <stdint.h>

#ifndef HOST_SIM
#include "arm_math.h"
#endif

#define SAMP_AUDIO_FS           48000.0f
#define SAMP_AUDIO_BLOCK        256U        /* 5.33 ms @ 48 kHz */
#define SAMP_ADC_FS             8000.0f     /* 8A undersampling ADC rate */
#define SAMP_ALIAS_FFT_N        512U        /* df = 15.625 Hz @ 8 kHz */
#define SAMP_AUDIO_FFT_N        1024U       /* df = 46.875 Hz @ 48 kHz */
#define SAMP_MAX_FFT_N          1024U
#define SAMP_MAX_BINS           (SAMP_MAX_FFT_N / 2U + 1U)
#define SAMP_MIN_DB             (-100.0f)

typedef enum {
    SAMP_MODE_ALIAS = 0,        /* 8A: Physical DAC->ADC aliasing @ 8 kHz */
    SAMP_MODE_INVERT,           /* 8B: (-1)^m spectral inversion @ 8 kHz */
    SAMP_MODE_QUANT,            /* 8B: 4/5/6-bit truncation (harmonic spurs) */
    SAMP_MODE_DITHER,           /* 8B: 4/5/6-bit + TPDF dither */
    SAMP_MODE_NSHAPE,           /* 8B: 4/5/6-bit + TPDF + 1st-order noise shaping */
    SAMP_MODE_COUNT
} samp_mode_t;

typedef struct {
    float b0, b1, b2, a1, a2;
    float s1, s2;
} samp_biquad_t;

typedef struct {
    samp_mode_t     mode;
    uint8_t         bits;           /* 4, 5, or 6 bits */
    uint8_t         auto_sweep;     /* 1 = auto-sweep 8A DAC frequency 0.5..11.5 kHz */
    uint8_t         hw_jumper_ok;   /* 1 = real PA4->PA6 AC signal detected on STM32 */
    float           dac_freq_hz;    /* Commanded 8A input sine frequency (500..11500 Hz) */
    float           alias_theory_hz;/* Analytical folded frequency in [0, 4000] Hz */
    float           alias_meas_hz;  /* Measured FFT peak frequency in [0, 4000] Hz */
    float           alias_peak_db;

    /* Audio processing states (8B) */
    uint32_t        rng_state;      /* Fast xorshift32 PRNG for TPDF dither */
    float           ns_err;         /* 1st-order error feedback state e[n-1] */
    samp_biquad_t   inv_lpf_in;     /* 3.5 kHz anti-alias LPF before 6x decimation */
    samp_biquad_t   inv_lpf_out;    /* 3.5 kHz reconstruction LPF after 6x interp */
    uint32_t        inv_decim_cnt;
    int8_t          inv_sign;
    float           inv_held;
    float           alias_aud_phase;/* Optional audible tone monitor in 8A mode */

    /* Sliding ring buffers for FFT display */
    float           audio_ring[SAMP_AUDIO_FFT_N];
    uint32_t        audio_wr;
    float           alias_buf[SAMP_ALIAS_FFT_N];
    float           alias_sim_phase;

    /* Precomputed Hann windows + FFT working buffers */
    float           win512[SAMP_ALIAS_FFT_N];
    float           win1024[SAMP_AUDIO_FFT_N];
    float           fft_in[SAMP_MAX_FFT_N];
    float           fft_out[SAMP_MAX_FFT_N];
    float           mag_db[SAMP_MAX_BINS];
    float           audio_pwr_ema[SAMP_MAX_BINS];
    uint8_t         audio_ema_valid;
    uint32_t        active_fft_n;
    float           active_fs;

#ifndef HOST_SIM
    arm_rfft_fast_instance_f32 rfft512;
    arm_rfft_fast_instance_f32 rfft1024;
#endif
} samp_engine_t;

extern const char *const k_samp_mode_names[SAMP_MODE_COUNT];
extern const char *const k_samp_mode_short[SAMP_MODE_COUNT];

float samp_fold_freq(float f_in, float fs);

void  samp_engine_init(samp_engine_t *eng);
void  samp_engine_set_mode(samp_engine_t *eng, samp_mode_t mode);
void  samp_engine_set_bits(samp_engine_t *eng, uint8_t bits);
void  samp_engine_cycle_bits(samp_engine_t *eng);
void  samp_engine_set_dac_freq(samp_engine_t *eng, float freq_hz);
void  samp_engine_step_sweep(samp_engine_t *eng, float dt_sec);

/* Process one 256-sample 48 kHz audio block (8B processing, or gentle 8A aliased tone monitor) */
void  samp_engine_process_audio(samp_engine_t *eng,
                                const float *in_blk,
                                float *out_blk);

/* Feed 512 physical 8 kHz ADC1 samples (normalized to [-1, 1]) in 8A mode, or NULL to simulate */
void  samp_engine_analyze_alias(samp_engine_t *eng, const float *adc_512);

/* Compute 1024-pt Hann FFT of latest 48 kHz processed audio (for 8B display) */
void  samp_engine_analyze_audio(samp_engine_t *eng);

#endif /* SAMP_ENGINE_H */
