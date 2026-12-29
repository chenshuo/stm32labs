#ifndef NOTCH_ENGINE_H
#define NOTCH_ENGINE_H

/*
 * Portable Chapter 4 Real-Time Cascaded IIR Notch & Automatic Howling
 * Suppression (NHS) Engine (22.05 kHz, BLOCK_SIZE = 128).
 *
 * Implements exact Chapter 4 eq. (eq:notch) 5-coefficient 2nd-order IIR
 * notch sections (DF2T) plus 512-pt Hann FFT narrowband howling detection.
 * Compiles identically on STM32F769I-DISCO and native Linux/macOS (-DHOST_SIM).
 */

#include <stdint.h>

#ifndef HOST_SIM
#include "arm_math.h"
#endif

#define NOTCH_BLOCK_SIZE        128U        /* 5.80 ms @ 22.05 kHz */
#define NOTCH_FFT_SIZE          512U        /* df = 43.07 Hz @ 22.05 kHz */
#define NOTCH_FFT_BINS          (NOTCH_FFT_SIZE / 2U + 1U)
#define NOTCH_MAX_SLOTS         6U          /* Up to 6 cascaded biquad notch filters */
#define NOTCH_MIN_DB            (-90.0f)

typedef enum {
    NOTCH_PEAK_DECAY = 0,   /* 3 s hold then slow 4 dB/s decay (default) */
    NOTCH_PEAK_INF,         /* Infinite peak hold until CLEAR */
    NOTCH_PEAK_INSTANT,     /* Instantaneous spectrum (no hold) */
    NOTCH_PEAK_MODE_COUNT
} notch_peak_mode_t;

typedef struct {
    uint8_t active;
    float   freq_hz;
    float   q_factor;
    /* Exact 5-coefficient IIR notch (DF2T): y = b0*x + s1; s1 = b1*x - a1*y + s2; s2 = b2*x - a2*y */
    float   b0, b1, b2;
    float   a1, a2;
    float   s1, s2;
} notch_slot_t;

typedef struct {
    float           fs;
    uint8_t         nhs_en;         /* 1 = automatic howling suppression active */
    float           loop_gain;      /* Digital loop gain (0.1 .. 16.0) */
    float           q_factor;       /* Notch quality factor (20, 30, 60) */
    uint8_t         q_idx;

    notch_slot_t    slots[NOTCH_MAX_SLOTS];
    uint32_t        num_active;
    uint32_t        next_evict;     /* Round-robin slot index if all slots full */

    /* Sliding 512-sample ring buffers for pre-notch & post-notch spectrum */
    float           in_ring[NOTCH_FFT_SIZE];
    float           out_ring[NOTCH_FFT_SIZE];
    uint32_t        ring_wr;
    uint32_t        hop_cnt;

    float           win[NOTCH_FFT_SIZE];
    float           coherent_gain;
    float           fft_in[NOTCH_FFT_SIZE];
    float           fft_out[NOTCH_FFT_SIZE];
    float           in_mag_db[NOTCH_FFT_BINS];
    float           in_peak_db[NOTCH_FFT_BINS];
    uint16_t        in_peak_hold[NOTCH_FFT_BINS];
    notch_peak_mode_t peak_mode;
    float           out_mag_db[NOTCH_FFT_BINS];

    /* Howling persistence tracker */
    int32_t         cand_bin;
    uint32_t        cand_streak;
    uint32_t        cooldown_frames;

    uint32_t        last_dsp_cycles;

#ifndef HOST_SIM
    arm_rfft_fast_instance_f32 rfft;
#endif
} notch_engine_t;

extern const float k_notch_q_presets[3];
extern const char *const k_notch_peak_mode_names[NOTCH_PEAK_MODE_COUNT];

void    notch_engine_init(notch_engine_t *eng, float sample_rate_hz);
void    notch_engine_set_nhs(notch_engine_t *eng, uint8_t enable);
void    notch_engine_set_gain(notch_engine_t *eng, float gain);
void    notch_engine_cycle_q(notch_engine_t *eng);
void    notch_engine_set_q(notch_engine_t *eng, float q);
void    notch_engine_set_peak_mode(notch_engine_t *eng, notch_peak_mode_t mode);
void    notch_engine_cycle_peak_mode(notch_engine_t *eng);
void    notch_engine_reset_peak_hold(notch_engine_t *eng);
void    notch_engine_clear_slots(notch_engine_t *eng);
int32_t notch_engine_add_slot(notch_engine_t *eng, float freq_hz);

/* Process one 128-sample block: applies loop gain + cascaded notches + FFT howling detector */
void    notch_engine_process_block(notch_engine_t *eng,
                                   const float *in_blk,
                                   float *out_blk);

#endif /* NOTCH_ENGINE_H */
