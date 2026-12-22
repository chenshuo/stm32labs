#ifndef PITCH_ENGINE_H
#define PITCH_ENGINE_H

/*
 * Portable Chapter 10 Real-Time Pitch Shifter, YIN Pitch Detector, and
 * Chromatic Auto-Tune Engine (32 kHz, BLOCK_SIZE = 256).
 *
 * Compiles identically on STM32F769I-DISCO (Cortex-M7) and native Linux/macOS
 * host simulator (-DHOST_SIM).
 */

#include <stdint.h>

#define PITCH_BLOCK_SIZE        256U        /* 8.00 ms @ 32 kHz */
#define PITCH_RING_LEN          4096U       /* 128 ms circular delay line (power of 2) */
#define PITCH_RING_MASK         (PITCH_RING_LEN - 1U)

#define PITCH_YIN_DECIM         2U          /* 32 kHz -> 16 kHz for fast YIN */
#define PITCH_YIN_BUF_LEN       512U        /* 32 ms @ 16 kHz (W=256 + max_tau=200) */
#define PITCH_YIN_W             256U        /* 16 ms integration window */
#define PITCH_YIN_MIN_TAU       13U         /* ~1230 Hz upper bound */
#define PITCH_YIN_MAX_TAU       200U        /*  80 Hz lower bound */
#define PITCH_YIN_THRESH        0.15f       /* CMNDF absolute threshold */

#define PITCH_HIST_LEN          240U        /* ~3.84 s history @ 16 ms/point */

typedef enum {
    PITCH_MODE_BYPASS = 0,
    PITCH_MODE_SHIFT,           /* Manual constant semitone shift (-12..+12) */
    PITCH_MODE_AUTOTUNE,        /* Chromatic Auto-Tune driven by live YIN f0 */
    PITCH_MODE_HARMONY,         /* 50% dry + 50% shifted harmony */
    PITCH_MODE_COUNT
} pitch_mode_t;

typedef struct {
    float           fs;
    pitch_mode_t    mode;
    int32_t         semitones;      /* Manual shift in [-12, +12] */
    uint8_t         use_wsola;      /* 1 = WSOLA phase-aligned, 0 = naive Fairbanks OLA */

    /* Circular input delay line for dual-head pitch shifter */
    float           ring[PITCH_RING_LEN];
    uint32_t        ring_wr;
    float           phase_a;        /* [0, 1) */
    float           off_a;          /* WSOLA delay offset for head A (samples) */
    float           off_b;          /* WSOLA delay offset for head B (samples) */
    float           cur_ratio;      /* Smoothed active pitch ratio */
    float           target_ratio;   /* Commanded pitch ratio */

    /* 2x decimated circular buffer & state for YIN pitch detector */
    float           yin_ring[PITCH_YIN_BUF_LEN];
    uint32_t        yin_wr;
    float           yin_cmndf[PITCH_YIN_MAX_TAU + 1U];
    uint32_t        yin_best_tau;
    float           yin_best_val;
    uint32_t        hop_count;

    /* Current pitch analysis readouts */
    uint8_t         has_pitch;
    float           in_f0_hz;
    float           out_f0_hz;
    float           in_midi;
    float           out_midi;
    int32_t         in_cents;
    int32_t         auto_cents;     /* Applied correction in cents */
    char            in_note[8];
    char            out_note[8];

    /* Rolling history for LCD pitch trajectory plot (0.0f = unvoiced) */
    float           hist_in_midi[PITCH_HIST_LEN];
    float           hist_out_midi[PITCH_HIST_LEN];
    uint32_t        hist_wr;

    uint32_t        last_dsp_cycles;
} pitch_engine_t;

extern const char *const k_pitch_mode_names[PITCH_MODE_COUNT];
extern const char *const k_pitch_mode_short[PITCH_MODE_COUNT];

void pitch_engine_init(pitch_engine_t *eng, float sample_rate_hz);
void pitch_engine_set_mode(pitch_engine_t *eng, pitch_mode_t mode);
void pitch_engine_set_semitones(pitch_engine_t *eng, int32_t semitones);
void pitch_engine_set_wsola(pitch_engine_t *eng, uint8_t enable);

/* Process one 256-sample block (8.0 ms @ 32 kHz) */
void pitch_engine_process_block(pitch_engine_t *eng,
                                const float *in_blk,
                                float *out_blk);

#endif /* PITCH_ENGINE_H */
