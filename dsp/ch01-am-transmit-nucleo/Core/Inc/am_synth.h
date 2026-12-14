#ifndef AM_SYNTH_H
#define AM_SYNTH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Dual-DAC sample rate and baseband decimation factor */
#define AM_RF_FS            4000000.0f  /* 4.000 MS/s via TIM6 (108 MHz / 27) */
#define AM_AUDIO_DIV        64U
#define AM_AUDIO_FS         (AM_RF_FS / (float)AM_AUDIO_DIV) /* 62,500 Hz */

/* 12-bit DAC midscale and amplitudes */
#define AM_DAC_MID          2048
#define AM_RF_AMP_MAX       1950.0f     /* 98..3998 unbuffered PA4 swing */
#define AM_AUD_AMP_MAX      1600.0f     /* 448..3648 buffered PA5 monitor swing */

#define AM_NUM_CARRIERS     6U

typedef enum {
    AM_MODE_ODE_TO_JOY = 0,
    AM_MODE_MARY_LAMB,
    AM_MODE_TONE_1KHZ,
    AM_MODE_CARRIER_ONLY,
    AM_MODE_COUNT
} am_mode_t;

typedef struct {
    /* Current configuration */
    uint32_t carrier_hz;
    am_mode_t mode;
    float mod_depth;
    uint8_t rf_mute;

    /* 1. RF Carrier Gordon-Smith coupled oscillator (@ 4.0 MS/s) */
    float c_e;
    float c_x;
    float c_y;
    float c_q_target;

    /* 2. Baseband Audio Gordon-Smith coupled oscillator (@ 62.5 kHz) */
    float m_e;
    float m_x;
    float m_y;
    float m_q_target;
    uint8_t m_active;

    /* 3. Note envelope (1st-order DLTI decay @ 62.5 kHz) */
    float env;
    float decay_alpha;
    float release_alpha;
    uint32_t attack_steps;

    /* Sequencer state */
    uint32_t sub_rem;
    float cur_audio;
    uint32_t note_idx;
    uint32_t note_pos;
    uint32_t note_len;
    uint32_t release_start;
    uint32_t note_change_seq;
} am_synth_t;

extern const uint32_t am_carrier_freqs_hz[AM_NUM_CARRIERS];

void am_synth_init(am_synth_t *s, uint32_t carrier_hz, am_mode_t mode, float mod_depth);
void am_synth_set_carrier(am_synth_t *s, uint32_t carrier_hz);
void am_synth_set_mode(am_synth_t *s, am_mode_t mode);
void am_synth_set_mod_depth(am_synth_t *s, float mod_depth);
void am_synth_set_mute(am_synth_t *s, uint8_t mute);
void am_synth_fill_dual(am_synth_t *s, uint32_t *dst, uint32_t rf_samples);
const char *am_mode_name(am_mode_t mode);

#ifdef __cplusplus
}
#endif

#endif /* AM_SYNTH_H */
