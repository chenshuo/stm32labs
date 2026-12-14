#ifndef DTMF_DECODER_H
#define DTMF_DECODER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DTMF_FS             8000.0f
#define DTMF_N              205U
#define DTMF_HOP            102U
#define DTMF_NUM_LOW        4U
#define DTMF_NUM_HIGH       3U
#define DTMF_NUM_TONES      7U
#define DTMF_HISTORY_MAX    14U

#define DTMF_MIN_DB         (-60.0f)
#define DTMF_MAX_DB         0.0f
#define DTMF_THRESH_DB      (-42.0f)

typedef struct {
    /* Precomputed Goertzel coefficients: 2 * cos(2 * pi * f / fs) */
    float coeff_fund[DTMF_NUM_TONES];
    float coeff_harm[DTMF_NUM_TONES];

    /* Sliding frame buffer */
    float frame[DTMF_N];
    uint16_t fill;

    /* Validation option */
    uint8_t harm_check_en;

    /* Latest hop analysis results */
    float tone_db[DTMF_NUM_TONES];
    float harm_db[DTMF_NUM_TONES];
    int8_t active_row;      /* 0..3 or -1 when idle */
    int8_t active_col;      /* 0..2 or -1 when idle */
    char active_digit;      /* '0'..'9','*','#' or '\0' */
    uint8_t harm_rejected;  /* 1 if criteria A-D passed but 2nd-harmonic failed */
    uint32_t harm_reject_cnt;

    /* Debounce state machine */
    char cur_cand;
    char latched_digit;
    uint8_t hit_cnt;
    uint8_t miss_cnt;

    /* Recent decoded digits ring-shift history (oldest..newest, NUL-terminated) */
    char history[DTMF_HISTORY_MAX + 1U];
    uint8_t history_len;
    uint32_t history_seq;
    uint32_t total_digits;
    char new_digit;         /* One-shot newly accepted digit; popped by caller */
} dtmf_decoder_t;

extern const uint16_t dtmf_tone_freqs_hz[DTMF_NUM_TONES];

void dtmf_decoder_init(dtmf_decoder_t *dec);
void dtmf_decoder_clear_history(dtmf_decoder_t *dec);
void dtmf_decoder_set_harm_check(dtmf_decoder_t *dec, uint8_t enable);
void dtmf_decoder_process(dtmf_decoder_t *dec, const float *samples, uint32_t count);
char dtmf_decoder_pop_new_digit(dtmf_decoder_t *dec);

#ifdef __cplusplus
}
#endif

#endif /* DTMF_DECODER_H */
