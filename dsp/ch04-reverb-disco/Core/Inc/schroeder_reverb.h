#ifndef SCHROEDER_REVERB_H
#define SCHROEDER_REVERB_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define REVERB_FS           22050.0f
#define REVERB_NUM_COMBS    4U
#define REVERB_NUM_ALLPASS  2U
#define REVERB_MAX_COMB_LEN 1000U   /* max R comb delay = 987 samples */
#define REVERB_MAX_AP_LEN   140U    /* max R allpass delay = 133 samples */

typedef enum {
    REVERB_DRY = 0,
    REVERB_ONE_COMB,
    REVERB_FOUR_COMBS,
    REVERB_SCHROEDER,
    REVERB_DAMPED,
    REVERB_MODE_COUNT
} reverb_mode_t;

typedef struct {
    float buf[REVERB_MAX_COMB_LEN];
    uint16_t len;
    uint16_t idx;
    float gain;
    float lp;
} reverb_comb_t;

typedef struct {
    float buf[REVERB_MAX_AP_LEN];
    uint16_t len;
    uint16_t idx;
    float gain;
} reverb_allpass_t;

typedef struct {
    reverb_comb_t combs[REVERB_NUM_COMBS];
    reverb_allpass_t allpass[REVERB_NUM_ALLPASS];
} reverb_channel_t;

typedef struct {
    reverb_mode_t mode;
    float rt60_sec;
    float wet;
    float damp;
    uint8_t stereo_en;
    reverb_channel_t ch_l;
    reverb_channel_t ch_r;
} schroeder_reverb_t;

void reverb_init(schroeder_reverb_t *rv);
void reverb_clear(schroeder_reverb_t *rv);
void reverb_set_mode(schroeder_reverb_t *rv, reverb_mode_t mode);
void reverb_set_rt60(schroeder_reverb_t *rv, float rt60_sec);
void reverb_set_wet(schroeder_reverb_t *rv, float wet);
void reverb_set_damp(schroeder_reverb_t *rv, float damp);
void reverb_set_stereo(schroeder_reverb_t *rv, uint8_t enable);
void reverb_process_block(schroeder_reverb_t *rv, const float *in_mono,
                          float *out_l, float *out_r, uint32_t len);
const char *reverb_mode_name(reverb_mode_t mode);

#ifdef __cplusplus
}
#endif

#endif /* SCHROEDER_REVERB_H */
