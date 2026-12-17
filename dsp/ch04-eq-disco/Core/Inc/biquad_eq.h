#ifndef BIQUAD_EQ_H
#define BIQUAD_EQ_H

#ifndef HOST_SIM
#include "arm_math.h"
#endif
#include <stdint.h>

#define EQ_NUM_BANDS        7U
#define EQ_GAIN_MIN_DB      (-12.0f)
#define EQ_GAIN_MAX_DB      (+12.0f)

typedef enum {
    EQ_BAND_LOW_SHELF = 0,
    EQ_BAND_PEAKING,
    EQ_BAND_HIGH_SHELF
} eq_band_type_t;

typedef struct {
    const char    *label;
    float          freq_hz;
    float          q_or_s;      /* Q for peaking, shelf slope S for shelves */
    eq_band_type_t type;
} eq_band_spec_t;

typedef enum {
    EQ_PRESET_FLAT = 0,
    EQ_PRESET_BASS,
    EQ_PRESET_VOCAL,
    EQ_PRESET_VSHAPE,
    EQ_PRESET_PHONE,
    EQ_PRESET_COUNT
} eq_preset_t;

typedef struct {
    float fs;
    float gain_db[EQ_NUM_BANDS];
    /* CMSIS-DSP DF2T layout: 5 coeffs/stage = {b0, b1, b2, -a1, -a2} */
    float coeffs[EQ_NUM_BANDS * 5U];
    float state_l[EQ_NUM_BANDS * 2U];
    float state_r[EQ_NUM_BANDS * 2U];
#ifndef HOST_SIM
    arm_biquad_cascade_df2T_instance_f32 inst_l;
    arm_biquad_cascade_df2T_instance_f32 inst_r;
#endif
} biquad_eq_t;

extern const eq_band_spec_t k_eq_bands[EQ_NUM_BANDS];
extern const char *const k_eq_preset_names[EQ_PRESET_COUNT];

void  biquad_eq_init(biquad_eq_t *eq, float sample_rate_hz);
void  biquad_eq_reset_state(biquad_eq_t *eq);
void  biquad_eq_set_band_db(biquad_eq_t *eq, uint32_t band, float gain_db);
void  biquad_eq_apply_preset(biquad_eq_t *eq, eq_preset_t preset);
void  biquad_eq_process_stereo(biquad_eq_t *eq,
                               const float *in_l, const float *in_r,
                               float *out_l, float *out_r,
                               uint32_t block_size);
float biquad_eq_eval_mag_db(const biquad_eq_t *eq, float freq_hz);

#endif /* BIQUAD_EQ_H */
