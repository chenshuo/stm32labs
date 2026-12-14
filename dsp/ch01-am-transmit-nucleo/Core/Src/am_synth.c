#include "am_synth.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* MW frequencies aligned to both 9 kHz (Asia/Europe) and 10 kHz (Americas) grids (plus 600 kHz US) */
const uint32_t am_carrier_freqs_hz[AM_NUM_CARRIERS] = {
    540000U, 630000U, 720000U, 810000U, 900000U, 600000U
};

static const char *const k_mode_names[AM_MODE_COUNT] = {
    "Ode to Joy (MW Melody)",
    "Mary Had a Little Lamb",
    "1 kHz Sine Modulation",
    "Unmodulated Carrier"
};

/* C5-G5 octave pitches (523-784 Hz) for clear projection on small AM radio speakers */
#define NOTE_REST   0.0f
#define NOTE_C5     523.25f
#define NOTE_D5     587.33f
#define NOTE_E5     659.25f
#define NOTE_F5     698.46f
#define NOTE_G5     783.99f

typedef struct {
    float freq_hz;
    uint16_t dur_ms;
} am_note_t;

/* Beethoven: Ode to Joy (8-bar theme at ~120 BPM; Q=500ms, E=250ms, Q.=750ms, H=1000ms) */
static const am_note_t k_ode_to_joy[] = {
    { NOTE_E5, 500U }, { NOTE_E5, 500U }, { NOTE_F5, 500U }, { NOTE_G5, 500U },
    { NOTE_G5, 500U }, { NOTE_F5, 500U }, { NOTE_E5, 500U }, { NOTE_D5, 500U },
    { NOTE_C5, 500U }, { NOTE_C5, 500U }, { NOTE_D5, 500U }, { NOTE_E5, 500U },
    { NOTE_E5, 750U }, { NOTE_D5, 250U }, { NOTE_D5, 1000U },

    { NOTE_E5, 500U }, { NOTE_E5, 500U }, { NOTE_F5, 500U }, { NOTE_G5, 500U },
    { NOTE_G5, 500U }, { NOTE_F5, 500U }, { NOTE_E5, 500U }, { NOTE_D5, 500U },
    { NOTE_C5, 500U }, { NOTE_C5, 500U }, { NOTE_D5, 500U }, { NOTE_E5, 500U },
    { NOTE_D5, 750U }, { NOTE_C5, 250U }, { NOTE_C5, 1000U }
};

/* Mary Had a Little Lamb (~130 BPM; Q=460ms, H=920ms, W=1840ms) */
static const am_note_t k_mary_lamb[] = {
    { NOTE_E5, 460U }, { NOTE_D5, 460U }, { NOTE_C5, 460U }, { NOTE_D5, 460U },
    { NOTE_E5, 460U }, { NOTE_E5, 460U }, { NOTE_E5, 920U },
    { NOTE_D5, 460U }, { NOTE_D5, 460U }, { NOTE_D5, 920U },
    { NOTE_E5, 460U }, { NOTE_G5, 460U }, { NOTE_G5, 920U },

    { NOTE_E5, 460U }, { NOTE_D5, 460U }, { NOTE_C5, 460U }, { NOTE_D5, 460U },
    { NOTE_E5, 460U }, { NOTE_E5, 460U }, { NOTE_E5, 460U }, { NOTE_E5, 460U },
    { NOTE_D5, 460U }, { NOTE_D5, 460U }, { NOTE_E5, 460U }, { NOTE_D5, 460U },
    { NOTE_C5, 1840U }
};

static inline int32_t clamp12(int32_t code)
{
    if (code < 0) return 0;
    if (code > 4095) return 4095;
    return code;
}

static void gordon_smith_renorm(float *px, float *py, float e, float q_target)
{
    float x = *px;
    float y = *py;
    float q = x * x + y * y - e * x * y;
    if (q > 1e-12f) {
        float inv = sqrtf(q_target / q);
        *px = x * inv;
        *py = y * inv;
    } else {
        *px = 1.0f;
        *py = e * 0.5f;
    }
}

static void config_audio_osc(am_synth_t *s, float freq_hz)
{
    if (freq_hz <= 0.0f) {
        s->m_active = 0U;
        s->m_e = 0.0f;
        s->m_x = 0.0f;
        s->m_y = 0.0f;
        s->m_q_target = 0.0f;
        return;
    }

    double w = 2.0 * M_PI * (double)freq_hz / (double)AM_AUDIO_FS;
    double e = 2.0 * sin(w * 0.5);
    s->m_e = (float)e;
    s->m_x = 1.0f;
    s->m_y = (float)(e * 0.5);
    s->m_q_target = (float)(1.0 - 0.25 * e * e);
    s->m_active = 1U;
}

static void load_note(am_synth_t *s, const am_note_t *score, uint32_t count, uint32_t idx)
{
    if (idx >= count) {
        idx = 0U;
    }
    const am_note_t *n = &score[idx];
    uint32_t len = ((uint32_t)n->dur_ms * (uint32_t)AM_AUDIO_FS) / 1000U;
    if (len < 64U) {
        len = 64U;
    }

    s->note_idx = idx;
    s->note_pos = 0U;
    s->note_len = len;
    s->release_start = (len * 85U) / 100U;
    s->env = 1.0f;
    s->note_change_seq++;
    config_audio_osc(s, n->freq_hz);
}

static void reset_sequencer(am_synth_t *s)
{
    s->sub_rem = 0U;
    s->cur_audio = 0.0f;
    s->note_idx = 0U;
    s->note_pos = 0U;

    if (s->mode == AM_MODE_ODE_TO_JOY) {
        load_note(s, k_ode_to_joy, (uint32_t)(sizeof(k_ode_to_joy) / sizeof(k_ode_to_joy[0])), 0U);
    } else if (s->mode == AM_MODE_MARY_LAMB) {
        load_note(s, k_mary_lamb, (uint32_t)(sizeof(k_mary_lamb) / sizeof(k_mary_lamb[0])), 0U);
    } else if (s->mode == AM_MODE_TONE_1KHZ) {
        config_audio_osc(s, 1000.0f);
        s->env = 1.0f;
    } else {
        config_audio_osc(s, 0.0f);
        s->env = 0.0f;
    }
}

static float step_audio_sample(am_synth_t *s)
{
    if (s->mode == AM_MODE_CARRIER_ONLY) {
        return 0.0f;
    }

    if (s->mode == AM_MODE_TONE_1KHZ) {
        float x = s->m_x;
        float y = s->m_y;
        float e = s->m_e;
        float out = x;
        x -= e * y;
        y += e * x;
        s->m_x = x;
        s->m_y = y;
        return out;
    }

    const am_note_t *score = (s->mode == AM_MODE_MARY_LAMB) ? k_mary_lamb : k_ode_to_joy;
    uint32_t score_len = (s->mode == AM_MODE_MARY_LAMB)
                             ? (uint32_t)(sizeof(k_mary_lamb) / sizeof(k_mary_lamb[0]))
                             : (uint32_t)(sizeof(k_ode_to_joy) / sizeof(k_ode_to_joy[0]));

    if (s->note_pos >= s->note_len) {
        uint32_t next_idx = s->note_idx + 1U;
        if (next_idx >= score_len) {
            next_idx = 0U;
        }
        load_note(s, score, score_len, next_idx);
    }

    float out = 0.0f;
    if (s->m_active) {
        float ramp = 1.0f;
        if (s->note_pos < s->attack_steps) {
            ramp = (float)(s->note_pos + 1U) / (float)s->attack_steps;
        }

        out = ramp * s->env * s->m_x;

        /* Advance audio oscillator */
        float x = s->m_x;
        float y = s->m_y;
        float e = s->m_e;
        x -= e * y;
        y += e * x;
        s->m_x = x;
        s->m_y = y;
    }

    /* Advance 1st-order exponential envelope decay / note-gap release */
    if (s->note_pos >= s->release_start) {
        s->env *= s->release_alpha;
    } else {
        s->env *= s->decay_alpha;
    }
    s->note_pos++;

    return out;
}

void am_synth_init(am_synth_t *s, uint32_t carrier_hz, am_mode_t mode, float mod_depth)
{
    memset(s, 0, sizeof(*s));

    /* 5 ms linear attack + tau=0.28 s decay + tau=0.012 s note-end release @ 62.5 kHz */
    s->attack_steps = (uint32_t)((5.0 * (double)AM_AUDIO_FS) / 1000.0);
    s->decay_alpha = (float)exp(-1.0 / (0.28 * (double)AM_AUDIO_FS));
    s->release_alpha = (float)exp(-1.0 / (0.012 * (double)AM_AUDIO_FS));

    am_synth_set_mod_depth(s, mod_depth);
    am_synth_set_carrier(s, carrier_hz);
    am_synth_set_mode(s, mode);
}

void am_synth_set_carrier(am_synth_t *s, uint32_t carrier_hz)
{
    double w = 2.0 * M_PI * (double)carrier_hz / (double)AM_RF_FS;
    double e = 2.0 * sin(w * 0.5);

    s->carrier_hz = carrier_hz;
    s->c_e = (float)e;
    s->c_x = 1.0f;
    s->c_y = (float)(e * 0.5);
    s->c_q_target = (float)(1.0 - 0.25 * e * e);
}

void am_synth_set_mode(am_synth_t *s, am_mode_t mode)
{
    if ((uint32_t)mode >= AM_MODE_COUNT) {
        mode = AM_MODE_ODE_TO_JOY;
    }
    s->mode = mode;
    reset_sequencer(s);
}

void am_synth_set_mod_depth(am_synth_t *s, float mod_depth)
{
    if (mod_depth < 0.0f) mod_depth = 0.0f;
    if (mod_depth > 1.0f) mod_depth = 1.0f;
    s->mod_depth = mod_depth;
}

void am_synth_set_mute(am_synth_t *s, uint8_t mute)
{
    s->rf_mute = mute ? 1U : 0U;
}

void am_synth_fill_dual(am_synth_t *s, uint32_t *dst, uint32_t rf_samples)
{
    const float ce = s->c_e;
    float cx = s->c_x;
    float cy = s->c_y;
    const float rf_scale = AM_RF_AMP_MAX / (1.0f + s->mod_depth);
    const float mod_depth = s->mod_depth;
    const uint8_t mute = s->rf_mute;

    uint32_t pos = 0U;
    while (pos < rf_samples) {
        if (s->sub_rem == 0U) {
            s->cur_audio = step_audio_sample(s);
            s->sub_rem = AM_AUDIO_DIV;
        }

        uint32_t chunk = rf_samples - pos;
        if (chunk > s->sub_rem) {
            chunk = s->sub_rem;
        }

        float audio = s->cur_audio;
        float rf_amp = mute ? 0.0f : (rf_scale * (1.0f + mod_depth * audio));
        int32_t ch2_code = clamp12((int32_t)(2048.5f + AM_AUD_AMP_MAX * audio));
        uint32_t ch2_hi = ((uint32_t)ch2_code) << 16;

        uint32_t *out = &dst[pos];
        for (uint32_t i = 0U; i < chunk; i++) {
            int32_t ch1_code = clamp12((int32_t)(2048.5f + rf_amp * cx));
            out[i] = ch2_hi | (uint32_t)ch1_code;

            cx -= ce * cy;
            cy += ce * cx;
        }

        pos += chunk;
        s->sub_rem -= chunk;
    }

    /* Project oscillator states back onto their exact invariant ellipses */
    gordon_smith_renorm(&cx, &cy, ce, s->c_q_target);
    s->c_x = cx;
    s->c_y = cy;

    if (s->m_active) {
        gordon_smith_renorm(&s->m_x, &s->m_y, s->m_e, s->m_q_target);
    }
}

const char *am_mode_name(am_mode_t mode)
{
    if ((uint32_t)mode >= AM_MODE_COUNT) {
        return k_mode_names[0];
    }
    return k_mode_names[mode];
}
