#include "pitch_engine.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef HOST_SIM
#include "main.h"
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Dual-read-pointer grain geometry (@ 32 kHz) */
#define GRAIN_LEN           1024.0f     /* 32.0 ms grain */
#define BASE_DELAY          264.0f      /* Strictly >= WSOLA_MAX_DELTA + 4 (causal safety margin) */
#define WSOLA_MAX_DELTA     240         /* +-7.5 ms search (covers pitch down to ~133 Hz) */
#define WSOLA_CORR_LEN      128         /* 4.0 ms correlation template */
#define WSOLA_SEARCH_STEP   2           /* 2-sample search step (fast & accurate) */
#define WSOLA_CORR_STEP     2           /* 64 MACs per candidate */

const char *const k_pitch_mode_names[PITCH_MODE_COUNT] = {
    "Bypass (Dry + YIN)",
    "Manual Pitch Shift",
    "Chromatic Auto-Tune",
    "Harmony (50% Dry + Shift)"
};

const char *const k_pitch_mode_short[PITCH_MODE_COUNT] = {
    "BYPASS", "SHIFT", "ATUNE", "HARM"
};

static const char *const k_note_names[12] = {
    "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
};

static inline uint32_t read_cycles(void)
{
#ifdef HOST_SIM
    return 0U;
#else
    return DWT->CYCCNT;
#endif
}

/* 4-point Catmull-Rom cubic fractional delay read from circular ring buffer */
static inline float ring_read_cubic(const float *ring, uint32_t wr, float delay)
{
    if (delay < 2.0f) delay = 2.0f;
    if (delay > (float)(PITCH_RING_LEN - 4U)) delay = (float)(PITCH_RING_LEN - 4U);

    int32_t di = (int32_t)delay;
    float f = delay - (float)di;

    /* Pos = wr - 1 - delay; fractional part f moves further into the past */
    uint32_t i0 = (wr - 1U - (uint32_t)di + 1U) & PITCH_RING_MASK;
    uint32_t i1 = (wr - 1U - (uint32_t)di)      & PITCH_RING_MASK;
    uint32_t i2 = (wr - 1U - (uint32_t)di - 1U) & PITCH_RING_MASK;
    uint32_t i3 = (wr - 1U - (uint32_t)di - 2U) & PITCH_RING_MASK;

    float y0 = ring[i0];
    float y1 = ring[i1];
    float y2 = ring[i2];
    float y3 = ring[i3];

    float c0 = y1;
    float c1 = 0.5f * (y2 - y0);
    float c2 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
    float c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);

    return ((c3 * f + c2) * f + c1) * f + c0;
}

/*
 * Find WSOLA delay offset delta in [-WSOLA_MAX_DELTA, +WSOLA_MAX_DELTA] so that
 * the resetting read head (at nominal delay d_nom + delta) is maximally in-phase
 * with the currently active read head (at delay d_ref).
 */
static float find_wsola_offset(const float *ring, uint32_t wr, float d_nom, float d_ref)
{
    int32_t ref_d = (int32_t)(d_ref + 0.5f);
    int32_t nom_d = (int32_t)(d_nom + 0.5f);

    float ref_energy = 0.0f;
    for (int32_t k = 0; k < WSOLA_CORR_LEN; k += WSOLA_CORR_STEP) {
        float s = ring[(wr - 1U - (uint32_t)(ref_d + k)) & PITCH_RING_MASK];
        ref_energy += s * s;
    }
    if (ref_energy < 1e-6f) {
        return 0.0f;
    }

    int32_t best_delta = 0;
    float best_score = -1e30f;

    for (int32_t delta = -WSOLA_MAX_DELTA; delta <= WSOLA_MAX_DELTA; delta += WSOLA_SEARCH_STEP) {
        int32_t cand_d = nom_d + delta;
        if (cand_d < 4 || cand_d + WSOLA_CORR_LEN >= (int32_t)PITCH_RING_LEN - 4) {
            continue;
        }
        float dot = 0.0f;
        float cand_energy = 0.0f;
        for (int32_t k = 0; k < WSOLA_CORR_LEN; k += WSOLA_CORR_STEP) {
            float a = ring[(wr - 1U - (uint32_t)(ref_d + k)) & PITCH_RING_MASK];
            float b = ring[(wr - 1U - (uint32_t)(cand_d + k)) & PITCH_RING_MASK];
            dot += a * b;
            cand_energy += b * b;
        }
        /* Normalized cross-correlation score */
        float denom = sqrtf(ref_energy * cand_energy + 1e-9f);
        float score = dot / denom;
        if (score > best_score) {
            best_score = score;
            best_delta = delta;
        }
    }

    return (float)best_delta;
}

static void midi_to_note_str(float midi_f, char out_name[8], int32_t *out_cents)
{
    if (midi_f < 20.0f || midi_f > 115.0f) {
        strcpy(out_name, "--");
        if (out_cents) *out_cents = 0;
        return;
    }
    int32_t midi = (int32_t)lroundf(midi_f);
    int32_t cents = (int32_t)lroundf((midi_f - (float)midi) * 100.0f);
    if (cents > 50) cents = 50;
    if (cents < -50) cents = -50;
    int32_t note_idx = ((midi % 12) + 12) % 12;
    int32_t octave = (midi / 12) - 1;
    if (octave < -1) octave = -1;
    if (octave > 9) octave = 9;
    snprintf(out_name, 8, "%s%d", k_note_names[note_idx], (int)octave);
    if (out_cents) *out_cents = cents;
}

/*
 * Chapter 10 §10.5 YIN pitch detector on the 2x-decimated (16 kHz) circular buffer.
 * Computes difference function d(tau), CMNDF d'(tau), absolute-threshold valley
 * selection, and 3-point parabolic interpolation for fractional lag accuracy.
 */
static void run_yin_detector(pitch_engine_t *eng)
{
    static float x[PITCH_YIN_W + PITCH_YIN_MAX_TAU + 2U];
    const uint32_t total = PITCH_YIN_W + PITCH_YIN_MAX_TAU;
    const uint32_t mask = PITCH_YIN_BUF_LEN - 1U;
    uint32_t start = (eng->yin_wr - total) & mask;

    float rms_acc = 0.0f;
    for (uint32_t i = 0; i < total; i++) {
        float s = eng->yin_ring[(start + i) & mask];
        x[i] = s;
        if (i < PITCH_YIN_W) {
            rms_acc += s * s;
        }
    }

    float rms = sqrtf(rms_acc / (float)PITCH_YIN_W);
    eng->yin_cmndf[0] = 1.0f;

    /* Silence / unvoiced gate (~ -42 dBFS) */
    if (rms < 0.008f) {
        for (uint32_t tau = 1U; tau <= PITCH_YIN_MAX_TAU; tau++) {
            eng->yin_cmndf[tau] = 1.0f;
        }
        eng->has_pitch = 0U;
        eng->in_f0_hz = 0.0f;
        eng->out_f0_hz = 0.0f;
        eng->in_midi = 0.0f;
        eng->out_midi = 0.0f;
        eng->in_cents = 0;
        eng->auto_cents = 0;
        eng->yin_best_tau = 0U;
        eng->yin_best_val = 1.0f;
        strcpy(eng->in_note, "--");
        strcpy(eng->out_note, "--");
        return;
    }

    /* Compute d(tau) and CMNDF d'(tau) */
    float running_sum = 0.0f;
    for (uint32_t tau = 1U; tau <= PITCH_YIN_MAX_TAU; tau++) {
        float diff_sum = 0.0f;
        for (uint32_t j = 0; j < PITCH_YIN_W; j++) {
            float d = x[j] - x[j + tau];
            diff_sum += d * d;
        }
        running_sum += diff_sum;
        if (running_sum > 1e-12f) {
            eng->yin_cmndf[tau] = diff_sum * ((float)tau / running_sum);
        } else {
            eng->yin_cmndf[tau] = 1.0f;
        }
    }

    /* Step 4: Find first local minimum below PITCH_YIN_THRESH */
    uint32_t best_tau = 0U;
    for (uint32_t tau = PITCH_YIN_MIN_TAU; tau < PITCH_YIN_MAX_TAU; tau++) {
        if (eng->yin_cmndf[tau] < PITCH_YIN_THRESH) {
            while (tau + 1U < PITCH_YIN_MAX_TAU &&
                   eng->yin_cmndf[tau + 1U] < eng->yin_cmndf[tau]) {
                tau++;
            }
            best_tau = tau;
            break;
        }
    }

    /* Soft fallback if voiced harmonic signal hovers just above 0.15 (< 0.25) */
    if (best_tau == 0U) {
        float min_v = 0.25f;
        for (uint32_t tau = PITCH_YIN_MIN_TAU; tau < PITCH_YIN_MAX_TAU; tau++) {
            if (eng->yin_cmndf[tau] < min_v &&
                eng->yin_cmndf[tau] <= eng->yin_cmndf[tau - 1U] &&
                eng->yin_cmndf[tau] <= eng->yin_cmndf[tau + 1U]) {
                min_v = eng->yin_cmndf[tau];
                best_tau = tau;
            }
        }
    }

    if (best_tau == 0U) {
        eng->has_pitch = 0U;
        eng->in_f0_hz = 0.0f;
        eng->out_f0_hz = 0.0f;
        eng->in_midi = 0.0f;
        eng->out_midi = 0.0f;
        eng->in_cents = 0;
        eng->yin_best_tau = 0U;
        eng->yin_best_val = 1.0f;
        strcpy(eng->in_note, "--");
        strcpy(eng->out_note, "--");
        return;
    }

    /* Step 5: 3-point parabolic interpolation around best_tau */
    float better_tau = (float)best_tau;
    if (best_tau > 1U && best_tau < PITCH_YIN_MAX_TAU) {
        float s0 = eng->yin_cmndf[best_tau - 1U];
        float s1 = eng->yin_cmndf[best_tau];
        float s2 = eng->yin_cmndf[best_tau + 1U];
        float denom = 2.0f * (s0 - 2.0f * s1 + s2);
        if (fabsf(denom) > 1e-9f) {
            float delta = (s0 - s2) / denom;
            if (delta > 0.5f) delta = 0.5f;
            if (delta < -0.5f) delta = -0.5f;
            better_tau += delta;
        }
    }

    const float fs_yin = eng->fs / (float)PITCH_YIN_DECIM;
    float f0 = fs_yin / better_tau;
    float midi_f = 69.0f + 12.0f * log2f(f0 / 440.0f);

    eng->has_pitch = 1U;
    eng->yin_best_tau = best_tau;
    eng->yin_best_val = eng->yin_cmndf[best_tau];
    eng->in_f0_hz = f0;
    eng->in_midi = midi_f;
    midi_to_note_str(midi_f, eng->in_note, &eng->in_cents);
}

/* ---------- Public API ---------- */

void pitch_engine_init(pitch_engine_t *eng, float sample_rate_hz)
{
    memset(eng, 0, sizeof(*eng));
    eng->fs = sample_rate_hz;
    eng->mode = PITCH_MODE_SHIFT;
    eng->semitones = 4;             /* Default +4 semitones (audible major third) */
    eng->use_wsola = 1U;
    eng->cur_ratio = powf(2.0f, (float)eng->semitones / 12.0f);
    eng->target_ratio = eng->cur_ratio;

    for (uint32_t tau = 0; tau <= PITCH_YIN_MAX_TAU; tau++) {
        eng->yin_cmndf[tau] = 1.0f;
    }
    strcpy(eng->in_note, "--");
    strcpy(eng->out_note, "--");
}

void pitch_engine_set_mode(pitch_engine_t *eng, pitch_mode_t mode)
{
    if (mode >= PITCH_MODE_COUNT) mode = PITCH_MODE_BYPASS;
    eng->mode = mode;
    if (mode == PITCH_MODE_BYPASS) {
        eng->target_ratio = 1.0f;
    } else if (mode == PITCH_MODE_SHIFT || mode == PITCH_MODE_HARMONY) {
        eng->target_ratio = powf(2.0f, (float)eng->semitones / 12.0f);
    }
}

void pitch_engine_set_semitones(pitch_engine_t *eng, int32_t semitones)
{
    if (semitones < -12) semitones = -12;
    if (semitones > 12)  semitones = 12;
    eng->semitones = semitones;
    if (eng->mode == PITCH_MODE_SHIFT || eng->mode == PITCH_MODE_HARMONY) {
        eng->target_ratio = powf(2.0f, (float)eng->semitones / 12.0f);
    }
}

void pitch_engine_set_wsola(pitch_engine_t *eng, uint8_t enable)
{
    eng->use_wsola = enable ? 1U : 0U;
    if (!eng->use_wsola) {
        eng->off_a = 0.0f;
        eng->off_b = 0.0f;
    }
}

void pitch_engine_process_block(pitch_engine_t *eng,
                                const float *in_blk,
                                float *out_blk)
{
    uint32_t t0 = read_cycles();

    /* 1. Feed 2x decimated buffer (2-sample average anti-alias) for YIN */
    const uint32_t yin_mask = PITCH_YIN_BUF_LEN - 1U;
    for (uint32_t i = 0; i < PITCH_BLOCK_SIZE; i += PITCH_YIN_DECIM) {
        float avg = 0.5f * (in_blk[i] + in_blk[i + 1U]);
        eng->yin_ring[eng->yin_wr] = avg;
        eng->yin_wr = (eng->yin_wr + 1U) & yin_mask;
    }

    /* 2. Run YIN every 2 blocks (16 ms = 62.5 Hz pitch update rate) */
    eng->hop_count++;
    if ((eng->hop_count & 1U) == 0U) {
        uint8_t prev_voiced = eng->has_pitch;
        run_yin_detector(eng);

        if (eng->mode == PITCH_MODE_AUTOTUNE) {
            if (eng->has_pitch) {
                float target_midi = roundf(eng->in_midi);
                float delta_semi = target_midi - eng->in_midi;
                eng->target_ratio = powf(2.0f, delta_semi / 12.0f);
                eng->auto_cents = (int32_t)lroundf(delta_semi * 100.0f);
                if (!prev_voiced) {
                    eng->cur_ratio = eng->target_ratio;
                }
            } else {
                eng->target_ratio = 1.0f;
                eng->auto_cents = 0;
            }
        } else if (eng->mode == PITCH_MODE_BYPASS) {
            eng->target_ratio = 1.0f;
            eng->auto_cents = 0;
        } else {
            eng->target_ratio = powf(2.0f, (float)eng->semitones / 12.0f);
            eng->auto_cents = eng->semitones * 100;
        }

        /* Compute effective output pitch for readout & rolling history */
        if (eng->has_pitch) {
            float eff_ratio = (eng->mode == PITCH_MODE_BYPASS) ? 1.0f : eng->cur_ratio;
            eng->out_f0_hz = eng->in_f0_hz * eff_ratio;
            eng->out_midi = 69.0f + 12.0f * log2f(eng->out_f0_hz / 440.0f);
            midi_to_note_str(eng->out_midi, eng->out_note, NULL);
        } else {
            eng->out_f0_hz = 0.0f;
            eng->out_midi = 0.0f;
            strcpy(eng->out_note, "--");
        }

        eng->hist_in_midi[eng->hist_wr]  = eng->has_pitch ? eng->in_midi  : 0.0f;
        eng->hist_out_midi[eng->hist_wr] = eng->has_pitch ? eng->out_midi : 0.0f;
        eng->hist_wr = (eng->hist_wr + 1U) % PITCH_HIST_LEN;
    }

    /* 3. Dual-read-pointer ring-buffer pitch shifter (Fairbanks OLA / WSOLA) */
    const float inv_grain = 1.0f / GRAIN_LEN;
    const float smooth_alpha = 0.0025f; /* ~12.5 ms slew for click-free ratio changes */

    for (uint32_t i = 0; i < PITCH_BLOCK_SIZE; i++) {
        float x = in_blk[i];
        eng->ring[eng->ring_wr] = x;
        eng->ring_wr = (eng->ring_wr + 1U) & PITCH_RING_MASK;

        eng->cur_ratio += smooth_alpha * (eng->target_ratio - eng->cur_ratio);
        float r = eng->cur_ratio;

        float prev_a = eng->phase_a;
        float prev_b = prev_a + 0.5f;
        if (prev_b >= 1.0f) prev_b -= 1.0f;

        float inc = (1.0f - r) * inv_grain;
        float pa = prev_a + inc;
        uint8_t wrapped_a = 0U;
        if (pa >= 1.0f) {
            pa -= 1.0f;
            wrapped_a = 1U;
        } else if (pa < 0.0f) {
            pa += 1.0f;
            wrapped_a = 1U;
        }

        float pb = pa + 0.5f;
        uint8_t wrapped_b = 0U;
        if (pb >= 1.0f) {
            pb -= 1.0f;
        }
        /* Detect head B crossing 0/1 (when prev_a crossed 0.5) */
        if ((inc > 0.0f && prev_a < 0.5f && pa >= 0.5f) ||
            (inc < 0.0f && prev_a >= 0.5f && pa < 0.5f)) {
            wrapped_b = 1U;
        }

        if (wrapped_a) {
            if (eng->use_wsola) {
                float d_nom = BASE_DELAY + pa * GRAIN_LEN;
                float d_ref = BASE_DELAY + pb * GRAIN_LEN + eng->off_b;
                eng->off_a = find_wsola_offset(eng->ring, eng->ring_wr, d_nom, d_ref);
            } else {
                eng->off_a = 0.0f;
            }
        }
        if (wrapped_b) {
            if (eng->use_wsola) {
                float d_nom = BASE_DELAY + pb * GRAIN_LEN;
                float d_ref = BASE_DELAY + pa * GRAIN_LEN + eng->off_a;
                eng->off_b = find_wsola_offset(eng->ring, eng->ring_wr, d_nom, d_ref);
            } else {
                eng->off_b = 0.0f;
            }
        }

        eng->phase_a = pa;

        float y;
        if (eng->mode == PITCH_MODE_BYPASS) {
            y = x;
        } else {
            float d_a = BASE_DELAY + pa * GRAIN_LEN + eng->off_a;
            float d_b = BASE_DELAY + pb * GRAIN_LEN + eng->off_b;

            float sa = ring_read_cubic(eng->ring, eng->ring_wr, d_a);
            float sb = ring_read_cubic(eng->ring, eng->ring_wr, d_b);

            /* Exact constant-gain Hann crossfade: sin^2(pi*pa) + cos^2(pi*pa) == 1 */
            float s_ang = sinf((float)M_PI * pa);
            float w_a = s_ang * s_ang;
            float w_b = 1.0f - w_a;
            float wet = w_a * sa + w_b * sb;

            if (eng->mode == PITCH_MODE_HARMONY) {
                /* Mix dry (delay-matched to ~midpoint) + shifted wet */
                float dry = ring_read_cubic(eng->ring, eng->ring_wr, BASE_DELAY + 0.5f * GRAIN_LEN);
                y = 0.55f * dry + 0.55f * wet;
            } else {
                y = wet;
            }
        }

        out_blk[i] = y;
    }

    eng->last_dsp_cycles = read_cycles() - t0;
}
