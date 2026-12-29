#include "notch_engine.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef HOST_SIM
#include "host_rfft.h"
static inline uint32_t read_cycles(void) { return 0U; }
#else
#include "main.h"
static inline uint32_t read_cycles(void) { return DWT->CYCCNT; }
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Howling detection thresholds (Chapter 4 §4.3.1-4.3.2) */
#define HOWL_MIN_HZ             300.0f
#define HOWL_MAX_HZ             9500.0f
#define HOWL_PROM_DB            15.0f   /* Peak must exceed local median/mean by > 15 dB */
#define HOWL_ABS_DB             (-45.0f)/* Minimum absolute peak level */
#define HOWL_NARROW_DB          6.0f    /* Peak must exceed +-2 bin shoulders by > 6 dB */
#define HOWL_STREAK_FRAMES      6U      /* ~70 ms persistence (6 * 11.6 ms) */
#define HOWL_COOLDOWN_FRAMES    8U      /* ~93 ms settling after inserting a notch */
#define HOWL_MERGE_HZ           45.0f   /* Merge into existing slot if within +-45 Hz */

/* Display peak-hold for Pre-Notch curve (FFT runs every 256 samples = 11.61 ms) */
#define PEAK_HOLD_FRAMES        258U    /* ~3.0 s full hold before decay starts */
#define PEAK_DECAY_DB_PER_FRAME 0.0464f /* ~4.0 dB/s gentle decay */

const float k_notch_q_presets[3] = { 20.0f, 30.0f, 60.0f };
const char *const k_notch_peak_mode_names[NOTCH_PEAK_MODE_COUNT] = {
    "HOLD 3s (4 dB/s)",
    "INF HOLD",
    "INSTANT"
};

/* Exact Chapter 4 eq. (eq:notch) 5-coefficient 2nd-order IIR notch (matches scipy.signal.iirnotch) */
static void design_notch_slot(notch_slot_t *slot, float freq_hz, float q, float fs)
{
    if (freq_hz < 50.0f) freq_hz = 50.0f;
    if (freq_hz > fs * 0.48f) freq_hz = fs * 0.48f;
    if (q < 2.0f) q = 2.0f;

    double w0 = 2.0 * M_PI * (double)freq_hz / (double)fs;
    double bw = w0 / (double)q;
    double beta = tan(0.5 * bw);
    double b0 = 1.0 / (1.0 + beta);
    double cos_w0 = cos(w0);

    slot->freq_hz  = freq_hz;
    slot->q_factor = q;
    slot->b0 = (float)b0;
    slot->b1 = (float)(-2.0 * b0 * cos_w0);
    slot->b2 = (float)b0;
    slot->a1 = (float)(-2.0 * b0 * cos_w0);
    slot->a2 = (float)(2.0 * b0 - 1.0);
    slot->active = 1U;
}

static void compute_mag_spectrum(notch_engine_t *eng, const float *ring, float *mag_db)
{
    const uint32_t N = NOTCH_FFT_SIZE;
    const uint32_t mask = N - 1U;
    uint32_t start = eng->ring_wr;

    for (uint32_t i = 0; i < N; i++) {
        eng->fft_in[i] = ring[(start + i) & mask] * eng->win[i];
    }

#ifdef HOST_SIM
    host_rfft_packed(eng->fft_in, eng->fft_out, N, 0U);
#else
    arm_rfft_fast_f32(&eng->rfft, eng->fft_in, eng->fft_out, 0);
#endif

    const float inv_g = 1.0f / eng->coherent_gain;
    const float inv_g2 = inv_g * inv_g;

    float p0 = eng->fft_out[0] * eng->fft_out[0] * (inv_g2 * 0.25f);
    mag_db[0] = (p0 > 1e-10f) ? (10.0f * log10f(p0)) : NOTCH_MIN_DB;
    if (mag_db[0] < NOTCH_MIN_DB) mag_db[0] = NOTCH_MIN_DB;

    float pn = eng->fft_out[1] * eng->fft_out[1] * (inv_g2 * 0.25f);
    mag_db[N / 2U] = (pn > 1e-10f) ? (10.0f * log10f(pn)) : NOTCH_MIN_DB;
    if (mag_db[N / 2U] < NOTCH_MIN_DB) mag_db[N / 2U] = NOTCH_MIN_DB;

    for (uint32_t k = 1U; k < N / 2U; k++) {
        float re = eng->fft_out[2U * k];
        float im = eng->fft_out[2U * k + 1U];
        float p = (re * re + im * im) * inv_g2;
        float db = (p > 1e-10f) ? (10.0f * log10f(p)) : NOTCH_MIN_DB;
        if (db < NOTCH_MIN_DB) db = NOTCH_MIN_DB;
        mag_db[k] = db;
    }
}

static void update_in_peak_hold(notch_engine_t *eng)
{
    if (eng->peak_mode == NOTCH_PEAK_INSTANT) {
        memcpy(eng->in_peak_db, eng->in_mag_db, sizeof(eng->in_peak_db));
        return;
    }

    for (uint32_t k = 0; k < NOTCH_FFT_BINS; k++) {
        float cur = eng->in_mag_db[k];
        if (cur >= eng->in_peak_db[k]) {
            eng->in_peak_db[k] = cur;
            eng->in_peak_hold[k] = PEAK_HOLD_FRAMES;
        } else if (eng->peak_mode == NOTCH_PEAK_DECAY) {
            if (eng->in_peak_hold[k] > 0U) {
                eng->in_peak_hold[k]--;
            } else {
                float dec = eng->in_peak_db[k] - PEAK_DECAY_DB_PER_FRAME;
                eng->in_peak_db[k] = (dec > cur) ? dec : cur;
            }
        }
    }
}

/* Narrowband prominence + persistence howling detector on post-notch spectrum */
static void detect_howling(notch_engine_t *eng)
{
    if (!eng->nhs_en) {
        eng->cand_bin = -1;
        eng->cand_streak = 0U;
        return;
    }
    if (eng->cooldown_frames > 0U) {
        eng->cooldown_frames--;
        eng->cand_bin = -1;
        eng->cand_streak = 0U;
        return;
    }

    const float bin_hz = eng->fs / (float)NOTCH_FFT_SIZE;
    uint32_t k_min = (uint32_t)ceilf(HOWL_MIN_HZ / bin_hz);
    uint32_t k_max = (uint32_t)floorf(HOWL_MAX_HZ / bin_hz);
    if (k_min < 4U) k_min = 4U;
    if (k_max >= NOTCH_FFT_BINS - 4U) k_max = NOTCH_FFT_BINS - 5U;

    /* Find the most prominent narrowband peak */
    int32_t best_k = -1;
    float best_prom = HOWL_PROM_DB;
    const float *db = eng->out_mag_db;

    for (uint32_t k = k_min; k <= k_max; k++) {
        float v = db[k];
        if (v < HOWL_ABS_DB) continue;
        if (v < db[k - 1U] || v < db[k + 1U]) continue;

        /* Narrowband shoulder test (+-2 bins) */
        float shoulder = (db[k - 2U] > db[k + 2U]) ? db[k - 2U] : db[k + 2U];
        if (v - shoulder < HOWL_NARROW_DB) continue;

        /* Local background floor (average of bins [k-10..k-3] and [k+3..k+10]) */
        float bg_sum = 0.0f;
        uint32_t bg_cnt = 0U;
        uint32_t lo = (k > 10U) ? (k - 10U) : 1U;
        uint32_t hi = (k + 10U < NOTCH_FFT_BINS - 1U) ? (k + 10U) : (NOTCH_FFT_BINS - 2U);
        for (uint32_t j = lo; j <= hi; j++) {
            if (j + 2U >= k && j <= k + 2U) continue;
            bg_sum += db[j];
            bg_cnt++;
        }
        float bg = (bg_cnt > 0U) ? (bg_sum / (float)bg_cnt) : NOTCH_MIN_DB;
        float prom = v - bg;
        if (prom > best_prom) {
            best_prom = prom;
            best_k = (int32_t)k;
        }
    }

    if (best_k < 0) {
        eng->cand_bin = -1;
        eng->cand_streak = 0U;
        return;
    }

    if (eng->cand_bin >= 0 && abs(best_k - eng->cand_bin) <= 1) {
        eng->cand_streak++;
    } else {
        eng->cand_bin = best_k;
        eng->cand_streak = 1U;
    }

    if (eng->cand_streak >= HOWL_STREAK_FRAMES) {
        /* Chapter 7.2 parabolic interpolation in dB for sub-bin frequency lock */
        uint32_t bk = (uint32_t)best_k;
        float alpha = db[bk - 1U];
        float beta  = db[bk];
        float gamma = db[bk + 1U];
        float denom = alpha - 2.0f * beta + gamma;
        float delta = 0.0f;
        if (fabsf(denom) > 1e-6f) {
            delta = 0.5f * (alpha - gamma) / denom;
            if (delta > 0.5f) delta = 0.5f;
            if (delta < -0.5f) delta = -0.5f;
        }
        float f_est = ((float)bk + delta) * bin_hz;
        notch_engine_add_slot(eng, f_est);
        eng->cand_bin = -1;
        eng->cand_streak = 0U;
        eng->cooldown_frames = HOWL_COOLDOWN_FRAMES;
    }
}

/* ---------- Public API ---------- */

void notch_engine_init(notch_engine_t *eng, float sample_rate_hz)
{
    memset(eng, 0, sizeof(*eng));
    eng->fs = sample_rate_hz;
    eng->nhs_en = 1U;
    eng->loop_gain = 1.0f;
    eng->q_idx = 1U;
    eng->q_factor = k_notch_q_presets[eng->q_idx]; /* Q = 30 */
    eng->cand_bin = -1;

    double wsum = 0.0;
    const double two_pi_n = 2.0 * M_PI / (double)NOTCH_FFT_SIZE;
    for (uint32_t n = 0; n < NOTCH_FFT_SIZE; n++) {
        double w = 0.5 * (1.0 - cos(two_pi_n * (double)n));
        eng->win[n] = (float)w;
        wsum += w;
    }
    eng->coherent_gain = (float)(wsum * 0.5);

    for (uint32_t k = 0; k < NOTCH_FFT_BINS; k++) {
        eng->in_mag_db[k]    = NOTCH_MIN_DB;
        eng->in_peak_db[k]   = NOTCH_MIN_DB;
        eng->in_peak_hold[k] = 0U;
        eng->out_mag_db[k]   = NOTCH_MIN_DB;
    }
    eng->peak_mode = NOTCH_PEAK_DECAY;

#ifndef HOST_SIM
    arm_rfft_fast_init_f32(&eng->rfft, NOTCH_FFT_SIZE);
#endif
}

void notch_engine_set_nhs(notch_engine_t *eng, uint8_t enable)
{
    eng->nhs_en = enable ? 1U : 0U;
    eng->cand_bin = -1;
    eng->cand_streak = 0U;
}

void notch_engine_set_gain(notch_engine_t *eng, float gain)
{
    if (gain < 0.1f)  gain = 0.1f;
    if (gain > 16.0f) gain = 16.0f;
    eng->loop_gain = gain;
}

void notch_engine_set_q(notch_engine_t *eng, float q)
{
    if (q < 5.0f)   q = 5.0f;
    if (q > 120.0f) q = 120.0f;
    eng->q_factor = q;
    for (uint32_t i = 0; i < NOTCH_MAX_SLOTS; i++) {
        if (eng->slots[i].active) {
            design_notch_slot(&eng->slots[i], eng->slots[i].freq_hz, eng->q_factor, eng->fs);
        }
    }
}

void notch_engine_cycle_q(notch_engine_t *eng)
{
    eng->q_idx = (uint8_t)((eng->q_idx + 1U) % 3U);
    notch_engine_set_q(eng, k_notch_q_presets[eng->q_idx]);
}

void notch_engine_set_peak_mode(notch_engine_t *eng, notch_peak_mode_t mode)
{
    if (mode >= NOTCH_PEAK_MODE_COUNT) mode = NOTCH_PEAK_DECAY;
    eng->peak_mode = mode;
    if (mode == NOTCH_PEAK_INSTANT) {
        memcpy(eng->in_peak_db, eng->in_mag_db, sizeof(eng->in_peak_db));
    }
}

void notch_engine_cycle_peak_mode(notch_engine_t *eng)
{
    notch_peak_mode_t next = (notch_peak_mode_t)((eng->peak_mode + 1U) % NOTCH_PEAK_MODE_COUNT);
    notch_engine_set_peak_mode(eng, next);
}

void notch_engine_reset_peak_hold(notch_engine_t *eng)
{
    for (uint32_t k = 0; k < NOTCH_FFT_BINS; k++) {
        eng->in_peak_db[k]   = eng->in_mag_db[k];
        eng->in_peak_hold[k] = 0U;
    }
}

void notch_engine_clear_slots(notch_engine_t *eng)
{
    memset(eng->slots, 0, sizeof(eng->slots));
    eng->num_active = 0U;
    eng->next_evict = 0U;
    eng->cand_bin = -1;
    eng->cand_streak = 0U;
    eng->cooldown_frames = 0U;
    notch_engine_reset_peak_hold(eng);
}

int32_t notch_engine_add_slot(notch_engine_t *eng, float freq_hz)
{
    /* If close to an already-locked notch, refine its center frequency in place */
    for (uint32_t i = 0; i < NOTCH_MAX_SLOTS; i++) {
        if (eng->slots[i].active && fabsf(eng->slots[i].freq_hz - freq_hz) <= HOWL_MERGE_HZ) {
            design_notch_slot(&eng->slots[i], freq_hz, eng->q_factor, eng->fs);
            return (int32_t)i;
        }
    }

    /* Otherwise allocate first free slot, or round-robin evict oldest */
    uint32_t idx = eng->next_evict;
    for (uint32_t i = 0; i < NOTCH_MAX_SLOTS; i++) {
        if (!eng->slots[i].active) {
            idx = i;
            break;
        }
    }

    eng->slots[idx].s1 = 0.0f;
    eng->slots[idx].s2 = 0.0f;
    design_notch_slot(&eng->slots[idx], freq_hz, eng->q_factor, eng->fs);
    if (eng->num_active < NOTCH_MAX_SLOTS) {
        eng->num_active++;
    } else {
        eng->next_evict = (idx + 1U) % NOTCH_MAX_SLOTS;
    }
    return (int32_t)idx;
}

void notch_engine_process_block(notch_engine_t *eng,
                                const float *in_blk,
                                float *out_blk)
{
    uint32_t t0 = read_cycles();
    const float gain = eng->loop_gain;
    const uint32_t mask = NOTCH_FFT_SIZE - 1U;

    /* 1. Apply loop gain + cascaded DF2T notch biquad slots */
    for (uint32_t i = 0; i < NOTCH_BLOCK_SIZE; i++) {
        float x = in_blk[i] * gain;
        eng->in_ring[eng->ring_wr] = x;

        float y = x;
        if (eng->nhs_en) {
            for (uint32_t s = 0; s < NOTCH_MAX_SLOTS; s++) {
                notch_slot_t *sl = &eng->slots[s];
                if (!sl->active) continue;
                float yn = sl->b0 * y + sl->s1;
                sl->s1   = sl->b1 * y - sl->a1 * yn + sl->s2;
                sl->s2   = sl->b2 * y - sl->a2 * yn;
                y = yn;
            }
        }

        eng->out_ring[eng->ring_wr] = y;
        eng->ring_wr = (eng->ring_wr + 1U) & mask;
        out_blk[i] = y;
    }

    /* 2. Run 512-pt FFT spectrum + howling detector every 2 blocks (256 samples = 11.6 ms) */
    eng->hop_cnt++;
    if ((eng->hop_cnt & 1U) == 0U) {
        compute_mag_spectrum(eng, eng->in_ring, eng->in_mag_db);
        update_in_peak_hold(eng);
        compute_mag_spectrum(eng, eng->out_ring, eng->out_mag_db);
        detect_howling(eng);
    }

    eng->last_dsp_cycles = read_cycles() - t0;
}
