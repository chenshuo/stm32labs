#include "bode_engine.h"

#include <math.h>
#include <string.h>

#define BODE_PI             3.14159265358979323846
#define BODE_MIN_SETTLE_SMP 1024U   /* >= 21.3 ms @ 48 kHz: clears DMA + codec latency */
#define BODE_MEAS_TARGET_S  0.025   /* ~25 ms integration window above 80 Hz */
#define BODE_REF_MIN_AMP    1e-4    /* -80 dBFS threshold for missing reference input */
#define BODE_CLIP_THRESH    0.995   /* Near full-scale ADC saturation flag */

static float wrap_phase_deg(double rad)
{
    double deg = rad * (180.0 / BODE_PI);
    while (deg <= -180.0) {
        deg += 360.0;
    }
    while (deg > 180.0) {
        deg -= 360.0;
    }
    return (float)deg;
}

static void setup_point(bode_engine_t *eng, uint16_t idx)
{
    double freq = (double)eng->points[idx].freq_hz;
    double w = (2.0 * BODE_PI * freq) / BODE_FS_HZ;
    double half_w = 0.5 * w;

    eng->eps = 2.0 * sin(half_w);
    eng->inv_cos_half = 1.0 / cos(half_w);
    eng->osc_x = 1.0;
    eng->osc_y = 0.5 * eng->eps;

    uint32_t settle_cycles;
    if (freq < 80.0) {
        settle_cycles = 2U;
    } else if (freq < 500.0) {
        settle_cycles = 5U;
    } else {
        settle_cycles = 8U;
    }

    uint32_t settle = (uint32_t)llround(((double)settle_cycles * BODE_FS_HZ) / freq);
    if (settle < BODE_MIN_SETTLE_SMP) {
        settle = BODE_MIN_SETTLE_SMP;
    }

    uint32_t meas_cycles = (uint32_t)llround(BODE_MEAS_TARGET_S * freq);
    if (meas_cycles < 2U) {
        meas_cycles = 2U;
    }
    uint32_t meas = (uint32_t)llround(((double)meas_cycles * BODE_FS_HZ) / freq);
    if (meas < 4U) {
        meas = 4U;
    }

    /* Periodic Hann envelope w[m] = 1 - cos(2*pi*m / meas) via Gordon-Smith */
    double win_w = (2.0 * BODE_PI) / (double)meas;
    eng->win_eps = 2.0 * sin(0.5 * win_w);
    eng->win_x = 1.0;
    eng->win_y = 0.5 * eng->win_eps;

    eng->acc_il = 0.0;
    eng->acc_ql = 0.0;
    eng->acc_ir = 0.0;
    eng->acc_qr = 0.0;
    eng->ref_peak = 0.0;
    eng->dut_peak = 0.0;

    eng->settle_samples = settle;
    eng->meas_samples = meas;
    eng->sample_idx = 0U;
    eng->cur_idx = idx;
}

static void compute_summary(bode_engine_t *eng)
{
    bode_summary_t s;
    memset(&s, 0, sizeof(s));
    s.peak_mag_db = -120.0f;
    s.min_mag_db = 120.0f;
    s.min_ref_dbfs = 0.0f;

    uint16_t peak_idx = 0U;
    uint8_t have_valid = 0U;

    for (uint16_t i = 0U; i < BODE_NUM_POINTS; i++) {
        const bode_point_t *pt = &eng->points[i];
        if ((pt->flags & BODE_FLAG_CLIP) != 0U) {
            s.any_clip = 1U;
        }
        if ((pt->flags & BODE_FLAG_REF_LOW) != 0U) {
            s.any_ref_low = 1U;
        }
        if ((pt->flags & BODE_FLAG_VALID) != 0U) {
            s.valid_count++;
            if (!have_valid || pt->mag_db > s.peak_mag_db) {
                s.peak_mag_db = pt->mag_db;
                s.peak_freq_hz = pt->freq_hz;
                peak_idx = i;
            }
            if (!have_valid || pt->mag_db < s.min_mag_db) {
                s.min_mag_db = pt->mag_db;
            }
            if (!have_valid || pt->ref_dbfs < s.min_ref_dbfs) {
                s.min_ref_dbfs = pt->ref_dbfs;
            }
            have_valid = 1U;
        }
    }

    if (!have_valid) {
        s.peak_mag_db = 0.0f;
        s.min_mag_db = 0.0f;
        s.min_ref_dbfs = -120.0f;
        eng->summary = s;
        return;
    }

    /* Interpolate first -3 dB crossing moving away from the response peak */
    float target_db = s.peak_mag_db - 3.0f;
    for (uint16_t i = peak_idx; (i + 1U) < BODE_NUM_POINTS; i++) {
        const bode_point_t *a = &eng->points[i];
        const bode_point_t *b = &eng->points[i + 1U];
        if (((a->flags & BODE_FLAG_VALID) != 0U) &&
            ((b->flags & BODE_FLAG_VALID) != 0U) &&
            a->mag_db >= target_db && b->mag_db < target_db) {
            float dm = b->mag_db - a->mag_db;
            float t = (fabsf(dm) > 1e-6f) ? ((target_db - a->mag_db) / dm) : 0.0f;
            float lf = logf(a->freq_hz) + t * (logf(b->freq_hz) - logf(a->freq_hz));
            s.f_minus3db_hz = expf(lf);
            break;
        }
    }
    if (s.f_minus3db_hz <= 0.0f && peak_idx > 0U) {
        for (uint16_t i = peak_idx; i > 0U; i--) {
            const bode_point_t *a = &eng->points[i];
            const bode_point_t *b = &eng->points[i - 1U];
            if (((a->flags & BODE_FLAG_VALID) != 0U) &&
                ((b->flags & BODE_FLAG_VALID) != 0U) &&
                a->mag_db >= target_db && b->mag_db < target_db) {
                float dm = b->mag_db - a->mag_db;
                float t = (fabsf(dm) > 1e-6f) ? ((target_db - a->mag_db) / dm) : 0.0f;
                float lf = logf(a->freq_hz) + t * (logf(b->freq_hz) - logf(a->freq_hz));
                s.f_minus3db_hz = expf(lf);
                break;
            }
        }
    }

    eng->summary = s;
}

static void finish_point(bode_engine_t *eng)
{
    uint16_t idx = eng->cur_idx;
    bode_point_t *pt = &eng->points[idx];
    double mag_l2 = eng->acc_il * eng->acc_il + eng->acc_ql * eng->acc_ql;
    double a_ref = (2.0 * sqrt(mag_l2)) / (double)eng->meas_samples;

    uint8_t flags = 0U;
    if (eng->ref_peak >= BODE_CLIP_THRESH || eng->dut_peak >= BODE_CLIP_THRESH) {
        flags |= BODE_FLAG_CLIP;
    }

    pt->ref_dbfs = (a_ref > 1e-6) ? (20.0f * log10f((float)a_ref)) : -120.0f;

    if (a_ref < BODE_REF_MIN_AMP) {
        flags |= BODE_FLAG_REF_LOW;
        pt->mag_db = -80.0f;
        pt->phase_deg = 0.0f;
        if (eng->cal_mode) {
            eng->cal_re[idx] = 1.0f;
            eng->cal_im[idx] = 0.0f;
            eng->cal_pt_ok[idx] = 0U;
        }
    } else {
        double inv_mag_l2 = 1.0 / mag_l2;
        double raw_re = (eng->acc_ir * eng->acc_il + eng->acc_qr * eng->acc_ql) * inv_mag_l2;
        double raw_im = (eng->acc_qr * eng->acc_il - eng->acc_ir * eng->acc_ql) * inv_mag_l2;

        if (eng->cal_mode) {
            double cal_mag2 = raw_re * raw_re + raw_im * raw_im;
            if (cal_mag2 >= 1e-8) {
                eng->cal_re[idx] = (float)raw_re;
                eng->cal_im[idx] = (float)raw_im;
                eng->cal_pt_ok[idx] = 1U;
            } else {
                eng->cal_re[idx] = 1.0f;
                eng->cal_im[idx] = 0.0f;
                eng->cal_pt_ok[idx] = 0U;
            }
            double h_mag = sqrt(cal_mag2);
            pt->mag_db = (h_mag > 1e-5) ? (20.0f * log10f((float)h_mag)) : -100.0f;
            pt->phase_deg = wrap_phase_deg(atan2(raw_im, raw_re));
        } else {
            double disp_re = raw_re;
            double disp_im = raw_im;
            if (eng->cal_valid) {
                double cre = (double)eng->cal_re[idx];
                double cim = (double)eng->cal_im[idx];
                double cmag2 = cre * cre + cim * cim;
                if (cmag2 >= 1e-8) {
                    double inv_c = 1.0 / cmag2;
                    disp_re = (raw_re * cre + raw_im * cim) * inv_c;
                    disp_im = (raw_im * cre - raw_re * cim) * inv_c;
                }
            }
            double h_mag = hypot(disp_re, disp_im);
            pt->mag_db = (h_mag > 1e-5) ? (20.0f * log10f((float)h_mag)) : -100.0f;
            pt->phase_deg = wrap_phase_deg(atan2(disp_im, disp_re));
        }
        flags |= BODE_FLAG_VALID;
    }

    pt->flags = flags;
    eng->point_dirty[idx] = 1U;

    if ((idx + 1U) < BODE_NUM_POINTS) {
        setup_point(eng, (uint16_t)(idx + 1U));
        return;
    }

    /* Completed point 80 -> finalize sweep */
    if (eng->cal_mode) {
        uint16_t ok_cnt = 0U;
        for (uint16_t k = 0U; k < BODE_NUM_POINTS; k++) {
            ok_cnt += eng->cal_pt_ok[k];
        }
        if (ok_cnt == BODE_NUM_POINTS) {
            eng->cal_valid = 1U;
            eng->cal_failed = 0U;
        } else {
            bode_engine_clear_cal(eng);
            eng->cal_failed = 1U;
        }
        eng->cal_mode = 0U;
        eng->running = 0U; /* Pause after through cal so user can insert DUT */
    } else if (!eng->continuous) {
        eng->running = 0U;
    }

    compute_summary(eng);
    eng->sweep_count++;
    eng->summary_dirty = 1U;

    if (eng->running) {
        setup_point(eng, 0U);
    }
}

void bode_engine_init(bode_engine_t *eng, uint8_t continuous)
{
    memset(eng, 0, sizeof(*eng));

    for (uint16_t k = 0U; k < BODE_NUM_POINTS; k++) {
        double ratio = (double)k / (double)(BODE_NUM_POINTS - 1U);
        eng->points[k].freq_hz = (float)(BODE_FMIN_HZ * pow(1000.0, ratio));
        eng->cal_re[k] = 1.0f;
        eng->cal_im[k] = 0.0f;
    }

    eng->continuous = continuous ? 1U : 0U;
    bode_engine_set_drive_pct(eng, BODE_DEFAULT_DRIVE_PCT);
    bode_engine_start_sweep(eng);
}

void bode_engine_start_sweep(bode_engine_t *eng)
{
    eng->cal_mode = 0U;
    eng->running = 1U;
    setup_point(eng, 0U);
    eng->summary_dirty = 1U;
}

void bode_engine_start_cal(bode_engine_t *eng)
{
    memset(eng->cal_pt_ok, 0, sizeof(eng->cal_pt_ok));
    eng->cal_mode = 1U;
    eng->cal_failed = 0U;
    eng->running = 1U;
    setup_point(eng, 0U);
    eng->summary_dirty = 1U;
}

void bode_engine_clear_cal(bode_engine_t *eng)
{
    for (uint16_t k = 0U; k < BODE_NUM_POINTS; k++) {
        eng->cal_re[k] = 1.0f;
        eng->cal_im[k] = 0.0f;
        eng->cal_pt_ok[k] = 0U;
    }
    eng->cal_valid = 0U;
    eng->cal_failed = 0U;
    eng->summary_dirty = 1U;
}

void bode_engine_set_paused(bode_engine_t *eng, uint8_t paused)
{
    if (paused) {
        eng->running = 0U;
        eng->cal_mode = 0U;
    } else {
        eng->running = 1U;
        setup_point(eng, eng->cur_idx);
    }
    eng->summary_dirty = 1U;
}

void bode_engine_set_continuous(bode_engine_t *eng, uint8_t continuous)
{
    eng->continuous = continuous ? 1U : 0U;
    eng->summary_dirty = 1U;
}

void bode_engine_set_drive_pct(bode_engine_t *eng, uint8_t pct)
{
    if (pct < BODE_MIN_DRIVE_PCT) {
        pct = BODE_MIN_DRIVE_PCT;
    } else if (pct > BODE_MAX_DRIVE_PCT) {
        pct = BODE_MAX_DRIVE_PCT;
    }
    eng->drive_pct = pct;
    eng->drive_amp = 0.01 * (double)pct;
    eng->summary_dirty = 1U;
}

void bode_engine_process_block(bode_engine_t *eng,
                               const int16_t *rx_stereo,
                               int16_t *tx_stereo,
                               uint32_t frames)
{
    if (!eng->running) {
        if (tx_stereo != NULL && frames > 0U) {
            memset(tx_stereo, 0, frames * 2U * sizeof(int16_t));
        }
        return;
    }

    for (uint32_t i = 0U; i < frames; i++) {
        if (!eng->running) {
            if (tx_stereo != NULL) {
                tx_stereo[2U * i] = 0;
                tx_stereo[2U * i + 1U] = 0;
            }
            continue;
        }

        double c = eng->osc_x;
        double s = (eng->osc_y - 0.5 * eng->eps * eng->osc_x) * eng->inv_cos_half;

        if (tx_stereo != NULL) {
            double tx_norm = eng->drive_amp * s;
            int32_t q15 = (int32_t)llround(tx_norm * 32767.0);
            if (q15 > 32767) {
                q15 = 32767;
            } else if (q15 < -32768) {
                q15 = -32768;
            }
            int16_t s16 = (int16_t)q15;
            tx_stereo[2U * i] = s16;
            tx_stereo[2U * i + 1U] = s16;
        }

        eng->osc_x -= eng->eps * eng->osc_y;
        eng->osc_y += eng->eps * eng->osc_x;

        if (eng->sample_idx >= eng->settle_samples && rx_stereo != NULL) {
            double l_norm = (double)rx_stereo[2U * i] * (1.0 / 32768.0);
            double r_norm = (double)rx_stereo[2U * i + 1U] * (1.0 / 32768.0);
            double abs_l = fabs(l_norm);
            double abs_r = fabs(r_norm);

            if (abs_l > eng->ref_peak) {
                eng->ref_peak = abs_l;
            }
            if (abs_r > eng->dut_peak) {
                eng->dut_peak = abs_r;
            }

            double w = 1.0 - eng->win_x;
            double wl = w * l_norm;
            double wr = w * r_norm;

            eng->acc_il += wl * c;
            eng->acc_ql -= wl * s;
            eng->acc_ir += wr * c;
            eng->acc_qr -= wr * s;

            eng->win_x -= eng->win_eps * eng->win_y;
            eng->win_y += eng->win_eps * eng->win_x;
        }

        eng->sample_idx++;
        if (eng->sample_idx >= (eng->settle_samples + eng->meas_samples)) {
            finish_point(eng);
        }
    }
}
