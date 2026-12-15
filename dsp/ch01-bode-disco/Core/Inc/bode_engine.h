#ifndef BODE_ENGINE_H
#define BODE_ENGINE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BODE_FS_HZ              48000.0
#define BODE_NUM_POINTS         81U
#define BODE_FMIN_HZ            20.0
#define BODE_FMAX_HZ            20000.0

#define BODE_DEFAULT_DRIVE_PCT  50U
#define BODE_MIN_DRIVE_PCT      10U
#define BODE_MAX_DRIVE_PCT      90U

/* Per-point status bitmask */
#define BODE_FLAG_VALID         (1U << 0)
#define BODE_FLAG_REF_LOW       (1U << 1)
#define BODE_FLAG_CLIP          (1U << 2)

typedef struct {
    float   freq_hz;
    float   mag_db;
    float   phase_deg;
    float   ref_dbfs;
    uint8_t flags;
} bode_point_t;

typedef struct {
    float    peak_mag_db;
    float    peak_freq_hz;
    float    min_mag_db;
    float    f_minus3db_hz;
    float    min_ref_dbfs;
    uint16_t valid_count;
    uint8_t  any_clip;
    uint8_t  any_ref_low;
} bode_summary_t;

typedef struct {
    bode_point_t   points[BODE_NUM_POINTS];
    bode_summary_t summary;
    uint8_t        point_dirty[BODE_NUM_POINTS];
    uint8_t        summary_dirty;

    /* Through calibration complex vector H_cal[k] = R_cal / L_cal */
    float   cal_re[BODE_NUM_POINTS];
    float   cal_im[BODE_NUM_POINTS];
    uint8_t cal_pt_ok[BODE_NUM_POINTS];

    /* Sweep control state */
    uint8_t  running;
    uint8_t  continuous;
    uint8_t  cal_mode;
    uint8_t  cal_valid;
    uint8_t  cal_failed;
    uint8_t  drive_pct;
    uint16_t cur_idx;
    uint32_t sweep_count;
    double   drive_amp;

    /* Active point Gordon-Smith quadrature oscillator + Hann I/Q lock-in state */
    double   osc_x;
    double   osc_y;
    double   eps;
    double   inv_cos_half;

    double   win_x;
    double   win_y;
    double   win_eps;

    double   acc_il;
    double   acc_ql;
    double   acc_ir;
    double   acc_qr;
    double   ref_peak;
    double   dut_peak;

    uint32_t settle_samples;
    uint32_t meas_samples;
    uint32_t sample_idx;
} bode_engine_t;

void bode_engine_init(bode_engine_t *eng, uint8_t continuous);
void bode_engine_start_sweep(bode_engine_t *eng);
void bode_engine_start_cal(bode_engine_t *eng);
void bode_engine_clear_cal(bode_engine_t *eng);
void bode_engine_set_paused(bode_engine_t *eng, uint8_t paused);
void bode_engine_set_continuous(bode_engine_t *eng, uint8_t continuous);
void bode_engine_set_drive_pct(bode_engine_t *eng, uint8_t pct);

/* Process one block of full-duplex stereo frames:
 *   rx_stereo[2*i + 0] = Left  = Reference L (pre-DUT)
 *   rx_stereo[2*i + 1] = Right = DUT Output R (post-DUT)
 *   tx_stereo[2*i + 0] = tx_stereo[2*i + 1] = Stepped sine excitation
 */
void bode_engine_process_block(bode_engine_t *eng,
                               const int16_t *rx_stereo,
                               int16_t *tx_stereo,
                               uint32_t frames);

#ifdef __cplusplus
}
#endif

#endif /* BODE_ENGINE_H */
