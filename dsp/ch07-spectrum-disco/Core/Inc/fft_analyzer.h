#ifndef FFT_ANALYZER_H
#define FFT_ANALYZER_H

#ifndef HOST_SIM
#include "arm_math.h"
#endif
#include <stdint.h>

#define FFT_MAX_SIZE        4096U
#define FFT_MAX_BINS        (FFT_MAX_SIZE / 2U + 1U)
#define FFT_MIN_DB          (-100.0f)

typedef enum {
    FFT_SIZE_512 = 0,
    FFT_SIZE_1024,
    FFT_SIZE_2048,
    FFT_SIZE_4096,
    FFT_SIZE_COUNT
} fft_size_idx_t;

typedef enum {
    FFT_WIN_RECT = 0,
    FFT_WIN_HANN,
    FFT_WIN_HAMMING,
    FFT_WIN_COUNT
} fft_win_t;

typedef struct {
    float    peak_freq_hz;      /* Chapter 7.2 parabolic interpolated peak freq */
    float    peak_db;           /* Peak magnitude in dBFS */
    uint32_t peak_bin;          /* Coarse integer bin index */
    char     note_name[8];      /* Nearest 12-TET note (e.g. "A4", "C#5", "--") */
    int32_t  cents;             /* Deviation in cents (-50 .. +50) */
    uint8_t  has_tone;          /* 1 if peak_db > -55 dBFS */
    float    thd_pct;           /* Approximate THD (%) from harmonics 2..5 */
    uint8_t  has_thd;           /* 1 if peak_db > -45 dBFS and 2*f0 < fs/2 */
    uint32_t fft_cycles;        /* Cortex-M7 DWT cycles for window + arm_rfft_fast_f32 */
} fft_result_t;

typedef enum {
    FFT_PEAK_DECAY = 0,     /* Auto-decaying peak envelope (~18 dB/s) */
    FFT_PEAK_HOLD,          /* Infinite max hold */
    FFT_PEAK_OFF,           /* Disabled */
    FFT_PEAK_MODE_COUNT
} fft_peak_mode_t;

typedef struct {
    float           fs;
    fft_size_idx_t  size_idx;
    uint32_t        fft_size;
    fft_win_t       win_type;
    fft_peak_mode_t peak_mode;
    float           coherent_gain;

    float           ring[FFT_MAX_SIZE];
    uint32_t        ring_wr;

    float           win[FFT_MAX_SIZE];
    float           fft_in[FFT_MAX_SIZE];
    float           fft_out[FFT_MAX_SIZE];
    float           mag_db[FFT_MAX_BINS];
    float           peak_db[FFT_MAX_BINS];

#ifndef HOST_SIM
    arm_rfft_fast_instance_f32 rfft;
#endif
    fft_result_t    res;
} fft_analyzer_t;

extern const uint32_t    k_fft_sizes[FFT_SIZE_COUNT];
extern const char *const k_fft_win_names[FFT_WIN_COUNT];
extern const char *const k_fft_peak_mode_names[FFT_PEAK_MODE_COUNT];

void     fft_analyzer_init(fft_analyzer_t *an, float sample_rate_hz);
void     fft_analyzer_configure(fft_analyzer_t *an, fft_size_idx_t size_idx, fft_win_t win);
void     fft_analyzer_clear_peak_hold(fft_analyzer_t *an);
void     fft_analyzer_push_block(fft_analyzer_t *an, const float *samples, uint32_t len);
void     fft_analyzer_compute(fft_analyzer_t *an);
#ifndef HOST_SIM
uint32_t fft_analyzer_bench_rfft(fft_analyzer_t *an, uint32_t fft_size);
#endif

#endif /* FFT_ANALYZER_H */
