#ifndef FFT_LAB_H
#define FFT_LAB_H

#include <stdint.h>

/*
 * Chapter 6: DFT vs. FFT Benchmarks, Real-FFT Packing, OLA Convolution Crossover,
 * and Dual-DAC Fourier Synthesis / Parseval Phase Waveforms on NUCLEO-F767ZI.
 */

#define FFT_LAB_FS          48000U
#define FFT_LAB_WAVE_N      256U        /* Exact 187.5 Hz period (5.333 ms) for 256-pt IFFT */
#define FFT_LAB_MAX_N       2048U       /* Max benchmark FFT size */

typedef enum {
    DEMO_SQ_PARTIAL = 0,        /* CH1: Square partial sum (K odd harmonics), CH2: Ideal square */
    DEMO_SQ_GIBBS,              /* CH1: Square partial sum (K=16 odd -> 31st), CH2: Ideal square */
    DEMO_PHASE_SCHROEDER,       /* CH1: Zero-phase 16-tone, CH2: Schroeder-phase (same |X| & RMS!) */
    DEMO_PHASE_RANDOM,          /* CH1: Zero-phase 16-tone, CH2: Random-phase (same |X| & RMS!) */
    DEMO_SAW_PARTIAL,           /* CH1: Sawtooth partial sum (K harmonics), CH2: Ideal sawtooth */
    DEMO_CIRC_SHIFT,            /* CH1: Asymmetric pulse, CH2: Freq-domain circular shift N/4 */
    DEMO_CIRC_VS_LIN_CONV,      /* CH1: Circular conv (wrap-around), CH2: Zero-padded linear conv */
    DEMO_COUNT
} fft_demo_t;

typedef struct {
    float ch1_rms;
    float ch1_peak;
    float ch1_cf;
    float ch2_rms;
    float ch2_peak;
    float ch2_cf;
} fft_wave_stats_t;

extern const char *const k_fft_demo_titles[DEMO_COUNT];
extern const char *const k_fft_demo_ch1[DEMO_COUNT];
extern const char *const k_fft_demo_ch2[DEMO_COUNT];

/* Synthesize one 256-sample period ([-1, +1]) for CH1 and CH2 via on-chip IFFT / Fourier sum */
void fft_lab_build_wave(fft_demo_t demo,
                        uint16_t num_harmonics,
                        float *ch1_256,
                        float *ch2_256,
                        fft_wave_stats_t *stats);

/* Run full Cortex-M7 DWT->CYCCNT benchmark suite and print tables over UART */
void fft_lab_run_fft_bench(void);
void fft_lab_run_dual_real_bench(void);
void fft_lab_run_ola_bench(void);

#endif /* FFT_LAB_H */
