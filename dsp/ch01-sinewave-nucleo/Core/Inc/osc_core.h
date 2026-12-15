#ifndef OSC_CORE_H
#define OSC_CORE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OSC_FS          48000.0
#define OSC_DAC_MID     2048
#define OSC_AMP         0.8
#define OSC_AMP_DAC     1638        /* round(0.8 * 2048): 410..3686 inside [0..4095] */
#define OSC_A_Q15       26214       /* round(0.8 * 32768) */
#define OSC_A_Q31       1717986918L /* llround(0.8 * 2147483648.0) */

typedef enum {
    DDS_SQUARE = 0,
    DDS_SAW,
    DDS_SINE_LUT,
    DDS_WAVE_COUNT
} dds_wave_t;

typedef enum {
    OSC_SINF_REF = 0,
    OSC_DIRECT_Q15,
    OSC_ROTMAT_Q15,
    OSC_GS_Q15_TRUNC,
    OSC_GS_Q15_ROUND,
    OSC_DIRECT_Q31,
    OSC_GS_Q31,
    OSC_DIRECT_F32,
    OSC_GS_F32,
    OSC_GS_F64,
    OSC_MODE_COUNT
} osc_mode_t;

typedef struct {
    dds_wave_t dds_wave;
    osc_mode_t mode;
    float freq_hz;

    /* PA4: 32-bit phase accumulator DDS */
    uint32_t dds_phase;
    uint32_t dds_step;

    /* Mode 0: libm sinf() */
    float sinf_phase;
    float sinf_inc;

    /* Mode 1: Direct Form Q15 (Q1.14 coeff) */
    int32_t df15_c2;
    int16_t df15_y1;
    int16_t df15_y2;

    /* Mode 2: Rotation Matrix Q15 */
    int16_t rot15_c;
    int16_t rot15_s;
    int16_t rot15_x;
    int16_t rot15_y;

    /* Modes 3 & 4: Gordon-Smith Q15 (truncating / rounding) */
    int32_t gs15_e;
    int16_t gs15_x;
    int16_t gs15_y;

    /* Mode 5: Direct Form Q31 (Q1.30 coeff) */
    int64_t df31_c2;
    int32_t df31_y1;
    int32_t df31_y2;

    /* Mode 6: Gordon-Smith Q31 */
    int64_t gs31_e;
    int32_t gs31_x;
    int32_t gs31_y;

    /* Mode 7: Direct Form float32 */
    float df32_c2;
    float df32_y1;
    float df32_y2;

    /* Mode 8: Gordon-Smith float32 */
    float gs32_e;
    float gs32_x;
    float gs32_y;

    /* Mode 9: Gordon-Smith double (float64) */
    double gs64_e;
    double gs64_x;
    double gs64_y;
} osc_core_t;

void osc_core_configure(osc_core_t *osc, dds_wave_t dds_wave, osc_mode_t mode, float freq_hz);
void osc_core_set_dds_wave(osc_core_t *osc, dds_wave_t dds_wave);
void osc_core_fill_dual(osc_core_t *osc, uint32_t *dst, uint32_t len);
void osc_core_fill_pa5(osc_core_t *osc, uint16_t *dst, uint32_t len);

uint32_t osc_core_bench_pa5(osc_mode_t mode, float freq_hz, uint32_t total_samples);
uint32_t osc_core_bench_dds(dds_wave_t wave, float freq_hz, uint32_t total_samples);

const char *osc_mode_name(osc_mode_t mode);
const char *dds_wave_name(dds_wave_t wave);

#ifdef __cplusplus
}
#endif

#endif /* OSC_CORE_H */
