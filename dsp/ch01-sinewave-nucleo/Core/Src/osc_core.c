#include "osc_core.h"

#include "sine_lut_16384.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const char *const k_dds_names[DDS_WAVE_COUNT] = {
    "DDS Square",
    "DDS Sawtooth",
    "DDS Sine LUT (16384)"
};

static const char *const k_mode_names[OSC_MODE_COUNT] = {
    "libm sinf() reference",
    "Direct Form Q15",
    "Rotation Matrix Q15",
    "Gordon-Smith Q15 (trunc)",
    "Gordon-Smith Q15 (round)",
    "Direct Form Q31",
    "Gordon-Smith Q31",
    "Direct Form float32",
    "Gordon-Smith float32",
    "Gordon-Smith double"
};

static inline int16_t sat16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static inline int32_t sat32(int64_t v)
{
    if (v > 2147483647LL) return 2147483647L;
    if (v < -2147483648LL) return (int32_t)(-2147483648LL);
    return (int32_t)v;
}

static inline uint16_t clamp12(int32_t code)
{
    if (code < 0) return 0U;
    if (code > 4095) return 4095U;
    return (uint16_t)code;
}

static inline uint16_t q15_to_dac(int16_t x)
{
    return clamp12(((int32_t)x >> 4) + OSC_DAC_MID);
}

static inline uint16_t q31_to_dac(int32_t x)
{
    return clamp12((x >> 20) + OSC_DAC_MID);
}

static inline uint16_t f32_to_dac(float x)
{
    return clamp12(OSC_DAC_MID + (int32_t)lroundf(x * 2048.0f));
}

static inline uint16_t f64_to_dac(double x)
{
    return clamp12(OSC_DAC_MID + (int32_t)llround(x * 2048.0));
}

static inline uint16_t dds_step_sample(uint32_t *phase, uint32_t step, dds_wave_t wave)
{
    uint32_t ph = *phase;
    uint16_t code;

    switch (wave) {
    case DDS_SQUARE:
        code = ((ph >> 31) == 0U)
                   ? (uint16_t)(OSC_DAC_MID + OSC_AMP_DAC)
                   : (uint16_t)(OSC_DAC_MID - OSC_AMP_DAC);
        break;
    case DDS_SAW:
        code = (uint16_t)((OSC_DAC_MID - OSC_AMP_DAC) +
                          (uint16_t)(((uint64_t)ph * (2ULL * OSC_AMP_DAC)) >> 32));
        break;
    case DDS_SINE_LUT:
    default:
        code = k_sine_lut_16384[ph >> 18];
        break;
    }

    *phase = ph + step;
    return code;
}

void osc_core_configure(osc_core_t *osc, dds_wave_t dds_wave, osc_mode_t mode, float freq_hz)
{
    if ((uint32_t)dds_wave >= DDS_WAVE_COUNT) {
        dds_wave = DDS_SQUARE;
    }
    if ((uint32_t)mode >= OSC_MODE_COUNT) {
        mode = OSC_GS_Q31;
    }

    double w = 2.0 * M_PI * (double)freq_hz / OSC_FS;
    double cw = cos(w);
    double sw = sin(w);
    double e = 2.0 * sin(w * 0.5);

    memset(osc, 0, sizeof(*osc));
    osc->dds_wave = dds_wave;
    osc->mode = mode;
    osc->freq_hz = freq_hz;

    /* PA4 DDS accumulator */
    osc->dds_phase = 0U;
    osc->dds_step = (uint32_t)llround((double)freq_hz * 4294967296.0 / OSC_FS);

    /* Mode 0: sinf() reference starting at +pi/2 to match cos(w*n) */
    osc->sinf_phase = (float)(0.5 * M_PI);
    osc->sinf_inc = (float)w;

    /* Mode 1: Direct Form Q15 */
    osc->df15_c2 = (int32_t)llround(2.0 * cw * 16384.0);
    osc->df15_y1 = OSC_A_Q15;
    osc->df15_y2 = sat16((int32_t)llround((double)OSC_A_Q15 * cw));

    /* Mode 2: Rotation Matrix Q15 */
    osc->rot15_c = sat16((int32_t)llround(cw * 32768.0));
    osc->rot15_s = sat16((int32_t)llround(sw * 32768.0));
    osc->rot15_x = OSC_A_Q15;
    osc->rot15_y = 0;

    /* Modes 3 & 4: Gordon-Smith Q15 */
    osc->gs15_e = (int32_t)llround(e * 32768.0);
    osc->gs15_x = OSC_A_Q15;
    osc->gs15_y = sat16((int32_t)llround((double)OSC_A_Q15 * 0.5 * e));

    /* Mode 5: Direct Form Q31 */
    osc->df31_c2 = (int64_t)llround(2.0 * cw * 1073741824.0);
    osc->df31_y1 = (int32_t)OSC_A_Q31;
    osc->df31_y2 = sat32((int64_t)llround((double)OSC_A_Q31 * cw));

    /* Mode 6: Gordon-Smith Q31 */
    osc->gs31_e = (int64_t)llround(e * 2147483648.0);
    osc->gs31_x = (int32_t)OSC_A_Q31;
    osc->gs31_y = sat32((int64_t)llround((double)OSC_A_Q31 * 0.5 * e));

    /* Mode 7: Direct Form float32 */
    osc->df32_c2 = (float)(2.0 * cw);
    osc->df32_y1 = (float)OSC_AMP;
    osc->df32_y2 = (float)(OSC_AMP * cw);

    /* Mode 8: Gordon-Smith float32 */
    osc->gs32_e = (float)e;
    osc->gs32_x = (float)OSC_AMP;
    osc->gs32_y = (float)(OSC_AMP * 0.5 * e);

    /* Mode 9: Gordon-Smith double */
    osc->gs64_e = e;
    osc->gs64_x = OSC_AMP;
    osc->gs64_y = OSC_AMP * 0.5 * e;
}

void osc_core_set_dds_wave(osc_core_t *osc, dds_wave_t dds_wave)
{
    if ((uint32_t)dds_wave < DDS_WAVE_COUNT) {
        osc->dds_wave = dds_wave;
    }
}

void osc_core_fill_pa5(osc_core_t *osc, uint16_t *dst, uint32_t len)
{
    switch (osc->mode) {
    case OSC_SINF_REF: {
        float ph = osc->sinf_phase;
        float inc = osc->sinf_inc;
        const float two_pi = (float)(2.0 * M_PI);
        for (uint32_t i = 0U; i < len; i++) {
            dst[i] = f32_to_dac((float)OSC_AMP * sinf(ph));
            ph += inc;
            if (ph >= two_pi) {
                ph -= two_pi;
            }
        }
        osc->sinf_phase = ph;
        break;
    }

    case OSC_DIRECT_Q15: {
        int32_t c2 = osc->df15_c2;
        int16_t y1 = osc->df15_y1;
        int16_t y2 = osc->df15_y2;
        for (uint32_t i = 0U; i < len; i++) {
            dst[i] = q15_to_dac(y1);
            int32_t prod = (c2 * (int32_t)y1 + (1 << 13)) >> 14;
            int16_t y0 = sat16(prod - (int32_t)y2);
            y2 = y1;
            y1 = y0;
        }
        osc->df15_y1 = y1;
        osc->df15_y2 = y2;
        break;
    }

    case OSC_ROTMAT_Q15: {
        int32_t c = osc->rot15_c;
        int32_t s = osc->rot15_s;
        int16_t x = osc->rot15_x;
        int16_t y = osc->rot15_y;
        for (uint32_t i = 0U; i < len; i++) {
            dst[i] = q15_to_dac(x);
            int16_t nx = sat16((c * (int32_t)x - s * (int32_t)y + (1 << 14)) >> 15);
            int16_t ny = sat16((s * (int32_t)x + c * (int32_t)y + (1 << 14)) >> 15);
            x = nx;
            y = ny;
        }
        osc->rot15_x = x;
        osc->rot15_y = y;
        break;
    }

    case OSC_GS_Q15_TRUNC: {
        int32_t e = osc->gs15_e;
        int16_t x = osc->gs15_x;
        int16_t y = osc->gs15_y;
        for (uint32_t i = 0U; i < len; i++) {
            dst[i] = q15_to_dac(x);
            int32_t dx = (e * (int32_t)y) >> 15;
            x = sat16((int32_t)x - dx);
            int32_t dy = (e * (int32_t)x) >> 15;
            y = sat16((int32_t)y + dy);
        }
        osc->gs15_x = x;
        osc->gs15_y = y;
        break;
    }

    case OSC_GS_Q15_ROUND: {
        int32_t e = osc->gs15_e;
        int16_t x = osc->gs15_x;
        int16_t y = osc->gs15_y;
        for (uint32_t i = 0U; i < len; i++) {
            dst[i] = q15_to_dac(x);
            int32_t dx = (e * (int32_t)y + (1 << 14)) >> 15;
            x = sat16((int32_t)x - dx);
            int32_t dy = (e * (int32_t)x + (1 << 14)) >> 15;
            y = sat16((int32_t)y + dy);
        }
        osc->gs15_x = x;
        osc->gs15_y = y;
        break;
    }

    case OSC_DIRECT_Q31: {
        int64_t c2 = osc->df31_c2;
        int32_t y1 = osc->df31_y1;
        int32_t y2 = osc->df31_y2;
        for (uint32_t i = 0U; i < len; i++) {
            dst[i] = q31_to_dac(y1);
            int64_t prod = (c2 * (int64_t)y1 + (1LL << 29)) >> 30;
            int32_t y0 = sat32(prod - (int64_t)y2);
            y2 = y1;
            y1 = y0;
        }
        osc->df31_y1 = y1;
        osc->df31_y2 = y2;
        break;
    }

    case OSC_GS_Q31: {
        int64_t e = osc->gs31_e;
        int32_t x = osc->gs31_x;
        int32_t y = osc->gs31_y;
        for (uint32_t i = 0U; i < len; i++) {
            dst[i] = q31_to_dac(x);
            int64_t dx = (e * (int64_t)y + (1LL << 30)) >> 31;
            x = sat32((int64_t)x - dx);
            int64_t dy = (e * (int64_t)x + (1LL << 30)) >> 31;
            y = sat32((int64_t)y + dy);
        }
        osc->gs31_x = x;
        osc->gs31_y = y;
        break;
    }

    case OSC_DIRECT_F32: {
        float c2 = osc->df32_c2;
        float y1 = osc->df32_y1;
        float y2 = osc->df32_y2;
        for (uint32_t i = 0U; i < len; i++) {
            dst[i] = f32_to_dac(y1);
            float y0 = c2 * y1 - y2;
            y2 = y1;
            y1 = y0;
        }
        osc->df32_y1 = y1;
        osc->df32_y2 = y2;
        break;
    }

    case OSC_GS_F32: {
        float e = osc->gs32_e;
        float x = osc->gs32_x;
        float y = osc->gs32_y;
        for (uint32_t i = 0U; i < len; i++) {
            dst[i] = f32_to_dac(x);
            x -= e * y;
            y += e * x;
        }
        osc->gs32_x = x;
        osc->gs32_y = y;
        break;
    }

    case OSC_GS_F64:
    default: {
        double e = osc->gs64_e;
        double x = osc->gs64_x;
        double y = osc->gs64_y;
        for (uint32_t i = 0U; i < len; i++) {
            dst[i] = f64_to_dac(x);
            x -= e * y;
            y += e * x;
        }
        osc->gs64_x = x;
        osc->gs64_y = y;
        break;
    }
    }
}

void osc_core_fill_dual(osc_core_t *osc, uint32_t *dst, uint32_t len)
{
    uint16_t ch2_buf[256];
    uint32_t pos = 0U;

    while (pos < len) {
        uint32_t chunk = len - pos;
        if (chunk > 256U) {
            chunk = 256U;
        }

        osc_core_fill_pa5(osc, ch2_buf, chunk);

        uint32_t ph = osc->dds_phase;
        uint32_t step = osc->dds_step;
        dds_wave_t wave = osc->dds_wave;
        for (uint32_t i = 0U; i < chunk; i++) {
            uint16_t ch1 = dds_step_sample(&ph, step, wave);
            dst[pos + i] = ((uint32_t)ch2_buf[i] << 16) | (uint32_t)ch1;
        }
        osc->dds_phase = ph;
        pos += chunk;
    }
}

uint32_t osc_core_bench_pa5(osc_mode_t mode, float freq_hz, uint32_t total_samples)
{
    osc_core_t tmp;
    uint16_t buf[128];
    uint32_t acc = 0U;
    uint32_t rem = total_samples;

    osc_core_configure(&tmp, DDS_SQUARE, mode, freq_hz);
    while (rem > 0U) {
        uint32_t chunk = (rem > 128U) ? 128U : rem;
        osc_core_fill_pa5(&tmp, buf, chunk);
        acc ^= (uint32_t)buf[0] + ((uint32_t)buf[chunk - 1U] << 16);
        rem -= chunk;
    }
    return acc;
}

uint32_t osc_core_bench_dds(dds_wave_t wave, float freq_hz, uint32_t total_samples)
{
    uint32_t ph = 0U;
    uint32_t step = (uint32_t)llround((double)freq_hz * 4294967296.0 / OSC_FS);
    uint32_t acc = 0U;
    uint16_t buf[128];
    uint32_t rem = total_samples;

    while (rem > 0U) {
        uint32_t chunk = (rem > 128U) ? 128U : rem;
        for (uint32_t i = 0U; i < chunk; i++) {
            buf[i] = dds_step_sample(&ph, step, wave);
        }
        acc ^= (uint32_t)buf[0] + ((uint32_t)buf[chunk - 1U] << 16);
        rem -= chunk;
    }
    return acc;
}

const char *osc_mode_name(osc_mode_t mode)
{
    if ((uint32_t)mode >= OSC_MODE_COUNT) {
        return k_mode_names[0];
    }
    return k_mode_names[mode];
}

const char *dds_wave_name(dds_wave_t wave)
{
    if ((uint32_t)wave >= DDS_WAVE_COUNT) {
        return k_dds_names[0];
    }
    return k_dds_names[wave];
}
