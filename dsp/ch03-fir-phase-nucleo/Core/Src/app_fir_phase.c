#include "app_fir_phase.h"

#include "arm_math.h"
#include "dac.h"
#include "main.h"
#include "phase_filters.h"
#include "tim.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* TIM6: 108 MHz / (0 + 1) / (2249 + 1) = 48000 Hz exact */
#define SAMPLE_RATE     48000U
#define DAC_MID         2048
#define DAC_AMP         1350    /* ~1.09 V peak; leaves headroom for >20% overshoot */
#define BUF_HALF        128U
#define BUF_LEN         (BUF_HALF * 2U)
#define DELAY_RING_SIZE 128U    /* Power of 2, > max FIR group delay (63) */

extern DMA_HandleTypeDef hdma_dac1;

/* ---------- Test waveform modes ---------- */

typedef enum {
    WAVE_SQ_100 = 0,        /* 100 Hz square wave (5 ms half-period: step + Gibbs) */
    WAVE_SQ_200,            /* 200 Hz square wave (2.5 ms half-period) */
    WAVE_IMPULSE_100,       /* 100 Hz narrow pulse (direct h[n] observation) */
    WAVE_3HARM_400,         /* 400 + 1200 + 2000 Hz (all inside 2.4 kHz passband!) */
    WAVE_COUNT
} wave_mode_t;

static const char *const k_wave_names[WAVE_COUNT] = {
    "100 Hz Square (step/Gibbs)",
    "200 Hz Square",
    "100 Hz Impulse (direct h[n])",
    "400 Hz 3-Harmonic (400/1200/2000 Hz passband)"
};

/* ---------- CH1 (PA4) Linear-Phase FIR modes ---------- */

typedef enum {
    CH1_RECT31 = 0,
    CH1_RECT71,
    CH1_RECT127,
    CH1_HANN63,
    CH1_REMEZ63,
    CH1_REMEZ127,
    CH1_COUNT
} ch1_mode_t;

typedef struct {
    const char  *name;
    const float *coeffs;
    uint16_t     taps;
} fir_spec_t;

static const fir_spec_t k_ch1_firs[CH1_COUNT] = {
    { "FIR Rect-31  (Gibbs ~8.7%)",  fir_rect31_coeffs,   FIR_RECT31_TAPS  },
    { "FIR Rect-71  (Gibbs ~9.1%)",  fir_rect71_coeffs,   FIR_RECT71_TAPS  },
    { "FIR Rect-127 (Gibbs ~9.8%)",  fir_rect127_coeffs,  FIR_RECT127_TAPS },
    { "FIR Hann-63  (smooth 6.6%)",  fir_hann63_coeffs,   FIR_HANN63_TAPS  },
    { "FIR Remez-63 (equiripple)",   fir_remez63_coeffs,  FIR_REMEZ63_TAPS },
    { "FIR Remez-127 (sharp eqrip)", fir_remez127_coeffs, FIR_REMEZ127_TAPS },
};

/* ---------- CH2 (PA5) Comparison modes ---------- */

typedef enum {
    CH2_ELLIP4 = 0,
    CH2_BUTTER4,
    CH2_BESSEL4,
    CH2_MINPHASE64,
    CH2_HANN63,
    CH2_RAW_ALIGNED,
    CH2_COUNT
} ch2_mode_t;

static const char *const k_ch2_names[CH2_COUNT] = {
    "IIR Elliptic-4 (nonlinear phase, 13.1% ovsh)",
    "IIR Butterworth-4 (asymmetric, 11.1% ovsh)",
    "IIR Bessel-4 (flat group delay, 1.1% ovsh)",
    "FIR Min-Phase-64 (matched mag, 15.8% ovsh)",
    "FIR Hann-63 (linear-phase reference)",
    "Raw Input (delay-aligned to CH1 L/2)"
};

/* ---------- Curated USER-button demo scenes ---------- */

typedef struct {
    const char *title;
    ch1_mode_t  ch1;
    ch2_mode_t  ch2;
    wave_mode_t wave;
} demo_scene_t;

static const demo_scene_t k_demos[] = {
    { "Linear FIR (Remez-63) vs Nonlinear IIR (Ellip-4) on 100 Hz Square",
      CH1_REMEZ63,  CH2_ELLIP4,     WAVE_SQ_100 },
    { "Passband Phase Distortion: Remez-63 vs Ellip-4 on 400/1200/2000 Hz",
      CH1_REMEZ63,  CH2_ELLIP4,     WAVE_3HARM_400 },
    { "Same Magnitude, Linear vs Min-Phase FIR (Remez-63 vs MinPhase-64)",
      CH1_REMEZ63,  CH2_MINPHASE64, WAVE_SQ_100 },
    { "Gibbs Overshoot: Rect-71 (~9.1%) vs Hann-63 (~6.6%)",
      CH1_RECT71,   CH2_HANN63,     WAVE_SQ_100 },
    { "Gibbs Never Dies: Rect-127 (~9.8%) vs Hann-63 (~6.6%)",
      CH1_RECT127,  CH2_HANN63,     WAVE_SQ_100 },
    { "Impulse Response h[n]: Symmetric FIR vs Causal IIR",
      CH1_REMEZ63,  CH2_ELLIP4,     WAVE_IMPULSE_100 },
    { "Flat Group Delay IIR: Remez-63 vs Bessel-4",
      CH1_REMEZ63,  CH2_BESSEL4,    WAVE_SQ_100 },
};

#define DEMO_COUNT (sizeof(k_demos) / sizeof(k_demos[0]))

/* ---------- Runtime DSP state ---------- */

static uint32_t g_dac_buf[BUF_LEN];
static float    g_src_buf[BUF_HALF];
static float    g_ch1_out[BUF_HALF];
static float    g_ch2_out[BUF_HALF];

static arm_fir_instance_f32            g_fir1_inst;
static float                           g_fir1_state[PHASE_MAX_FIR_TAPS + BUF_HALF];
static arm_fir_instance_f32            g_fir2_inst;
static float                           g_fir2_state[PHASE_MAX_FIR_TAPS + BUF_HALF];
static arm_biquad_cascade_df2T_instance_f32 g_iir2_inst;
static float                           g_iir2_state[PHASE_IIR_STAGES * 2U];

/* Delay line for CH2_RAW_ALIGNED (matches CH1 FIR group delay (taps-1)/2) */
static float    g_delay_ring[DELAY_RING_SIZE];
static uint32_t g_delay_wr = 0;

/* Precomputed 1-period LUT for 400 Hz 3-harmonic passband wave (48000/400 = 120 samples) */
#define HARM3_PERIOD 120U
static float g_harm3_lut[HARM3_PERIOD];

static volatile ch1_mode_t  g_ch1_mode = CH1_REMEZ63;
static volatile ch2_mode_t  g_ch2_mode = CH2_ELLIP4;
static volatile wave_mode_t g_wave_mode = WAVE_SQ_100;
static uint32_t             g_demo_idx = 0;
static uint32_t             g_sample_cnt = 0;
static volatile uint32_t    g_last_ch1_cyc = 0;
static volatile uint32_t    g_last_ch2_cyc = 0;

/* ---------- UART printf hook (USART3 -> ST-LINK Virtual COM) ---------- */

int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    if (c == '\n') {
        uint8_t cr = '\r';
        HAL_UART_Transmit(&huart3, &cr, 1, 10);
    }
    HAL_UART_Transmit(&huart3, &c, 1, 10);
    return ch;
}

/* ---------- Cortex-M7 DWT cycle counter ---------- */

#define DWT_LAR_REG (*(volatile uint32_t *)0xE0001FB0U)

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT_LAR_REG = 0xC5ACCE55U;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t dwt_cycles(void)
{
    return DWT->CYCCNT;
}

/* ---------- Filter configuration ---------- */

static void init_harm3_lut(void)
{
    /* sin(w) + (1/3)sin(3w) + (1/5)sin(5w) normalized to peak 0.90 */
    float max_abs = 0.0f;
    for (uint32_t i = 0; i < HARM3_PERIOD; i++) {
        double ph = 2.0 * M_PI * (double)i / (double)HARM3_PERIOD;
        float v = (float)(sin(ph) + (1.0 / 3.0) * sin(3.0 * ph) + (1.0 / 5.0) * sin(5.0 * ph));
        g_harm3_lut[i] = v;
        if (fabsf(v) > max_abs) max_abs = fabsf(v);
    }
    float scale = (max_abs > 0.0f) ? (0.90f / max_abs) : 1.0f;
    for (uint32_t i = 0; i < HARM3_PERIOD; i++) {
        g_harm3_lut[i] *= scale;
    }
}

static void configure_filters_unsafe(ch1_mode_t ch1, ch2_mode_t ch2, wave_mode_t wave)
{
    g_ch1_mode = ch1;
    g_ch2_mode = ch2;
    g_wave_mode = wave;
    g_sample_cnt = 0;

    memset(g_fir1_state, 0, sizeof(g_fir1_state));
    memset(g_fir2_state, 0, sizeof(g_fir2_state));
    memset(g_iir2_state, 0, sizeof(g_iir2_state));
    memset(g_delay_ring, 0, sizeof(g_delay_ring));
    g_delay_wr = 0;

    const fir_spec_t *s1 = &k_ch1_firs[ch1];
    arm_fir_init_f32(&g_fir1_inst, s1->taps, (float32_t *)s1->coeffs, g_fir1_state, BUF_HALF);

    if (ch2 == CH2_ELLIP4) {
        arm_biquad_cascade_df2T_init_f32(&g_iir2_inst, PHASE_IIR_STAGES,
                                         (float32_t *)iir_ellip4_coeffs, g_iir2_state);
    } else if (ch2 == CH2_BUTTER4) {
        arm_biquad_cascade_df2T_init_f32(&g_iir2_inst, PHASE_IIR_STAGES,
                                         (float32_t *)iir_butter4_coeffs, g_iir2_state);
    } else if (ch2 == CH2_BESSEL4) {
        arm_biquad_cascade_df2T_init_f32(&g_iir2_inst, PHASE_IIR_STAGES,
                                         (float32_t *)iir_bessel4_coeffs, g_iir2_state);
    } else if (ch2 == CH2_MINPHASE64) {
        arm_fir_init_f32(&g_fir2_inst, FIR_MINPHASE64_TAPS,
                         (float32_t *)fir_minphase64_coeffs, g_fir2_state, BUF_HALF);
    } else if (ch2 == CH2_HANN63) {
        arm_fir_init_f32(&g_fir2_inst, FIR_HANN63_TAPS,
                         (float32_t *)fir_hann63_coeffs, g_fir2_state, BUF_HALF);
    }
}

static void print_status(void)
{
    printf("[PHASE] CH1(PA4): %s  |  CH2(PA5): %s\n",
           k_ch1_firs[g_ch1_mode].name, k_ch2_names[g_ch2_mode]);
    printf("        Wave: %s  |  cyc/128: CH1=%lu, CH2=%lu\n",
           k_wave_names[g_wave_mode],
           (unsigned long)g_last_ch1_cyc,
           (unsigned long)g_last_ch2_cyc);
}

static void configure_safe(ch1_mode_t ch1, ch2_mode_t ch2, wave_mode_t wave)
{
    __disable_irq();
    configure_filters_unsafe(ch1, ch2, wave);
    __enable_irq();
    print_status();
}

/* ---------- Waveform synthesis & dual-DAC DMA fill ---------- */

static inline uint16_t float_to_dac(float v)
{
    int32_t code = DAC_MID + (int32_t)(v * (float)DAC_AMP);
    if (code < 0) code = 0;
    if (code > 4095) code = 4095;
    return (uint16_t)code;
}

static void fill_block(uint32_t *dst, uint32_t len)
{
    const wave_mode_t wave = g_wave_mode;
    const ch1_mode_t ch1 = g_ch1_mode;
    const ch2_mode_t ch2 = g_ch2_mode;

    /* 1. Generate test stimulus block */
    if (wave == WAVE_SQ_100) {
        const uint32_t period = SAMPLE_RATE / 100U; /* 480 samples = 10 ms */
        for (uint32_t i = 0; i < len; i++) {
            g_src_buf[i] = (g_sample_cnt < period / 2U) ? +0.85f : -0.85f;
            if (++g_sample_cnt >= period) g_sample_cnt = 0;
        }
    } else if (wave == WAVE_SQ_200) {
        const uint32_t period = SAMPLE_RATE / 200U; /* 240 samples = 5 ms */
        for (uint32_t i = 0; i < len; i++) {
            g_src_buf[i] = (g_sample_cnt < period / 2U) ? +0.85f : -0.85f;
            if (++g_sample_cnt >= period) g_sample_cnt = 0;
        }
    } else if (wave == WAVE_IMPULSE_100) {
        /* 2-sample tall impulse every 10 ms so h[n] fills DAC dynamic range nicely */
        const uint32_t period = SAMPLE_RATE / 100U;
        for (uint32_t i = 0; i < len; i++) {
            g_src_buf[i] = (g_sample_cnt < 2U) ? +4.5f : 0.0f;
            if (++g_sample_cnt >= period) g_sample_cnt = 0;
        }
    } else {
        /* WAVE_3HARM_400: 400 + 1200 + 2000 Hz, all strictly inside 2.4 kHz passband */
        for (uint32_t i = 0; i < len; i++) {
            g_src_buf[i] = g_harm3_lut[g_sample_cnt];
            if (++g_sample_cnt >= HARM3_PERIOD) g_sample_cnt = 0;
        }
    }

    /* 2. Filter CH1 (Linear-Phase FIR) */
    uint32_t t0 = dwt_cycles();
    arm_fir_f32(&g_fir1_inst, g_src_buf, g_ch1_out, len);
    g_last_ch1_cyc = dwt_cycles() - t0;

    /* 3. Filter CH2 (IIR / Min-Phase FIR / Hann FIR / Delay-Aligned Raw) */
    uint32_t t1 = dwt_cycles();
    if (ch2 == CH2_ELLIP4 || ch2 == CH2_BUTTER4 || ch2 == CH2_BESSEL4) {
        arm_biquad_cascade_df2T_f32(&g_iir2_inst, g_src_buf, g_ch2_out, len);
    } else if (ch2 == CH2_MINPHASE64 || ch2 == CH2_HANN63) {
        arm_fir_f32(&g_fir2_inst, g_src_buf, g_ch2_out, len);
    } else {
        uint32_t gd = (uint32_t)(k_ch1_firs[ch1].taps - 1U) / 2U;
        uint32_t wr = g_delay_wr;
        for (uint32_t i = 0; i < len; i++) {
            g_delay_ring[wr] = g_src_buf[i];
            uint32_t rd = (wr - gd) & (DELAY_RING_SIZE - 1U);
            g_ch2_out[i] = g_delay_ring[rd];
            wr = (wr + 1U) & (DELAY_RING_SIZE - 1U);
        }
        g_delay_wr = wr;
    }
    g_last_ch2_cyc = dwt_cycles() - t1;

    /* 4. Pack into dual 12-bit right-aligned DAC words: low=PA4(CH1), high=PA5(CH2) */
    for (uint32_t i = 0; i < len; i++) {
        uint16_t d1 = float_to_dac(g_ch1_out[i]);
        uint16_t d2 = float_to_dac(g_ch2_out[i]);
        dst[i] = ((uint32_t)d2 << 16) | (uint32_t)d1;
    }
}

static void dma_half_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    fill_block(&g_dac_buf[0], BUF_HALF);
}

static void dma_full_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    fill_block(&g_dac_buf[BUF_HALF], BUF_HALF);
}

static void dma_err_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
}

/* ---------- Benchmark & help ---------- */

static void run_benchmark(void)
{
    static float in_b[BUF_HALF];
    static float out_b[BUF_HALF];
    static float st_f[PHASE_MAX_FIR_TAPS + BUF_HALF];
    static float coef_ram[PHASE_MAX_FIR_TAPS];   /* DTCM copy of the Flash coefficients */
    static float st_i[PHASE_IIR_STAGES * 2U];

    for (uint32_t i = 0; i < BUF_HALF; i++) {
        in_b[i] = (i < BUF_HALF / 2U) ? 0.85f : -0.85f;
    }

    printf("\n=== Chapter 3 FIR vs IIR Benchmark (N=%u @ 216 MHz, fs=48 kHz) ===\n",
           (unsigned)BUF_HALF);
    static const ch1_mode_t bench_firs[] = { CH1_RECT31, CH1_REMEZ63, CH1_REMEZ127 };
    for (uint32_t j = 0; j < 6U; j++) {
        const fir_spec_t *s = &k_ch1_firs[bench_firs[j % 3U]];
        const uint32_t in_ram = (j >= 3U);
        arm_fir_instance_f32 inst;
        memset(st_f, 0, sizeof(st_f));
        memcpy(coef_ram, s->coeffs, s->taps * sizeof(float));
        arm_fir_init_f32(&inst, s->taps, in_ram ? coef_ram : (float32_t *)s->coeffs,
                         st_f, BUF_HALF);
        arm_fir_f32(&inst, in_b, out_b, BUF_HALF); /* warm up */

        __disable_irq();
        uint32_t t0 = dwt_cycles();
        arm_fir_f32(&inst, in_b, out_b, BUF_HALF);
        uint32_t cyc = dwt_cycles() - t0;
        __enable_irq();

        printf("  FIR %3u taps, coeffs in %s : %5lu cyc  (%3lu.%lu cyc/sample)\n",
               (unsigned)s->taps, in_ram ? "DTCM " : "Flash", (unsigned long)cyc,
               (unsigned long)(cyc / BUF_HALF),
               (unsigned long)((cyc * 10UL / BUF_HALF) % 10UL));
    }

    arm_biquad_cascade_df2T_instance_f32 iir;
    memset(st_i, 0, sizeof(st_i));
    arm_biquad_cascade_df2T_init_f32(&iir, PHASE_IIR_STAGES,
                                     (float32_t *)iir_ellip4_coeffs, st_i);
    arm_biquad_cascade_df2T_f32(&iir, in_b, out_b, BUF_HALF);

    __disable_irq();
    uint32_t t0 = dwt_cycles();
    arm_biquad_cascade_df2T_f32(&iir, in_b, out_b, BUF_HALF);
    uint32_t cyc = dwt_cycles() - t0;
    __enable_irq();

    printf("  IIR 4th-ord  : %5lu cyc  (%3lu.%lu cyc/sample)\n",
           (unsigned long)cyc,
           (unsigned long)(cyc / BUF_HALF),
           (unsigned long)((cyc * 10UL / BUF_HALF) % 10UL));
    printf("===================================================================\n\n");
}

static void print_help(void)
{
    printf("Controls (USART3 115200 8N1 or blue USER button):\n");
    printf("  USER / D : cycle 7 curated oscilloscope demo pairs\n");
    printf("  1..6     : CH1 (PA4) FIR (1:Rect31 2:Rect71 3:Rect127 4:Hann63 5:Remez63 6:Remez127)\n");
    printf("  a..f     : CH2 (PA5) ref (a:Ellip4 b:Butter4 c:Bessel4 d:MinPh64 e:Hann63 f:RawAligned)\n");
    printf("  w        : cycle waveform (100Hz Sq / 200Hz Sq / 100Hz Impulse / 400Hz 3-Harmonic)\n");
    printf("  r        : re-run DWT cycle benchmark (FIR 31/63/127 vs IIR-4)\n");
    printf("  p / h    : print status / show this help\n\n");
}

/* ---------- Public entry points ---------- */

void app_fir_phase_init(void)
{
    dwt_init();
    init_harm3_lut();

    printf("\n\n=== NUCLEO-F767ZI Chapter 3 Dual-DAC Linear-Phase FIR vs IIR Lab ===\n");
    printf("  fs=48000 Hz, fc=2400 Hz, DC-coupled simultaneous 12-bit DAC\n");
    printf("  PA4 (CN7 pin 17 / D24) : CH1 (Linear-phase FIR)\n");
    printf("  PA5 (CN7 pin 10 / D13) : CH2 (IIR / Min-Phase / Hann / Aligned Raw)\n");

    run_benchmark();
    print_help();

    g_demo_idx = 0;
    const demo_scene_t *d = &k_demos[0];
    printf("[DEMO 1/%u] %s\n", (unsigned)DEMO_COUNT, d->title);
    configure_filters_unsafe(d->ch1, d->ch2, d->wave);
    fill_block(&g_dac_buf[0], BUF_HALF);
    fill_block(&g_dac_buf[BUF_HALF], BUF_HALF);

    hdma_dac1.XferHalfCpltCallback = dma_half_cb;
    hdma_dac1.XferCpltCallback = dma_full_cb;
    hdma_dac1.XferErrorCallback = dma_err_cb;
    if (HAL_DMA_Start_IT(&hdma_dac1, (uint32_t)g_dac_buf, (uint32_t)&DAC->DHR12RD, BUF_LEN) != HAL_OK) {
        Error_Handler();
    }

    DAC->DHR12RD = g_dac_buf[0];
    DAC->SR = DAC_SR_DMAUDR1 | DAC_SR_DMAUDR2;
    SET_BIT(DAC->CR, DAC_CR_DMAEN1 | DAC_CR_EN1 | DAC_CR_EN2);

    if (HAL_TIM_Base_Start(&htim6) != HAL_OK) {
        Error_Handler();
    }
    print_status();
}

void app_fir_phase_loop(void)
{
    static uint32_t last_led_tick = 0;
    static uint32_t last_btn_tick = 0;
    static uint8_t  prev_btn = 0;
    uint32_t now = HAL_GetTick();

    if (now - last_led_tick >= 250U) {
        last_led_tick = now;
        HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
    }

    /* Non-blocking blue USER button cycles curated demo scenes */
    uint8_t btn = (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 180U)) {
        last_btn_tick = now;
        g_demo_idx = (g_demo_idx + 1U) % DEMO_COUNT;
        const demo_scene_t *d = &k_demos[g_demo_idx];
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        printf("\n[DEMO %u/%u] %s\n", (unsigned)(g_demo_idx + 1U), (unsigned)DEMO_COUNT, d->title);
        configure_safe(d->ch1, d->ch2, d->wave);
    }
    prev_btn = btn;

    uint8_t ch = 0;
    if (HAL_UART_Receive(&huart3, &ch, 1, 0) == HAL_OK) {
        if (ch >= '1' && ch <= '6') {
            configure_safe((ch1_mode_t)(ch - '1'), g_ch2_mode, g_wave_mode);
        } else if (ch >= 'a' && ch <= 'f') {
            configure_safe(g_ch1_mode, (ch2_mode_t)(ch - 'a'), g_wave_mode);
        } else if (ch == 'w' || ch == 'W') {
            wave_mode_t next = (wave_mode_t)((g_wave_mode + 1U) % WAVE_COUNT);
            configure_safe(g_ch1_mode, g_ch2_mode, next);
        } else if (ch == 'D') {
            g_demo_idx = (g_demo_idx + 1U) % DEMO_COUNT;
            const demo_scene_t *d = &k_demos[g_demo_idx];
            printf("\n[DEMO %u/%u] %s\n", (unsigned)(g_demo_idx + 1U), (unsigned)DEMO_COUNT, d->title);
            configure_safe(d->ch1, d->ch2, d->wave);
        } else if (ch == 'r' || ch == 'R') {
            run_benchmark();
        } else if (ch == 'p' || ch == 'P') {
            print_status();
        } else if (ch == 'h' || ch == 'H' || ch == '?') {
            print_help();
        }
    }
}
