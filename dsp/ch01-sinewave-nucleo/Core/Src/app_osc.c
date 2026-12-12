#include "app_osc.h"

#include "dac.h"
#include "main.h"
#include "tim.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* TIM6: 108 MHz / (0 + 1) / (2249 + 1) = 48000 Hz exact */
#define SAMPLE_RATE     48000.0
#define DAC_MID         2048
#define DAC_AMP         1800    /* Keep inside 0..4095 to avoid output buffer clipping */
#define BUF_HALF        128
#define BUF_LEN         (BUF_HALF * 2)

typedef enum {
    OSC_DIRECT_F32 = 0,
    OSC_COUPLED_F32,
    OSC_DIRECT_Q14,
    OSC_COUPLED_Q14,
    OSC_SINF_REF,
    OSC_MODE_COUNT
} osc_mode_t;

static const char *mode_names[OSC_MODE_COUNT] = {
    "Direct Form (float32)",
    "Gordon-Smith Coupled (float32)",
    "Direct Form (fixed Q14)",
    "Gordon-Smith Coupled (fixed Q14)",
    "libm sinf() reference"
};

typedef struct {
    osc_mode_t mode;
    float freq_hz;

    /* Direct Form float32: y[n] = c2 * y[n-1] - y[n-2] */
    float df_c2;
    float df_y1;
    float df_y2;

    /* Gordon-Smith Coupled float32: x -= e*y; y += e*x */
    float gs_e;
    float gs_x;
    float gs_y;

    /* Direct Form fixed-point (Q14 coeff, Q15 state) */
    int32_t df_c2_q14;
    int32_t df_y1_q15;
    int32_t df_y2_q15;

    /* Gordon-Smith Coupled fixed-point (Q14 coeff, Q15 state) */
    int32_t gs_e_q14;
    int32_t gs_x_q15;
    int32_t gs_y_q15;

    /* sinf() phase accumulator */
    float phase;
    float phase_inc;
} osc_state_t;

static uint16_t dac_buf[BUF_LEN];
static osc_state_t g_osc;
static volatile uint32_t g_last_block_cycles = 0;
static volatile uint32_t g_block_count = 0;

/* Stepped sweep state (100 Hz -> 20 kHz, useful with DISCO Line-In) */
static uint8_t g_sweep_en = 0;
static uint32_t g_sweep_idx = 0;
static uint32_t g_sweep_tick = 0;

static const float k_preset_freqs[] = {20.0f, 100.0f, 440.0f, 1000.0f, 5000.0f};
static const float k_sweep_freqs[] = {
    100.0f, 200.0f, 500.0f, 1000.0f, 2000.0f,
    3000.0f, 4000.0f, 4500.0f, 4800.0f, 4950.0f, 5000.0f, 5050.0f, 5200.0f, 5500.0f,
    6000.0f, 8000.0f, 10000.0f, 15000.0f, 20000.0f
};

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

/* ---------- DWT cycle counter (Cortex-M7) ---------- */

#define DWT_LAR_REG     (*(volatile uint32_t *)0xE0001FB0U)

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT_LAR_REG = 0xC5ACCE55U;   /* Unlock DWT on Cortex-M7 */
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t dwt_cycles(void)
{
    return DWT->CYCCNT;
}

/* ---------- Oscillator setup & block generation ---------- */

static inline uint16_t float_to_dac(float v)
{
    int32_t code = DAC_MID + (int32_t)(v * (float)DAC_AMP);
    if (code < 0) code = 0;
    if (code > 4095) code = 4095;
    return (uint16_t)code;
}

static inline uint16_t q14_to_dac(int32_t q14)
{
    /* q14 nominal range [-16384, +16384] */
    int32_t code = DAC_MID + ((q14 * DAC_AMP) >> 14);
    if (code < 0) code = 0;
    if (code > 4095) code = 4095;
    return (uint16_t)code;
}

static void osc_configure(osc_state_t *osc, osc_mode_t mode, float freq_hz)
{
    double w = 2.0 * M_PI * (double)freq_hz / SAMPLE_RATE;
    double c2 = 2.0 * cos(w);
    double e = 2.0 * sin(w * 0.5);

    osc->mode = mode;
    osc->freq_hz = freq_hz;

    /* Direct Form float32: start with cos(0)=1, cos(-w)=cos(w) */
    osc->df_c2 = (float)c2;
    osc->df_y1 = (float)cos(w);
    osc->df_y2 = 1.0f;

    /* Gordon-Smith Coupled float32: x[0]=1, y[0]=e/2 */
    osc->gs_e = (float)e;
    osc->gs_x = 1.0f;
    osc->gs_y = (float)(e * 0.5);

    /* Direct Form fixed Q14 coeff & Q14 state (amp = 16384 for 2x headroom) */
    osc->df_c2_q14 = (int32_t)lround(c2 * 16384.0);
    osc->df_y1_q15 = (int32_t)lround(cos(w) * 16384.0);
    osc->df_y2_q15 = 16384;

    /* Gordon-Smith Coupled fixed Q14 coeff & Q14 state */
    osc->gs_e_q14 = (int32_t)lround(e * 16384.0);
    osc->gs_x_q15 = 16384;
    osc->gs_y_q15 = (int32_t)lround(e * 0.5 * 16384.0);

    /* sinf() reference */
    osc->phase = 0.0f;
    osc->phase_inc = (float)w;
}

static void osc_fill_block(osc_state_t *osc, uint16_t *dst, uint32_t len)
{
    switch (osc->mode) {
    case OSC_DIRECT_F32: {
        float c2 = osc->df_c2;
        float y1 = osc->df_y1;
        float y2 = osc->df_y2;
        for (uint32_t i = 0; i < len; i++) {
            float y0 = c2 * y1 - y2;
            y2 = y1;
            y1 = y0;
            dst[i] = float_to_dac(y0);
        }
        osc->df_y1 = y1;
        osc->df_y2 = y2;
        break;
    }

    case OSC_COUPLED_F32: {
        float e = osc->gs_e;
        float x = osc->gs_x;
        float y = osc->gs_y;
        for (uint32_t i = 0; i < len; i++) {
            dst[i] = float_to_dac(x);
            x = x - e * y;
            y = y + e * x;
        }
        osc->gs_x = x;
        osc->gs_y = y;
        break;
    }

    case OSC_DIRECT_Q14: {
        int32_t c2 = osc->df_c2_q14;
        int32_t y1 = osc->df_y1_q15;
        int32_t y2 = osc->df_y2_q15;
        for (uint32_t i = 0; i < len; i++) {
            int32_t prod = (int32_t)(((int64_t)c2 * y1 + (1 << 13)) >> 14);
            int32_t y0 = __SSAT(prod - y2, 16);
            y2 = y1;
            y1 = y0;
            dst[i] = q14_to_dac(y0);
        }
        osc->df_y1_q15 = y1;
        osc->df_y2_q15 = y2;
        break;
    }

    case OSC_COUPLED_Q14: {
        int32_t e = osc->gs_e_q14;
        int32_t x = osc->gs_x_q15;
        int32_t y = osc->gs_y_q15;
        for (uint32_t i = 0; i < len; i++) {
            dst[i] = q14_to_dac(x);
            int32_t dx = (e * y + (1 << 13)) >> 14;
            x = __SSAT(x - dx, 16);
            int32_t dy = (e * x + (1 << 13)) >> 14;
            y = __SSAT(y + dy, 16);
        }
        osc->gs_x_q15 = x;
        osc->gs_y_q15 = y;
        break;
    }

    case OSC_SINF_REF:
    default: {
        float ph = osc->phase;
        float inc = osc->phase_inc;
        const float two_pi = (float)(2.0 * M_PI);
        for (uint32_t i = 0; i < len; i++) {
            dst[i] = float_to_dac(sinf(ph));
            ph += inc;
            if (ph >= two_pi) {
                ph -= two_pi;
            }
        }
        osc->phase = ph;
        break;
    }
    }
}

/* ---------- HAL DAC DMA double-buffer callbacks ---------- */

void HAL_DAC_ConvHalfCpltCallbackCh1(DAC_HandleTypeDef *hdac_ptr)
{
    (void)hdac_ptr;
    uint32_t t0 = dwt_cycles();
    osc_fill_block(&g_osc, &dac_buf[0], BUF_HALF);
    g_last_block_cycles = dwt_cycles() - t0;
    g_block_count++;
}

void HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef *hdac_ptr)
{
    (void)hdac_ptr;
    uint32_t t0 = dwt_cycles();
    osc_fill_block(&g_osc, &dac_buf[BUF_HALF], BUF_HALF);
    g_last_block_cycles = dwt_cycles() - t0;
    g_block_count++;
}

/* ---------- Console helpers & benchmark ---------- */

static void set_osc_safe(osc_mode_t mode, float freq_hz)
{
    __disable_irq();
    osc_configure(&g_osc, mode, freq_hz);
    __enable_irq();

    printf("[OSC] mode=%d (%s), freq=%ld Hz, last_block=%lu cyc (%lu.%lu cyc/sample)\n",
           (int)mode + 1,
           mode_names[mode],
           (long)lroundf(freq_hz),
           (unsigned long)g_last_block_cycles,
           (unsigned long)(g_last_block_cycles / BUF_HALF),
           (unsigned long)((g_last_block_cycles * 10UL / BUF_HALF) % 10UL));
}

static void run_benchmark(void)
{
    static uint16_t bench_buf[BUF_HALF];
    osc_state_t tmp;

    printf("\n=== Chapter 1 Oscillator Benchmark (N=%d @ 216 MHz, f=1000 Hz) ===\n", BUF_HALF);
    for (int m = 0; m < OSC_MODE_COUNT; m++) {
        osc_configure(&tmp, (osc_mode_t)m, 1000.0f);
        /* Warm up instruction cache */
        osc_fill_block(&tmp, bench_buf, BUF_HALF);

        __disable_irq();
        uint32_t t0 = dwt_cycles();
        osc_fill_block(&tmp, bench_buf, BUF_HALF);
        uint32_t cyc = dwt_cycles() - t0;
        __enable_irq();

        printf("  [%d] %-34s : %5lu cyc  (%3lu.%lu cyc/sample)\n",
               m + 1,
               mode_names[m],
               (unsigned long)cyc,
               (unsigned long)(cyc / BUF_HALF),
               (unsigned long)((cyc * 10UL / BUF_HALF) % 10UL));
    }
    printf("===================================================================\n\n");
}

static void print_help(void)
{
    printf("Keys (115200 8N1) or press blue USER button:\n");
    printf("  1..5 : select oscillator mode\n");
    printf("  a..e : preset freq (a=20Hz, b=100Hz, c=440Hz, d=1kHz, e=5kHz)\n");
    printf("  s    : toggle stepped sweep (100Hz..20kHz, 1s/step)\n");
    printf("  r    : re-run DWT cycle benchmark\n");
    printf("  h    : show this help\n\n");
}

/* ---------- Public entry points called from main.c ---------- */

void app_osc_init(void)
{
    dwt_init();

    printf("\n\nNUCLEO-F767ZI Chapter 1 DAC Sine Generator (PA4 / CN7 pin 17 / D24, fs=48 kHz)\n");
    run_benchmark();
    print_help();

    osc_configure(&g_osc, OSC_COUPLED_F32, 1000.0f);
    osc_fill_block(&g_osc, &dac_buf[0], BUF_LEN);

    if (HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_1, (uint32_t *)dac_buf, BUF_LEN, DAC_ALIGN_12B_R) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_Base_Start(&htim6) != HAL_OK) {
        Error_Handler();
    }

    set_osc_safe(g_osc.mode, g_osc.freq_hz);
}

void app_osc_loop(void)
{
    static uint32_t last_led_tick = 0;
    static uint8_t prev_btn = 0;
    uint32_t now = HAL_GetTick();

    /* Heartbeat on green LD1 (2 Hz) */
    if (now - last_led_tick >= 250U) {
        last_led_tick = now;
        HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
    }

    /* Blue USER button (PC13, active high on NUCLEO-F767ZI) cycles mode */
    uint8_t btn = (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin) == GPIO_PIN_SET);
    if (btn && !prev_btn) {
        HAL_Delay(20);
        if (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin) == GPIO_PIN_SET) {
            osc_mode_t next = (osc_mode_t)((g_osc.mode + 1) % OSC_MODE_COUNT);
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
            set_osc_safe(next, g_osc.freq_hz);
        }
    }
    prev_btn = btn;

    /* Optional stepped frequency sweep (1 second per frequency) */
    if (g_sweep_en && (now - g_sweep_tick >= 1000U)) {
        g_sweep_tick = now;
        g_sweep_idx = (g_sweep_idx + 1U) % (sizeof(k_sweep_freqs) / sizeof(k_sweep_freqs[0]));
        set_osc_safe(g_osc.mode, k_sweep_freqs[g_sweep_idx]);
    }

    /* Non-blocking single-char UART command poll */
    uint8_t ch = 0;
    if (HAL_UART_Receive(&huart3, &ch, 1, 0) == HAL_OK) {
        if (ch >= '1' && ch <= '5') {
            set_osc_safe((osc_mode_t)(ch - '1'), g_osc.freq_hz);
        } else if (ch >= 'a' && ch <= 'e') {
            g_sweep_en = 0;
            set_osc_safe(g_osc.mode, k_preset_freqs[ch - 'a']);
        } else if (ch == 's' || ch == 'S') {
            g_sweep_en = !g_sweep_en;
            g_sweep_idx = 0;
            g_sweep_tick = now;
            printf("[SWEEP] %s\n", g_sweep_en ? "ON" : "OFF");
            if (g_sweep_en) {
                set_osc_safe(g_osc.mode, k_sweep_freqs[0]);
            }
        } else if (ch == 'r' || ch == 'R') {
            run_benchmark();
        } else if (ch == 'h' || ch == 'H') {
            print_help();
        }
    }
}
