#include "app_fft_lab.h"
#include "fft_lab.h"

#include "dac.h"
#include "main.h"
#include "tim.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/*
 * Dual simultaneous 12-bit DAC @ exact 48,000 Hz (TIM6 ARR = 2249).
 * Circular 256-sample DMA buffer -> exact 187.500 Hz periodic waveform (5.333 ms/cycle)
 * with ZERO CPU overhead during steady-state playback!
 *   PA4 (CN7 pin 17 / D24) : CH1 (DAC_OUT1, lower 16 bits of DHR12RD)
 *   PA5 (CN7 pin 10 / D13) : CH2 (DAC_OUT2, upper 16 bits of DHR12RD)
 */

#define DAC_MID         2048
#define DAC_AMP         1450    /* ~1.17 V peak around 1.65 V (0.48..2.82 V linear range) */

extern DMA_HandleTypeDef hdma_dac1;

/* Exact 1-period circular DMA buffer in SRAM (256 x 32-bit packed dual DAC words) */
static uint32_t         g_dac_buf[FFT_LAB_WAVE_N];
static float            g_ch1_wave[FFT_LAB_WAVE_N];
static float            g_ch2_wave[FFT_LAB_WAVE_N];
static fft_wave_stats_t g_stats;

static fft_demo_t       g_demo = DEMO_SQ_PARTIAL;
static const uint16_t   k_harm_steps[] = { 1U, 2U, 3U, 5U, 9U, 15U, 31U };
static uint32_t         g_harm_idx = 3U;    /* Default K = 5 harmonics */

/* ---------- UART printf hook (USART3 -> ST-LINK Virtual COM 115200 8N1) ---------- */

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

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55U;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint16_t float_to_dac12(float x)
{
    int32_t v = DAC_MID + (int32_t)lroundf(x * (float)DAC_AMP);
    if (v < 0)    v = 0;
    if (v > 4095) v = 4095;
    return (uint16_t)v;
}

static void dma_err_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
}

static void print_wave_status(void)
{
    const float v_scale = (float)DAC_AMP * (3.3f / 4096.0f);
    printf("\n[DEMO %u/%u] %s\n",
           (unsigned)(g_demo + 1U),
           (unsigned)DEMO_COUNT,
           k_fft_demo_titles[g_demo]);
    if (g_demo == DEMO_SQ_PARTIAL || g_demo == DEMO_SAW_PARTIAL) {
        printf("  Harmonics K = %u (use '+' / '-' to adjust K = 1..31)\n",
               (unsigned)k_harm_steps[g_harm_idx]);
    }
    printf("  CH1 (PA4): %-34s | RMS=%.3f V, Peak=%.3f V, CF=%.2f (%.1f dB)\n",
           k_fft_demo_ch1[g_demo],
           (double)(g_stats.ch1_rms * v_scale),
           (double)(g_stats.ch1_peak * v_scale),
           (double)g_stats.ch1_cf,
           (double)(20.0f * log10f(g_stats.ch1_cf + 1e-6f)));
    printf("  CH2 (PA5): %-34s | RMS=%.3f V, Peak=%.3f V, CF=%.2f (%.1f dB)\n",
           k_fft_demo_ch2[g_demo],
           (double)(g_stats.ch2_rms * v_scale),
           (double)(g_stats.ch2_peak * v_scale),
           (double)g_stats.ch2_cf,
           (double)(20.0f * log10f(g_stats.ch2_cf + 1e-6f)));
}

static void load_demo(fft_demo_t demo)
{
    g_demo = demo;
    fft_lab_build_wave(g_demo, k_harm_steps[g_harm_idx], g_ch1_wave, g_ch2_wave, &g_stats);

    /* Update packed 32-bit circular DMA buffer atomically per sample */
    for (uint32_t i = 0U; i < FFT_LAB_WAVE_N; i++) {
        uint16_t d1 = float_to_dac12(g_ch1_wave[i]);
        uint16_t d2 = float_to_dac12(g_ch2_wave[i]);
        g_dac_buf[i] = ((uint32_t)d2 << 16) | (uint32_t)d1;
    }
    print_wave_status();
}

static void print_help(void)
{
    printf("\nControls (USART3 115200 8N1 or Blue USER Button):\n");
    printf("  USER / D : Cycle 7 dual-DAC oscilloscope demos (187.5 Hz, 5.333 ms/period)\n");
    printf("  1 .. 7   : Jump directly to demo 1..7:\n");
    for (uint32_t i = 0U; i < DEMO_COUNT; i++) {
        printf("             %lu: %s\n", (unsigned long)(i + 1U), k_fft_demo_titles[i]);
    }
    printf("  + / -    : Increase / decrease harmonic count K (1,2,3,5,9,15,31) in Demos 1 & 5\n");
    printf("  b        : Run Benchmark 1 (DFT vs Radix-2 vs CMSIS CFFT vs RFFT f32/q15)\n");
    printf("  d        : Run Benchmark 2 (Two 256-pt Real FFTs packed in One CFFT)\n");
    printf("  o        : Run Benchmark 3 (Direct FIR vs OLA FFT Convolution Crossover)\n");
    printf("  a        : Run ALL 3 Cortex-M7 DWT->CYCCNT benchmarks\n");
    printf("  p        : Print current waveform status & RMS/Crest-Factor stats\n");
    printf("  h / ?    : Show this help\n");
}

static void run_all_benchmarks(void)
{
    fft_lab_run_fft_bench();
    fft_lab_run_dual_real_bench();
    fft_lab_run_ola_bench();
}

void app_fft_lab_init(void)
{
    dwt_init();

    printf("\n\n=== NUCLEO-F767ZI Chapter 6: DFT/FFT Benchmarks & Fourier Synthesis Lab ===\n");
    printf("  CPU: Cortex-M7 @ %lu MHz | DAC: fs=48000 Hz, N=256 (f0=187.5 Hz, T=5.333 ms)\n",
           (unsigned long)(SystemCoreClock / 1000000UL));
    printf("  PA4 (CN7 pin 17 / D24) : CH1 (DC-coupled 12-bit DAC)\n");
    printf("  PA5 (CN7 pin 10 / D13) : CH2 (DC-coupled 12-bit DAC)\n");

    /* Run all 3 Chapter 6 benchmarks on boot before starting continuous waveform playback */
    run_all_benchmarks();
    print_help();

    /* Load Demo 1 and start zero-CPU circular DMA to dual DAC */
    load_demo(DEMO_SQ_PARTIAL);

    hdma_dac1.XferHalfCpltCallback = NULL;
    hdma_dac1.XferCpltCallback = NULL;
    hdma_dac1.XferErrorCallback = dma_err_cb;
    if (HAL_DMA_Start_IT(&hdma_dac1, (uint32_t)g_dac_buf, (uint32_t)&DAC->DHR12RD, FFT_LAB_WAVE_N) != HAL_OK) {
        Error_Handler();
    }

    DAC->DHR12RD = g_dac_buf[0];
    DAC->SR = DAC_SR_DMAUDR1 | DAC_SR_DMAUDR2;
    SET_BIT(DAC->CR, DAC_CR_DMAEN1 | DAC_CR_EN1 | DAC_CR_EN2);

    if (HAL_TIM_Base_Start(&htim6) != HAL_OK) {
        Error_Handler();
    }
}

void app_fft_lab_loop(void)
{
    static uint32_t last_led_tick = 0U;
    static uint32_t last_btn_tick = 0U;
    static uint8_t  prev_btn = 0U;
    uint32_t now = HAL_GetTick();

    if (now - last_led_tick >= 250U) {
        last_led_tick = now;
        HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
    }

    /* Non-blocking blue USER button cycles the 7 oscilloscope demos */
    uint8_t btn = (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 180U)) {
        last_btn_tick = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        load_demo((fft_demo_t)((g_demo + 1U) % DEMO_COUNT));
    }
    prev_btn = btn;

    /* Non-blocking single-char UART CLI */
    uint8_t ch = 0U;
    if (HAL_UART_Receive(&huart3, &ch, 1, 0) == HAL_OK) {
        if (ch >= '1' && ch <= ('0' + (uint8_t)DEMO_COUNT)) {
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
            load_demo((fft_demo_t)(ch - '1'));
        } else if (ch == 'D') {
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
            load_demo((fft_demo_t)((g_demo + 1U) % DEMO_COUNT));
        } else if (ch == '+' || ch == '=') {
            uint32_t n_steps = (uint32_t)(sizeof(k_harm_steps) / sizeof(k_harm_steps[0]));
            if (g_harm_idx + 1U < n_steps) g_harm_idx++;
            load_demo(g_demo);
        } else if (ch == '-' || ch == '_') {
            if (g_harm_idx > 0U) g_harm_idx--;
            load_demo(g_demo);
        } else if (ch == 'b' || ch == 'B') {
            fft_lab_run_fft_bench();
        } else if (ch == 'd') {
            fft_lab_run_dual_real_bench();
        } else if (ch == 'o' || ch == 'O') {
            fft_lab_run_ola_bench();
        } else if (ch == 'a' || ch == 'A') {
            run_all_benchmarks();
        } else if (ch == 'p' || ch == 'P') {
            print_wave_status();
        } else if (ch == 'h' || ch == 'H' || ch == '?') {
            print_help();
        }
    }
}
