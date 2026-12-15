#include "app_osc.h"

#include "dac.h"
#include "main.h"
#include "osc_core.h"
#include "tim.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>

/* TIM6: 108 MHz / (0 + 1) / (2249 + 1) = 48000 Hz exact */
#define BUF_HALF        128U
#define BUF_LEN         (BUF_HALF * 2U)
#define BENCH_SAMPLES   1000000UL

extern DMA_HandleTypeDef hdma_dac1;

/* 32-bit packed circular dual-DAC buffer: (PA5 << 16) | PA4 */
static uint32_t g_dac_buf[BUF_LEN];
static osc_core_t g_osc;
static volatile uint32_t g_last_block_cycles = 0U;
static volatile uint32_t g_block_count = 0U;
static volatile uint32_t g_underruns = 0U;
static volatile uint32_t g_bench_sink = 0U;
static uint8_t g_streaming = 0U;

/* Stepped sweep state (100 Hz -> 20 kHz, 1 s per step) */
static uint8_t g_sweep_en = 0U;
static uint32_t g_sweep_idx = 0U;
static uint32_t g_sweep_tick = 0U;

static const float k_preset_freqs[] = {
    20.0f, 60.0f, 100.0f, 440.0f, 1000.0f, 5000.0f
};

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
    DWT_LAR_REG = 0xC5ACCE55U;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t dwt_cycles(void)
{
    return DWT->CYCCNT;
}

/* ---------- Dual-DAC DMA half/complete callbacks ---------- */

static void fill_half_buffer(uint32_t *dst)
{
    uint32_t t0 = dwt_cycles();
    osc_core_fill_dual(&g_osc, dst, BUF_HALF);
    g_last_block_cycles = dwt_cycles() - t0;
    g_block_count++;

    if (DAC->SR & DAC_SR_DMAUDR1) {
        g_underruns++;
        DAC->SR = DAC_SR_DMAUDR1;
        HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
    }
}

static void dma_half_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    fill_half_buffer(&g_dac_buf[0]);
}

static void dma_full_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    fill_half_buffer(&g_dac_buf[BUF_HALF]);
}

static void dma_err_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
}

/* ---------- Console helpers & 1,000,000-sample DWT benchmark ---------- */

static void print_status(void)
{
    uint32_t blk_cyc = g_last_block_cycles;
    uint32_t cps_x10 = (uint32_t)(((uint64_t)blk_cyc * 10ULL) / BUF_HALF);

    printf("[OSC] f=%ld Hz | PA4=%s | PA5=[%d] %s | blk=%lu cyc (%lu.%lu cyc/samp) | udr=%lu\n",
           (long)lroundf(g_osc.freq_hz),
           dds_wave_name(g_osc.dds_wave),
           (int)g_osc.mode,
           osc_mode_name(g_osc.mode),
           (unsigned long)blk_cyc,
           (unsigned long)(cps_x10 / 10U),
           (unsigned long)(cps_x10 % 10U),
           (unsigned long)g_underruns);
}

static void set_osc_safe(dds_wave_t dds_wave, osc_mode_t mode, float freq_hz)
{
    __disable_irq();
    osc_core_configure(&g_osc, dds_wave, mode, freq_hz);
    __enable_irq();

    print_status();
}

static void cycle_dds_wave(void)
{
    dds_wave_t next = (dds_wave_t)((g_osc.dds_wave + 1U) % DDS_WAVE_COUNT);
    __disable_irq();
    osc_core_set_dds_wave(&g_osc, next);
    __enable_irq();

    printf("[PA4] %s\n", dds_wave_name(next));
}

static void print_bench_line(const char *tag, const char *name, uint32_t cyc)
{
    uint32_t ms_x10 = (uint32_t)(((uint64_t)cyc * 10ULL) / 216000ULL);
    uint32_t cps_x10 = (uint32_t)(((uint64_t)cyc * 10ULL) / BENCH_SAMPLES);

    printf("  %s %-26s : %9lu cyc | %4lu.%lu ms | %3lu.%lu cyc/samp\n",
           tag,
           name,
           (unsigned long)cyc,
           (unsigned long)(ms_x10 / 10U),
           (unsigned long)(ms_x10 % 10U),
           (unsigned long)(cps_x10 / 10U),
           (unsigned long)(cps_x10 % 10U));
}

static void run_benchmark(void)
{
    if (g_streaming) {
        HAL_TIM_Base_Stop(&htim6);
    }

    printf("\n=== Chapter 1 Oscillator Benchmark (%lu samples @ 216 MHz, f=1000 Hz) ===\n",
           (unsigned long)BENCH_SAMPLES);

    for (uint32_t m = 0U; m < OSC_MODE_COUNT; m++) {
        /* Warm up instruction cache */
        g_bench_sink ^= osc_core_bench_pa5((osc_mode_t)m, 1000.0f, 1024U);

        uint32_t t0 = dwt_cycles();
        g_bench_sink ^= osc_core_bench_pa5((osc_mode_t)m, 1000.0f, BENCH_SAMPLES);
        uint32_t cyc = dwt_cycles() - t0;

        char tag[8];
        snprintf(tag, sizeof(tag), "[%lu]", (unsigned long)m);
        print_bench_line(tag, osc_mode_name((osc_mode_t)m), cyc);
    }

    printf("--- PA4 DDS Reference (32-bit Phase Accumulator) ---\n");
    for (uint32_t w = 0U; w < DDS_WAVE_COUNT; w++) {
        g_bench_sink ^= osc_core_bench_dds((dds_wave_t)w, 1000.0f, 1024U);

        uint32_t t0 = dwt_cycles();
        g_bench_sink ^= osc_core_bench_dds((dds_wave_t)w, 1000.0f, BENCH_SAMPLES);
        uint32_t cyc = dwt_cycles() - t0;

        print_bench_line("[W]", dds_wave_name((dds_wave_t)w), cyc);
    }
    printf("==========================================================================\n\n");

    if (g_streaming) {
        HAL_TIM_Base_Start(&htim6);
    }
}

static void print_help(void)
{
    printf("Controls (USART3 115200 8N1 or blue USER button):\n");
    printf("  0..9       : Select PA5 oscillator (0:sinf, 1:DF-Q15, 2:Rot-Q15, 3:GS-Q15t, 4:GS-Q15r,\n");
    printf("               5:DF-Q31, 6:GS-Q31, 7:DF-f32, 8:GS-f32, 9:GS-f64)\n");
    printf("  USER btn   : Cycle PA5 algorithm (0..9)\n");
    printf("  w          : Cycle PA4 DDS reference (Square / Sawtooth / 16384 Sine LUT)\n");
    printf("  a..f       : Preset freq (a=20Hz, b=60Hz, c=100Hz, d=440Hz, e=1kHz, f=5kHz)\n");
    printf("  s          : Toggle stepped sweep (100Hz..20kHz, 1s/step)\n");
    printf("  r          : Re-run 1,000,000-sample DWT cycle benchmark\n");
    printf("  p          : Print current status\n");
    printf("  h / ?      : Show this help\n\n");
}

/* ---------- Public entry points called from main.c ---------- */

void app_osc_init(void)
{
    dwt_init();

    printf("\n\n=== NUCLEO-F767ZI Chapter 1 Dual-DAC Oscillator Lab (fs=48 kHz) ===\n");
    printf("  PA4 (CN7 pin 17 / D24) : 32-bit DDS reference (trigger/XY/comparison)\n");
    printf("  PA5 (CN7 pin 10 / D13) : 10 recursive / trig oscillator algorithms\n");

    run_benchmark();
    print_help();

    osc_core_configure(&g_osc, DDS_SQUARE, OSC_GS_Q31, 1000.0f);
    osc_core_fill_dual(&g_osc, g_dac_buf, BUF_LEN);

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
    g_streaming = 1U;

    print_status();
}

void app_osc_loop(void)
{
    static uint32_t last_led_tick = 0U;
    static uint8_t prev_btn = 0U;
    static uint32_t last_btn_tick = 0U;
    uint32_t now = HAL_GetTick();

    /* Heartbeat on green LD1 (2 Hz) */
    if (now - last_led_tick >= 250U) {
        last_led_tick = now;
        HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
    }

    /* Non-blocking blue USER button (PC13) cycles PA5 mode 0..9 */
    uint8_t btn = (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 150U)) {
        last_btn_tick = now;
        osc_mode_t next = (osc_mode_t)((g_osc.mode + 1U) % OSC_MODE_COUNT);
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        set_osc_safe(g_osc.dds_wave, next, g_osc.freq_hz);
    }
    prev_btn = btn;

    /* Optional stepped frequency sweep (1 second per frequency) */
    if (g_sweep_en && (now - g_sweep_tick >= 1000U)) {
        g_sweep_tick = now;
        g_sweep_idx = (g_sweep_idx + 1U) % (sizeof(k_sweep_freqs) / sizeof(k_sweep_freqs[0]));
        set_osc_safe(g_osc.dds_wave, g_osc.mode, k_sweep_freqs[g_sweep_idx]);
    }

    /* Non-blocking single-char UART command poll */
    uint8_t ch = 0U;
    if (HAL_UART_Receive(&huart3, &ch, 1, 0) == HAL_OK) {
        if (ch >= '0' && ch <= '9') {
            set_osc_safe(g_osc.dds_wave, (osc_mode_t)(ch - '0'), g_osc.freq_hz);
        } else if (ch >= 'a' && ch <= 'f') {
            g_sweep_en = 0U;
            set_osc_safe(g_osc.dds_wave, g_osc.mode, k_preset_freqs[ch - 'a']);
        } else if (ch == 'w' || ch == 'W') {
            cycle_dds_wave();
        } else if (ch == 's' || ch == 'S') {
            g_sweep_en = !g_sweep_en;
            g_sweep_idx = 0U;
            g_sweep_tick = now;
            printf("[SWEEP] %s\n", g_sweep_en ? "ON" : "OFF");
            if (g_sweep_en) {
                set_osc_safe(g_osc.dds_wave, g_osc.mode, k_sweep_freqs[0]);
            }
        } else if (ch == 'r' || ch == 'R') {
            run_benchmark();
        } else if (ch == 'p' || ch == 'P') {
            print_status();
        } else if (ch == 'h' || ch == 'H' || ch == '?') {
            print_help();
        }
    }
}
