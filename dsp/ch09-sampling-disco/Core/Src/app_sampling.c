#include "app_sampling.h"
#include "disco_uart_tx.h"
#include "samp_engine.h"
#include "samp_ui.h"

#include "arm_math.h"
#include "main.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_sdram.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* 48 kHz audio + 180 kHz DAC1 (PA4) -> 8 kHz ADC1 (PA6) physical aliasing */
#define AUDIO_FS                BSP_AUDIO_FREQUENCY_48K
#define AUDIO_CHANNELS          2U
#define BLOCK_SIZE              SAMP_AUDIO_BLOCK    /* 256 samples = 5.33 ms @ 48 kHz */
#define HALF_STEREO_LEN         (BLOCK_SIZE * AUDIO_CHANNELS)
#define FULL_STEREO_LEN         (HALF_STEREO_LEN * 2U)
#define SCRATCH_BUFF_SIZE       512U

#define DAC_FS_HZ               180000.0f
#define DAC_HALF_LEN            256U
#define DAC_BUF_LEN             (DAC_HALF_LEN * 2U)
#define DAC_LUT_N               1024U

#define UI_REFRESH_MS           66U     /* ~15 Hz display + sweep update */
#define STATUS_PRINT_MS         2000U

typedef enum {
    BUF_NONE = 0,
    BUF_HALF = 1,
    BUF_FULL = 2
} buf_state_t;

typedef enum {
    INPUT_AUTO = 0,
    INPUT_MIC,
    INPUT_LINEIN,
    INPUT_SEL_COUNT
} input_sel_t;

#define LINEIN_DETECT_THRESH    0.015f
#define LINEIN_ON_BLOCKS        18U
#define LINEIN_OFF_BLOCKS       560U
#define AUDIO_FIFO_SLOTS        4U

extern SAI_HandleTypeDef haudio_in_sai;

/* Audio DMA buffers */
static int32_t  g_scratch[SCRATCH_BUFF_SIZE];
static uint16_t g_rec_buf[FULL_STEREO_LEN];
static uint16_t g_linein_buf[FULL_STEREO_LEN];
static uint16_t g_play_buf[FULL_STEREO_LEN];
static uint16_t g_mic_fifo[AUDIO_FIFO_SLOTS][HALF_STEREO_LEN];
static uint16_t g_line_fifo[AUDIO_FIFO_SLOTS][HALF_STEREO_LEN];
static uint16_t g_zero_stereo[HALF_STEREO_LEN];
static DMA_HandleTypeDef g_hdma_sai_rx;

static float g_in_buf[BLOCK_SIZE];
static float g_line_buf[BLOCK_SIZE];
static float g_out_buf[BLOCK_SIZE];
static float g_dc_x1 = 0.0f, g_dc_y1 = 0.0f;
static float g_line_dc_x1 = 0.0f, g_line_dc_y1 = 0.0f;

static volatile buf_state_t g_tx_state = BUF_NONE;
static volatile uint32_t    g_mic_wr = 0U;
static volatile uint32_t    g_mic_rd = 0U;
static volatile uint32_t    g_mic_overflows = 0U;
static volatile uint32_t    g_mic_underflows = 0U;
static volatile uint32_t    g_line_wr = 0U;
static volatile uint32_t    g_line_rd = 0U;
static volatile uint32_t    g_line_overflows = 0U;
static volatile uint32_t    g_line_underflows = 0U;
static volatile uint32_t    g_overruns = 0;
static uint8_t              g_audio_out_started = 0;
static input_sel_t          g_input_sel = INPUT_AUTO;
static uint8_t              g_active_linein = 0;
static uint32_t             g_line_on_cnt = 0;
static uint32_t             g_line_off_cnt = 0;
static uint8_t              g_volume = 60;
static uint8_t              g_muted = 0;
static uint8_t              g_frozen = 0;
static fb_theme_t           g_theme = FB_THEME_DARK;

/* 9A physical DAC1 (PA4) -> ADC1 (PA6) buffers */
static uint16_t          g_dac_buf[DAC_BUF_LEN];
static float             g_sine_lut[DAC_LUT_N];
static uint32_t          g_dac_phase = 0;
static volatile uint32_t g_dac_phase_inc = 0;

static volatile float    g_adc_ring[SAMP_ALIAS_FFT_N];
static volatile uint32_t g_adc_wr = 0;
static float             g_adc_snap[SAMP_ALIAS_FFT_N];

/* Portable DSP engine */
static samp_engine_t g_samp;

/* UI + button + telemetry state */
static uint8_t  g_lcd_ok = 0;
static uint8_t  g_ui_dirty = 0;
static uint32_t g_last_ui_ms = 0;
static uint32_t g_last_status_ms = 0;
static uint32_t g_last_btn_ms = 0;
static uint8_t  g_btn_prev = 0;
static uint32_t g_last_cycles = 0;

static void dwt_cycle_counter_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55U;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void mic_fifo_push(const uint16_t *src)
{
    if ((uint32_t)(g_mic_wr - g_mic_rd) >= AUDIO_FIFO_SLOTS) {
        g_mic_overflows++;
        return;
    }
    memcpy(g_mic_fifo[g_mic_wr & (AUDIO_FIFO_SLOTS - 1U)], src,
           HALF_STEREO_LEN * sizeof(uint16_t));
    __DMB();
    g_mic_wr++;
}

static void line_fifo_push(const uint16_t *src)
{
    if ((uint32_t)(g_line_wr - g_line_rd) >= AUDIO_FIFO_SLOTS) {
        g_line_overflows++;
        return;
    }
    memcpy(g_line_fifo[g_line_wr & (AUDIO_FIFO_SLOTS - 1U)], src,
           HALF_STEREO_LEN * sizeof(uint16_t));
    __DMB();
    g_line_wr++;
}

static void linein_dma_half_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    line_fifo_push(&g_linein_buf[0]);
}

static void linein_dma_full_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    line_fifo_push(&g_linein_buf[HALF_STEREO_LEN]);
}

void BSP_AUDIO_IN_HalfTransfer_CallBack(void)
{
    mic_fifo_push(&g_rec_buf[0]);
}

void BSP_AUDIO_IN_TransferComplete_CallBack(void)
{
    mic_fifo_push(&g_rec_buf[HALF_STEREO_LEN]);
}

void BSP_AUDIO_OUT_HalfTransfer_CallBack(void)
{
    if (g_tx_state != BUF_NONE) g_overruns++;
    g_tx_state = BUF_HALF;
}

void BSP_AUDIO_OUT_TransferComplete_CallBack(void)
{
    if (g_tx_state != BUF_NONE) g_overruns++;
    g_tx_state = BUF_FULL;
}

void BSP_AUDIO_IN_Error_CallBack(void)  { BSP_LED_On(LED_RED); }
void BSP_AUDIO_OUT_Error_CallBack(void) { BSP_LED_On(LED_RED); }

/* ---- 9A Bare-Metal DAC1 (PA4 @ 180 kHz) + ADC1 (PA6 @ 8 kHz) ---- */

static inline void dac_update_phase_inc(float freq_hz)
{
    double inc = ((double)freq_hz / (double)DAC_FS_HZ) * 4294967296.0;
    g_dac_phase_inc = (uint32_t)inc;
}

static void dac_fill_half(uint16_t *dst)
{
    uint32_t ph = g_dac_phase;
    uint32_t inc = g_dac_phase_inc;

    for (uint32_t i = 0; i < DAC_HALF_LEN; i++) {
        uint32_t idx = ph >> 22;
        uint32_t next = (idx + 1U) & (DAC_LUT_N - 1U);
        float frac = (float)((ph >> 12) & 0x3FFU) * (1.0f / 1024.0f);
        float s = g_sine_lut[idx] + frac * (g_sine_lut[next] - g_sine_lut[idx]);
        int32_t code = 2048 + (int32_t)(1400.0f * s);
        if (code < 0) code = 0;
        if (code > 4095) code = 4095;
        dst[i] = (uint16_t)code;
        ph += inc;
    }
    g_dac_phase = ph;
}

void app_sampling_dac_dma_irq(void)
{
    uint32_t hisr = DMA1->HISR;
    if (hisr & DMA_HISR_HTIF5) {
        DMA1->HIFCR = DMA_HIFCR_CHTIF5;
        dac_fill_half(&g_dac_buf[0]);
    }
    if (hisr & DMA_HISR_TCIF5) {
        DMA1->HIFCR = DMA_HIFCR_CTCIF5;
        dac_fill_half(&g_dac_buf[DAC_HALF_LEN]);
    }
    if (hisr & (DMA_HISR_TEIF5 | DMA_HISR_DMEIF5 | DMA_HISR_FEIF5)) {
        DMA1->HIFCR = DMA_HIFCR_CTEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CFEIF5;
    }
}

void app_sampling_adc_irq(void)
{
    uint32_t sr = ADC1->SR;
    if (sr & ADC_SR_EOC) {
        uint16_t raw = (uint16_t)ADC1->DR;
        uint32_t idx = g_adc_wr & (SAMP_ALIAS_FFT_N - 1U);
        g_adc_ring[idx] = ((float)raw * (1.0f / 2048.0f)) - 1.0f;
        g_adc_wr++;
    }
    if (sr & ADC_SR_OVR) {
        ADC1->SR &= ~ADC_SR_OVR;
    }
}

static void hw_dac_adc_init(void)
{
    for (uint32_t i = 0; i < DAC_LUT_N; i++) {
        g_sine_lut[i] = sinf(2.0f * 3.14159265358979323846f * (float)i / (float)DAC_LUT_N);
    }
    dac_update_phase_inc(g_samp.dac_freq_hz);
    dac_fill_half(&g_dac_buf[0]);
    dac_fill_half(&g_dac_buf[DAC_HALF_LEN]);

    /* Enable peripheral clocks: GPIOA, DMA1, DAC, TIM6, TIM2, ADC1 */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_DACEN | RCC_APB1ENR_TIM6EN | RCC_APB1ENR_TIM2EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;

    /* PA4 (CN14 A1 = DAC_OUT1) & PA6 (CN14 A0 = ADC1_IN6) -> Analog, no pull */
    GPIOA->MODER |= (3U << (4U * 2U)) | (3U << (6U * 2U));
    GPIOA->PUPDR &= ~((3U << (4U * 2U)) | (3U << (6U * 2U)));

    /* ---- DAC1 on PA4 via DMA1_Stream5 (Ch7) + TIM6 @ 180 kHz ---- */
    DMA1_Stream5->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream5->CR & DMA_SxCR_EN) { }
    DMA1->HIFCR = DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 |
                  DMA_HIFCR_CTEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CFEIF5;

    DMA1_Stream5->PAR  = (uint32_t)&DAC->DHR12R1;
    DMA1_Stream5->M0AR = (uint32_t)g_dac_buf;
    DMA1_Stream5->NDTR = DAC_BUF_LEN;
    DMA1_Stream5->CR   = (7U << DMA_SxCR_CHSEL_Pos) |
                         DMA_SxCR_DIR_0 |       /* Mem -> Periph */
                         DMA_SxCR_CIRC |
                         DMA_SxCR_MINC |
                         DMA_SxCR_PSIZE_0 |     /* 16-bit */
                         DMA_SxCR_MSIZE_0 |     /* 16-bit */
                         DMA_SxCR_HTIE |
                         DMA_SxCR_TCIE;
    DMA1_Stream5->FCR  = 0U;

    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    DMA1_Stream5->CR |= DMA_SxCR_EN;

    /* DAC CH1 enabled, output buffer ON (BOFF1=0), TIM6_TRGO (TSEL1=000), DMA enabled */
    DAC->CR = DAC_CR_EN1 | DAC_CR_TEN1 | DAC_CR_DMAEN1;

    /* TIM6: APB1 timer clk = 108 MHz -> PSC=0, ARR=599 => exact 180,000 Hz */
    TIM6->CR1 = 0U;
    TIM6->PSC = 0U;
    TIM6->ARR = 599U;
    TIM6->CR2 = TIM_CR2_MMS_1;      /* Update -> TRGO */
    TIM6->EGR = TIM_EGR_UG;
    TIM6->CR1 = TIM_CR1_CEN;

    /* ---- ADC1 on PA6 (IN6) triggered by TIM2_TRGO @ exact 8,000 Hz ---- */
    ADC->CCR = ADC_CCR_ADCPRE_0;    /* ADCCLK = PCLK2/4 = 27 MHz (<= 36 MHz) */
    ADC1->CR1 = ADC_CR1_EOCIE;
    ADC1->SMPR2 = (3U << 18U);      /* Ch6 sample time = 56 cycles */
    ADC1->SQR1 = 0U;                /* 1 conversion */
    ADC1->SQR3 = 6U;                /* Channel 6 = PA6 */
    ADC1->SR = 0U;
    /* EXTSEL = 0b1011 = TIM2_TRGO on STM32F7, EXTEN = 01 rising edge */
    ADC1->CR2 = ADC_CR2_ADON |
                ADC_CR2_EXTEN_0 |
                ADC_CR2_EXTSEL_3 | ADC_CR2_EXTSEL_1 | ADC_CR2_EXTSEL_0;

    HAL_NVIC_SetPriority(ADC_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(ADC_IRQn);

    /* TIM2: APB1 timer clk = 108 MHz -> PSC=0, ARR=13499 => exact 8,000 Hz */
    TIM2->CR1 = 0U;
    TIM2->PSC = 0U;
    TIM2->ARR = 13499U;
    TIM2->CR2 = TIM_CR2_MMS_1;      /* Update -> TRGO */
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;
}

/* ---- 48 kHz Line-In SAI1_Block_B setup ---- */

static void linein_sai_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    AUDIO_IN_SAIx_CLK_ENABLE();
    AUDIO_IN_SAIx_SD_ENABLE();
    AUDIO_IN_SAIx_DMAx_CLK_ENABLE();

    gpio.Pin = AUDIO_IN_SAIx_SD_PIN;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FAST;
    gpio.Alternate = AUDIO_IN_SAIx_AF;
    HAL_GPIO_Init(AUDIO_IN_SAIx_SD_GPIO_PORT, &gpio);

    g_hdma_sai_rx.Instance                 = AUDIO_IN_SAIx_DMAx_STREAM;
    g_hdma_sai_rx.Init.Channel             = AUDIO_IN_SAIx_DMAx_CHANNEL;
    g_hdma_sai_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    g_hdma_sai_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    g_hdma_sai_rx.Init.MemInc              = DMA_MINC_ENABLE;
    g_hdma_sai_rx.Init.PeriphDataAlignment = AUDIO_IN_SAIx_DMAx_PERIPH_DATA_SIZE;
    g_hdma_sai_rx.Init.MemDataAlignment    = AUDIO_IN_SAIx_DMAx_MEM_DATA_SIZE;
    g_hdma_sai_rx.Init.Mode                = DMA_CIRCULAR;
    g_hdma_sai_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    g_hdma_sai_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    g_hdma_sai_rx.Init.FIFOThreshold       = DMA_FIFO_THRESHOLD_FULL;
    g_hdma_sai_rx.Init.MemBurst            = DMA_MBURST_SINGLE;
    g_hdma_sai_rx.Init.PeriphBurst         = DMA_MBURST_SINGLE;

    __HAL_LINKDMA(&haudio_in_sai, hdmarx, g_hdma_sai_rx);
    HAL_DMA_DeInit(&g_hdma_sai_rx);
    HAL_DMA_Init(&g_hdma_sai_rx);
    HAL_NVIC_SetPriority(AUDIO_IN_SAIx_DMAx_IRQ, AUDIO_OUT_IRQ_PREPRIO, 0);
    HAL_NVIC_DisableIRQ(AUDIO_IN_SAIx_DMAx_IRQ);

    haudio_in_sai.Instance                    = AUDIO_IN_SAIx;
    __HAL_SAI_DISABLE(&haudio_in_sai);
    haudio_in_sai.Init.MonoStereoMode         = SAI_STEREOMODE;
    haudio_in_sai.Init.AudioFrequency         = AUDIO_FS;
    haudio_in_sai.Init.AudioMode              = SAI_MODESLAVE_RX;
    haudio_in_sai.Init.NoDivider              = SAI_MASTERDIVIDER_ENABLE;
    haudio_in_sai.Init.Protocol               = SAI_FREE_PROTOCOL;
    haudio_in_sai.Init.DataSize               = SAI_DATASIZE_16;
    haudio_in_sai.Init.FirstBit               = SAI_FIRSTBIT_MSB;
    haudio_in_sai.Init.ClockStrobing          = SAI_CLOCKSTROBING_RISINGEDGE;
    haudio_in_sai.Init.Synchro                = SAI_SYNCHRONOUS;
    haudio_in_sai.Init.OutputDrive            = SAI_OUTPUTDRIVE_DISABLE;
    haudio_in_sai.Init.FIFOThreshold          = SAI_FIFOTHRESHOLD_1QF;
    haudio_in_sai.Init.SynchroExt             = SAI_SYNCEXT_DISABLE;
    haudio_in_sai.Init.CompandingMode         = SAI_NOCOMPANDING;
    haudio_in_sai.Init.TriState               = SAI_OUTPUT_RELEASED;
    haudio_in_sai.Init.Mckdiv                 = 0;
    haudio_in_sai.FrameInit.FrameLength       = 64;
    haudio_in_sai.FrameInit.ActiveFrameLength = 32;
    haudio_in_sai.FrameInit.FSDefinition      = SAI_FS_CHANNEL_IDENTIFICATION;
    haudio_in_sai.FrameInit.FSPolarity        = SAI_FS_ACTIVE_LOW;
    haudio_in_sai.FrameInit.FSOffset          = SAI_FS_BEFOREFIRSTBIT;
    haudio_in_sai.SlotInit.FirstBitOffset     = 0;
    haudio_in_sai.SlotInit.SlotSize           = SAI_SLOTSIZE_DATASIZE;
    haudio_in_sai.SlotInit.SlotNumber         = 4;
    haudio_in_sai.SlotInit.SlotActive         = CODEC_AUDIOFRAME_SLOT_02;

    if (HAL_SAI_Init(&haudio_in_sai) != HAL_OK) Error_Handler();
}

static samp_ui_state_t make_ui_state(void)
{
    samp_ui_state_t st;
    st.active_linein = g_active_linein;
    st.input_sel     = (uint8_t)g_input_sel;
    st.muted         = g_muted;
    st.frozen        = g_frozen;
    st.theme         = g_theme;
    st.mode          = g_samp.mode;
    st.bits          = g_samp.bits;
    st.auto_sweep    = g_samp.auto_sweep;
    st.hw_jumper_ok  = g_samp.hw_jumper_ok;
    return st;
}

static void print_help(void)
{
    printf("\n--- Ch9 Sampling, Aliasing & Quantization CLI ---\n");
    printf("  0..4 : Mode (0=ALIAS 9A, 1=INVERT, 2=QUANT, 3=DITHER, 4=NSHAPE)\n");
    printf("  [ / ]: 9A DAC frequency -500 Hz / +500 Hz (500..11500 Hz)\n");
    printf("  s    : Toggle 9A auto-sweep\n");
    printf("  b    : Cycle 9B quantizer bits (4 / 5 / 6 bit)\n");
    printf("  i    : Cycle audio input (AUTO / MIC / LINE)\n");
    printf("  m    : Toggle headphone monitor mute\n");
    printf("  f    : Freeze / resume display\n");
    printf("  t    : Toggle DARK / LIGHT (white print) theme\n");
    printf("  + / -: Headphone volume +/-5\n");
    printf("  p    : Print status\n");
    printf("  h    : Help\n");
}

static void print_status(void)
{
    float budget = (float)SystemCoreClock * ((float)BLOCK_SIZE / SAMP_AUDIO_FS);
    float cpu_pct = (budget > 0.0f) ? (100.0f * (float)g_last_cycles / budget) : 0.0f;
    if (g_samp.mode == SAMP_MODE_ALIAS) {
        printf("[SAMP] 9A ALIAS (%s) | fin=%.0f Hz -> theory=%.0f Hz, meas=%.1f Hz (%.1f dB) | sweep=%u | ovr=%lu\n",
               g_samp.hw_jumper_ok ? "HW PA4->PA6" : "SIM",
               (double)g_samp.dac_freq_hz,
               (double)g_samp.alias_theory_hz,
               (double)g_samp.alias_meas_hz,
               (double)g_samp.alias_peak_db,
               (unsigned)g_samp.auto_sweep,
               (unsigned long)g_overruns);
    } else {
        printf("[SAMP] 9B %s | bits=%u | in=%s | vol=%u%s | cpu=%.1f%% | ovr=%lu\n",
               k_samp_mode_names[g_samp.mode],
               (unsigned)g_samp.bits,
               g_active_linein ? "LINE" : "MIC",
               (unsigned)g_volume,
               g_muted ? "(MUTE)" : "",
               (double)cpu_pct,
               (unsigned long)g_overruns);
    }
}

static void fill_samp_bench_block(float *buf, float *phase, uint32_t *seed)
{
    const float dp = 2.0f * 3.14159265358979323846f * 1000.0f / SAMP_AUDIO_FS;
    float p = *phase;
    uint32_t s = *seed;
    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        s = s * 1664525U + 1013904223U;
        float noise = ((float)(int32_t)(s >> 8) / 8388608.0f) * 0.02f;
        buf[i] = 0.5f * sinf(p) + noise;
        p += dp;
        if (p >= 2.0f * 3.14159265358979323846f) {
            p -= 2.0f * 3.14159265358979323846f;
        }
    }
    *phase = p;
    *seed = s;
}

static void run_samp_benchmark(void)
{
    const uint32_t budget_cyc = 1152000U; /* 256 / 48000 s @ 216 MHz */
    float phase = 0.0f;
    uint32_t seed = 0x12345678U;

    printf("\n=== Chapter 9 Sampling/Aliasing/Quantization Benchmark (@ 216 MHz, -O2, DTCM) ===\n");
    printf("fs=48000 Hz, B=256 (5.33 ms = %lu cyc/blk), 4-bit, 8-blk avg\n",
           (unsigned long)budget_cyc);

    samp_engine_set_bits(&g_samp, 4U);
    for (uint32_t m = 0; m < SAMP_MODE_COUNT; m++) {
        samp_engine_set_mode(&g_samp, (samp_mode_t)m);
        for (uint32_t b = 0; b < 4U; b++) {
            fill_samp_bench_block(g_in_buf, &phase, &seed);
            samp_engine_process_audio(&g_samp, g_in_buf, g_out_buf);
        }
        uint64_t sum = 0ULL;
        for (uint32_t b = 0; b < 8U; b++) {
            fill_samp_bench_block(g_in_buf, &phase, &seed);
            __disable_irq();
            uint32_t t0 = DWT->CYCCNT;
            samp_engine_process_audio(&g_samp, g_in_buf, g_out_buf);
            sum += (DWT->CYCCNT - t0);
            __enable_irq();
        }
        uint32_t avg = (uint32_t)(sum / 8ULL);
        float avg_us = (float)avg / 216.0f;
        float pct = 100.0f * (float)avg / (float)budget_cyc;
        printf("  Mode %lu %-7s : %6lu cyc (%6.1f us, %4.1f%%)\n",
               (unsigned long)m,
               k_samp_mode_short[m],
               (unsigned long)avg,
               (double)avg_us,
               (double)pct);
    }

    /* Display FFT helpers (audio_ring already filled by 12 NSHAPE blocks above) */
    samp_engine_analyze_audio(&g_samp); /* warm-up */
    __disable_irq();
    uint32_t t0 = DWT->CYCCNT;
    samp_engine_analyze_audio(&g_samp);
    uint32_t fft1024_cyc = DWT->CYCCNT - t0;
    __enable_irq();

    samp_engine_set_mode(&g_samp, SAMP_MODE_ALIAS);
    samp_engine_analyze_alias(&g_samp, NULL); /* warm-up */
    __disable_irq();
    t0 = DWT->CYCCNT;
    samp_engine_analyze_alias(&g_samp, NULL);
    uint32_t fft512_cyc = DWT->CYCCNT - t0;
    __enable_irq();

    printf("  Display FFT 512-pt  (9A @  8 kHz) : %6lu cyc (%6.1f us)\n",
           (unsigned long)fft512_cyc, (double)((float)fft512_cyc / 216.0f));
    printf("  Display FFT 1024-pt (9B @ 48 kHz) : %6lu cyc (%6.1f us)\n",
           (unsigned long)fft1024_cyc, (double)((float)fft1024_cyc / 216.0f));
    printf("=================================================================================\n\n");
}

static void handle_ui_event(samp_ui_evt_t evt)
{
    g_ui_dirty = 1U;
    switch (evt) {
    case SAMP_UI_EVT_CYCLE_MODE:
        samp_engine_set_mode(&g_samp, (samp_mode_t)((g_samp.mode + 1U) % SAMP_MODE_COUNT));
        print_status();
        break;
    case SAMP_UI_EVT_BTN1:
        if (g_samp.mode == SAMP_MODE_ALIAS) {
            g_samp.auto_sweep = 0U;
            samp_engine_set_dac_freq(&g_samp, g_samp.dac_freq_hz - 500.0f);
            dac_update_phase_inc(g_samp.dac_freq_hz);
        } else {
            samp_engine_cycle_bits(&g_samp);
        }
        print_status();
        break;
    case SAMP_UI_EVT_BTN2:
        if (g_samp.mode == SAMP_MODE_ALIAS) {
            g_samp.auto_sweep = 0U;
            samp_engine_set_dac_freq(&g_samp, g_samp.dac_freq_hz + 500.0f);
            dac_update_phase_inc(g_samp.dac_freq_hz);
        } else {
            g_input_sel = (input_sel_t)((g_input_sel + 1U) % INPUT_SEL_COUNT);
        }
        print_status();
        break;
    case SAMP_UI_EVT_BTN3:
        if (g_samp.mode == SAMP_MODE_ALIAS) {
            g_samp.auto_sweep ^= 1U;
        } else {
            g_muted ^= 1U;
        }
        print_status();
        break;
    case SAMP_UI_EVT_TOGGLE_FREEZE:
        g_frozen ^= 1U;
        break;
    case SAMP_UI_EVT_TOGGLE_THEME:
        g_theme = (g_theme == FB_THEME_DARK) ? FB_THEME_LIGHT : FB_THEME_DARK;
        break;
    default:
        break;
    }
}

static void poll_uart_cli(void)
{
    uint8_t ch = 0;
    if (HAL_UART_Receive(&huart1, &ch, 1, 0) != HAL_OK) {
        return;
    }

    switch (ch) {
    case '0': case '1': case '2': case '3': case '4':
        samp_engine_set_mode(&g_samp, (samp_mode_t)(ch - '0'));
        g_ui_dirty = 1U;
        print_status();
        break;
    case '[':
        g_samp.auto_sweep = 0U;
        samp_engine_set_dac_freq(&g_samp, g_samp.dac_freq_hz - 500.0f);
        dac_update_phase_inc(g_samp.dac_freq_hz);
        g_ui_dirty = 1U;
        print_status();
        break;
    case ']':
        g_samp.auto_sweep = 0U;
        samp_engine_set_dac_freq(&g_samp, g_samp.dac_freq_hz + 500.0f);
        dac_update_phase_inc(g_samp.dac_freq_hz);
        g_ui_dirty = 1U;
        print_status();
        break;
    case 's': case 'S':
        g_samp.auto_sweep ^= 1U;
        g_ui_dirty = 1U;
        print_status();
        break;
    case 'b': case 'B':
        samp_engine_cycle_bits(&g_samp);
        g_ui_dirty = 1U;
        print_status();
        break;
    case 'i': case 'I':
        g_input_sel = (input_sel_t)((g_input_sel + 1U) % INPUT_SEL_COUNT);
        g_ui_dirty = 1U;
        print_status();
        break;
    case 'm': case 'M':
        g_muted ^= 1U;
        g_ui_dirty = 1U;
        print_status();
        break;
    case 'f': case 'F':
        g_frozen ^= 1U;
        g_ui_dirty = 1U;
        break;
    case 't': case 'T':
        g_theme = (g_theme == FB_THEME_DARK) ? FB_THEME_LIGHT : FB_THEME_DARK;
        g_ui_dirty = 1U;
        break;
    case '+': case '=':
        if (g_volume <= 90U) g_volume = (uint8_t)(g_volume + 5U);
        BSP_AUDIO_OUT_SetVolume(g_volume);
        print_status();
        break;
    case '-': case '_':
        if (g_volume >= 10U) g_volume = (uint8_t)(g_volume - 5U);
        BSP_AUDIO_OUT_SetVolume(g_volume);
        print_status();
        break;
    case 'p': case 'P':
        print_status();
        break;
    case 'h': case 'H': case '?':
        print_help();
        break;
    default:
        break;
    }
}

static void process_audio_block(const uint16_t *mic_stereo,
                                const uint16_t *line_stereo,
                                uint16_t *out_stereo)
{
    uint32_t t0 = DWT->CYCCNT;
    float line_peak = 0.0f;

    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        int32_t l = (int16_t)line_stereo[2U * i];
        int32_t r = (int16_t)line_stereo[2U * i + 1U];
        float x = (float)(l + r) * (0.5f / 32768.0f);
        float y = x - g_line_dc_x1 + 0.997f * g_line_dc_y1;
        g_line_dc_x1 = x; g_line_dc_y1 = y;
        g_line_buf[i] = y;
        float a = fabsf(y);
        if (a > line_peak) line_peak = a;
    }

    if (g_input_sel == INPUT_LINEIN) {
        g_active_linein = 1;
    } else if (g_input_sel == INPUT_MIC) {
        g_active_linein = 0;
    } else if (line_peak > LINEIN_DETECT_THRESH) {
        g_line_off_cnt = 0;
        if (g_line_on_cnt < LINEIN_ON_BLOCKS) g_line_on_cnt++;
        if (g_line_on_cnt >= LINEIN_ON_BLOCKS) g_active_linein = 1;
    } else {
        g_line_on_cnt = 0;
        if (g_line_off_cnt < LINEIN_OFF_BLOCKS) g_line_off_cnt++;
        if (g_line_off_cnt >= LINEIN_OFF_BLOCKS) g_active_linein = 0;
    }

    if (g_active_linein) {
        memcpy(g_in_buf, g_line_buf, sizeof(g_in_buf));
    } else {
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            int32_t l = (int16_t)mic_stereo[2U * i];
            int32_t r = (int16_t)mic_stereo[2U * i + 1U];
            float x = (float)(l + r) * (2.0f / 32768.0f);
            float y = x - g_dc_x1 + 0.997f * g_dc_y1;
            g_dc_x1 = x; g_dc_y1 = y;
            g_in_buf[i] = y;
        }
    }

    samp_engine_process_audio(&g_samp, g_in_buf, g_out_buf);

    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        float v = g_muted ? 0.0f : g_out_buf[i];
        int32_t s = __SSAT((int32_t)(v * 32767.0f), 16);
        uint16_t u = (uint16_t)(int16_t)s;
        out_stereo[2U * i]      = u;
        out_stereo[2U * i + 1U] = u;
    }

    g_last_cycles = DWT->CYCCNT - t0;
}

void app_sampling_init(void)
{
    disco_uart_tx_init();
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);
    dwt_cycle_counter_init();

    printf("\n\n=== STM32F769I-DISCO Chapter 9: Sampling, Aliasing & Quantization ===\n");
    printf("9A: Connect CN14 A1 (PA4 DAC1 @ 180kHz) <-> A0 (PA6 ADC1 @ 8kHz), or run SIM fallback\n");
    printf("9B: 48 kHz real-time (-1)^m inversion, 4-6 bit truncation, TPDF dither & noise shaping\n");
    print_help();

    if (BSP_SDRAM_Init() != SDRAM_OK) Error_Handler();

    samp_engine_init(&g_samp);
    run_samp_benchmark();
    samp_engine_init(&g_samp);
    hw_dac_adc_init();

    /* Initial display frame before starting audio */
    samp_engine_analyze_alias(&g_samp, NULL);
    samp_ui_state_t st = make_ui_state();
    g_lcd_ok = samp_ui_init((uint32_t *)LCD_FB_START_ADDRESS, &g_samp, &st);

    memset(g_rec_buf, 0, sizeof(g_rec_buf));
    memset(g_linein_buf, 0, sizeof(g_linein_buf));
    memset(g_play_buf, 0, sizeof(g_play_buf));
    memset(g_zero_stereo, 0, sizeof(g_zero_stereo));

    /* Initialize DFSDM1 first so BSP_AUDIO_OUT_Init() is the final PLLI2S
     * configurator and SAI1/WM8994 never see a PLLI2S disable/restart glitch. */
    if (BSP_AUDIO_IN_Init(AUDIO_FS, DEFAULT_AUDIO_IN_BIT_RESOLUTION, AUDIO_CHANNELS) != AUDIO_OK) {
        Error_Handler();
    }
    BSP_AUDIO_IN_AllocScratch(g_scratch, SCRATCH_BUFF_SIZE);

    if (BSP_AUDIO_OUT_Init(OUTPUT_DEVICE_HEADPHONE | INPUT_DEVICE_INPUT_LINE_1,
                           g_volume, AUDIO_FS) != AUDIO_OK) Error_Handler();
    BSP_AUDIO_OUT_SetAudioFrameSlot(CODEC_AUDIOFRAME_SLOT_02);

    linein_sai_init();

    BSP_LED_On(LED_GREEN);
    g_overruns = 0;
    g_mic_wr = 0U;
    g_mic_rd = 0U;
    g_mic_overflows = 0U;
    g_mic_underflows = 0U;
    g_line_wr = 0U;
    g_line_rd = 0U;
    g_line_overflows = 0U;
    g_line_underflows = 0U;
    g_tx_state = BUF_NONE;
    g_last_ui_ms = HAL_GetTick();
    g_last_status_ms = g_last_ui_ms;
    if (BSP_AUDIO_IN_Record(g_rec_buf, FULL_STEREO_LEN) != AUDIO_OK) Error_Handler();
    if (HAL_SAI_Receive_DMA(&haudio_in_sai, (uint8_t *)g_linein_buf, FULL_STEREO_LEN) != HAL_OK) {
        Error_Handler();
    }
    g_hdma_sai_rx.XferHalfCpltCallback = linein_dma_half_cb;
    g_hdma_sai_rx.XferCpltCallback = linein_dma_full_cb;
    HAL_NVIC_ClearPendingIRQ(AUDIO_IN_SAIx_DMAx_IRQ);
    HAL_NVIC_EnableIRQ(AUDIO_IN_SAIx_DMAx_IRQ);

    /* Prime 1 PDM mic block before starting SAI TX */
    uint32_t wait_start = HAL_GetTick();
    while ((uint32_t)(g_mic_wr - g_mic_rd) == 0U &&
           (HAL_GetTick() - wait_start) < 200U) {
    }

    if (BSP_AUDIO_OUT_Play(g_play_buf, FULL_STEREO_LEN * sizeof(uint16_t)) != AUDIO_OK) {
        Error_Handler();
    }
    g_audio_out_started = 1;
}

void app_sampling_loop(void)
{
    static uint8_t ui_draw_pending = 0U;
    uint8_t audio_serviced = 0U;

    /* 1. Highest priority: service 48 kHz audio DMA ping-pong blocks */
    buf_state_t state = g_tx_state;
    if (state != BUF_NONE) {
        g_tx_state = BUF_NONE;
        audio_serviced = 1U;

        uint16_t *out_stereo = (state == BUF_HALF)
                                   ? &g_play_buf[0]
                                   : &g_play_buf[HALF_STEREO_LEN];

        if ((uint32_t)(g_mic_wr - g_mic_rd) > 2U) {
            g_mic_rd = g_mic_wr - 1U;
        }
        const uint16_t *mic_stereo = g_zero_stereo;
        uint8_t mic_popped = 0U;
        if ((uint32_t)(g_mic_wr - g_mic_rd) > 0U) {
            __DMB();
            mic_stereo = g_mic_fifo[g_mic_rd & (AUDIO_FIFO_SLOTS - 1U)];
            mic_popped = 1U;
        } else {
            g_mic_underflows++;
        }

        if ((uint32_t)(g_line_wr - g_line_rd) > 2U) {
            g_line_rd = g_line_wr - 1U;
        }
        const uint16_t *line_stereo = g_zero_stereo;
        uint8_t line_popped = 0U;
        if ((uint32_t)(g_line_wr - g_line_rd) > 0U) {
            __DMB();
            line_stereo = g_line_fifo[g_line_rd & (AUDIO_FIFO_SLOTS - 1U)];
            line_popped = 1U;
        } else {
            g_line_underflows++;
        }

        process_audio_block(mic_stereo, line_stereo, out_stereo);

        if (mic_popped) {
            __DMB();
            g_mic_rd++;
        }
        if (line_popped) {
            __DMB();
            g_line_rd++;
        }
    }

    /* 2. UART CLI + Blue USER button */
    poll_uart_cli();

    uint32_t now = HAL_GetTick();
    uint8_t btn = (uint8_t)BSP_PB_GetState(BUTTON_WAKEUP);
    if (btn && !g_btn_prev && (now - g_last_btn_ms > 220U)) {
        g_last_btn_ms = now;
        handle_ui_event(SAMP_UI_EVT_CYCLE_MODE);
    }
    g_btn_prev = btn;

    /* 3. Spread FFT analysis and sliced LCD rendering across 5.33 ms post-audio windows */
    if (audio_serviced && g_tx_state == BUF_NONE) {
        if (samp_ui_is_busy()) {
            samp_ui_step();
        } else if (ui_draw_pending) {
            ui_draw_pending = 0U;
            if (g_lcd_ok) {
                samp_ui_state_t st = make_ui_state();
                samp_ui_begin_update(&g_samp, &st);
                samp_ui_step();
            }
        } else if (g_ui_dirty || (now - g_last_ui_ms >= UI_REFRESH_MS)) {
            uint8_t timed = (now - g_last_ui_ms >= UI_REFRESH_MS) ? 1U : 0U;
            float dt = timed ? ((float)(now - g_last_ui_ms) * 0.001f) : 0.0f;
            if (timed) {
                g_last_ui_ms = now;
            }
            g_ui_dirty = 0U;

            if (g_lcd_ok && timed) {
                samp_ui_evt_t evt = samp_ui_poll_touch(now);
                if (evt != SAMP_UI_EVT_NONE) {
                    handle_ui_event(evt);
                }
            }

            if (!g_frozen) {
                if (g_samp.mode == SAMP_MODE_ALIAS) {
                    if (g_samp.auto_sweep && dt > 0.0f) {
                        samp_engine_step_sweep(&g_samp, dt);
                        dac_update_phase_inc(g_samp.dac_freq_hz);
                    }
                    /* Snapshot contiguous 512-sample ADC1 ring buffer */
                    uint32_t wr = g_adc_wr;
                    for (uint32_t i = 0; i < SAMP_ALIAS_FFT_N; i++) {
                        g_adc_snap[i] = g_adc_ring[(wr + i) & (SAMP_ALIAS_FFT_N - 1U)];
                    }
                    samp_engine_analyze_alias(&g_samp, g_adc_snap);
                } else {
                    samp_engine_analyze_audio(&g_samp);
                }
            }
            ui_draw_pending = 1U;
        }
    }

    if (now - g_last_status_ms >= STATUS_PRINT_MS) {
        g_last_status_ms = now;
        print_status();
    }
}
