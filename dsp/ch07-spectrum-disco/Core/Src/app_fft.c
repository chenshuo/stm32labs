#include "app_fft.h"

#include "disco_uart_tx.h"
#include "fft_analyzer.h"
#include "fft_ui.h"
#include "main.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_sdram.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Audio stream settings: 48 kHz for full 0-24 kHz real-time spectrum analysis */
#define AUDIO_FS            BSP_AUDIO_FREQUENCY_48K
#define AUDIO_CHANNELS      2U
#define BLOCK_SIZE          512U                /* 10.67 ms per block @ 48 kHz */

/* Double-buffered stereo PCM buffers (half = 512 stereo frames = 1024 uint16_t) */
#define HALF_STEREO_LEN     (BLOCK_SIZE * AUDIO_CHANNELS)
#define FULL_STEREO_LEN     (HALF_STEREO_LEN * 2U)
#define SCRATCH_BUFF_SIZE   1024U               /* 512 int32_t per DFSDM channel */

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

static const char *const k_input_sel_names[INPUT_SEL_COUNT] = {
    "Auto (Line-In > Mic)",
    "PDM Mic",
    "Line-In (3.5 mm)"
};

/* Line-In auto-detect thresholds (after DC blocker, normalized to [-1, +1]) */
#define LINEIN_DETECT_THRESH    0.015f  /* ~ -36 dBFS */
#define LINEIN_ON_BLOCKS        9U      /* ~96 ms of signal to switch to Line-In */
#define LINEIN_OFF_BLOCKS       281U    /* ~3.0 s of silence to fall back to Mic */
#define AUDIO_FIFO_SLOTS        4U

extern SAI_HandleTypeDef haudio_in_sai;

/* DMA audio buffers in internal SRAM */
static int32_t  g_scratch[SCRATCH_BUFF_SIZE];
static uint16_t g_rec_buf[FULL_STEREO_LEN];
static uint16_t g_linein_buf[FULL_STEREO_LEN];
static uint16_t g_play_buf[FULL_STEREO_LEN];
static uint16_t g_mic_fifo[AUDIO_FIFO_SLOTS][HALF_STEREO_LEN];
static uint16_t g_line_fifo[AUDIO_FIFO_SLOTS][HALF_STEREO_LEN];
static uint16_t g_zero_stereo[HALF_STEREO_LEN];
static DMA_HandleTypeDef g_hdma_sai_rx;

/* Working buffers in internal SRAM */
static float g_in_buf[BLOCK_SIZE];
static float g_line_buf[BLOCK_SIZE];
static fft_analyzer_t g_fft;

/* 1-pole DC blocker states for PDM mic and Line-In */
static float g_dc_x1 = 0.0f;
static float g_dc_y1 = 0.0f;
static float g_line_dc_x1 = 0.0f;
static float g_line_dc_y1 = 0.0f;

/* Runtime state */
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
static uint8_t              g_monitor_on = 1;
static uint8_t              g_log_scale = 0;
static uint8_t              g_frozen = 0;
static fb_theme_t           g_theme = FB_THEME_DARK;
static uint8_t              g_frame_ready = 0;
static input_sel_t          g_input_sel = INPUT_AUTO;
static uint8_t              g_active_linein = 0;
static uint8_t              g_input_changed = 0;
static uint32_t             g_line_on_cnt = 0;
static uint32_t             g_line_off_cnt = 0;
static uint8_t              g_volume = 60;
static float                g_last_peak = 0.0f;

/* ---------- Cortex-M7 DWT cycle counter ---------- */

#define DWT_LAR_REG (*(volatile uint32_t *)0xE0001FB0U)

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT_LAR_REG = 0xC5ACCE55U;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* ---------- BSP Audio IN/OUT DMA callbacks ---------- */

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
    if (g_tx_state != BUF_NONE) {
        g_overruns++;
    }
    g_tx_state = BUF_HALF;
}

void BSP_AUDIO_OUT_TransferComplete_CallBack(void)
{
    if (g_tx_state != BUF_NONE) {
        g_overruns++;
    }
    g_tx_state = BUF_FULL;
}

void BSP_AUDIO_IN_Error_CallBack(void)  { BSP_LED_On(LED_RED); }
void BSP_AUDIO_OUT_Error_CallBack(void) { BSP_LED_On(LED_RED); }

/* ---------- SAI1_Block_B (WM8994 Line-In) Slave Synchronous RX ---------- */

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

    if (HAL_SAI_Init(&haudio_in_sai) != HAL_OK) {
        Error_Handler();
    }
}

/* ---------- Audio block processing ---------- */

static void process_audio_block(const uint16_t *in_stereo,
                                const uint16_t *line_stereo,
                                uint16_t *out_stereo)
{
    float mic_peak = 0.0f;
    float line_peak = 0.0f;

    /* 1a. Line-In stereo -> mono float + 1-pole DC blocker & signal detect */
    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        int32_t l = (int16_t)line_stereo[2U * i];
        int32_t r = (int16_t)line_stereo[2U * i + 1U];
        float x = (float)(l + r) * (0.5f / 32768.0f);
        float y = x - g_line_dc_x1 + 0.997f * g_line_dc_y1;
        g_line_dc_x1 = x;
        g_line_dc_y1 = y;
        g_line_buf[i] = y;
        float a = fabsf(y);
        if (a > line_peak) line_peak = a;
    }

    uint8_t prev_active = g_active_linein;
    if (g_input_sel == INPUT_LINEIN) {
        g_active_linein = 1;
    } else if (g_input_sel == INPUT_MIC) {
        g_active_linein = 0;
    } else {
        if (line_peak > LINEIN_DETECT_THRESH) {
            g_line_off_cnt = 0;
            if (g_line_on_cnt < LINEIN_ON_BLOCKS) g_line_on_cnt++;
            if (g_line_on_cnt >= LINEIN_ON_BLOCKS) g_active_linein = 1;
        } else {
            g_line_on_cnt = 0;
            if (g_line_off_cnt < LINEIN_OFF_BLOCKS) g_line_off_cnt++;
            if (g_line_off_cnt >= LINEIN_OFF_BLOCKS) g_active_linein = 0;
        }
    }
    if (g_active_linein != prev_active) {
        g_input_changed = 1;
    }

    /* 1b. Select Line-In or Stereo PDM mic */
    if (g_active_linein) {
        memcpy(g_in_buf, g_line_buf, sizeof(g_in_buf));
        g_last_peak = line_peak;
    } else {
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            int32_t l = (int16_t)in_stereo[2U * i];
            int32_t r = (int16_t)in_stereo[2U * i + 1U];
            float x = (float)(l + r) * (2.0f / 32768.0f);
            float y = x - g_dc_x1 + 0.997f * g_dc_y1;
            g_dc_x1 = x;
            g_dc_y1 = y;
            g_in_buf[i] = y;
            float a = fabsf(y);
            if (a > mic_peak) mic_peak = a;
        }
        g_last_peak = mic_peak;
    }

    /* 2. Push into sliding 4096-sample FFT ring buffer */
    if (!g_frozen) {
        fft_analyzer_push_block(&g_fft, g_in_buf, BLOCK_SIZE);
        g_frame_ready = 1U;
    }

    /* 3. Optional headphone monitor pass-through */
    if (g_monitor_on) {
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            int32_t s = __SSAT((int32_t)(g_in_buf[i] * 32767.0f), 16);
            uint16_t u = (uint16_t)(int16_t)s;
            out_stereo[2U * i]      = u;
            out_stereo[2U * i + 1U] = u;
        }
    } else {
        memset(out_stereo, 0, HALF_STEREO_LEN * sizeof(uint16_t));
    }
}

/* ---------- Console helpers & benchmark ---------- */

static void print_status(void)
{
    printf("[FFT] N=%lu win=%s %s in=%s mon=%s f0=%.1fHz (%s %+ldc) pk=%.1fdB cyc=%lu ovr=%lu\n",
           (unsigned long)g_fft.fft_size,
           k_fft_win_names[g_fft.win_type],
           g_log_scale ? "LOG" : "LIN",
           g_active_linein ? "LINE" : "MIC",
           g_monitor_on ? "ON" : "OFF",
           (double)g_fft.res.peak_freq_hz,
           g_fft.res.note_name,
           (long)g_fft.res.cents,
           (double)g_fft.res.peak_db,
           (unsigned long)g_fft.res.fft_cycles,
           (unsigned long)g_overruns);
}

static void run_rfft_benchmark(void)
{
    printf("\n=== Chapter 7 CMSIS-DSP arm_rfft_fast_f32 Benchmark (@ 216 MHz, -O2, DTCM) ===\n");
    for (uint32_t i = 0; i < FFT_SIZE_COUNT; i++) {
        uint32_t n = k_fft_sizes[i];
        uint32_t cyc = fft_analyzer_bench_rfft(&g_fft, n);
        float us = (float)cyc / 216.0f;
        float df = (float)AUDIO_FS / (float)n;
        printf("  N=%4lu (df=%5.1f Hz) : %6lu cyc (%6.1f us)\n",
               (unsigned long)n, (double)df, (unsigned long)cyc, (double)us);
    }
    printf("===================================================================\n\n");
}

static void print_help(void)
{
    printf("Controls (USART1 115200 8N1, touchscreen, or blue USER button):\n");
    printf("  n   : cycle FFT size (512 / 1024 / 2048 / 4096)\n");
    printf("  w   : cycle window (RECT / HANN / HAMM)\n");
    printf("  x   : toggle frequency axis (Linear 0-12kHz / Log 20Hz-20kHz)\n");
    printf("  k   : cycle peak envelope (DECAY ~18dB/s / HOLD / OFF)\n");
    printf("  f   : freeze / resume spectrum display\n");
    printf("  t   : toggle color theme (DARK / white print-ready LIGHT; also tap top bar)\n");
    printf("  r   : run DWT cycle benchmark for N=512..4096\n");
    printf("  m   : toggle headphone monitor (also blue USER button)\n");
    printf("  i   : cycle input source (Auto / Mic / Line-In)\n");
    printf("  +/- : headphone volume +/- 5 (current: %u)\n", (unsigned)g_volume);
    printf("  p   : print current FFT status\n");
    printf("  h   : show this help\n\n");
}

static void handle_ui_event(fft_ui_evt_t evt)
{
    if (evt == FFT_UI_EVT_CYCLE_SIZE) {
        fft_size_idx_t next = (fft_size_idx_t)((g_fft.size_idx + 1U) % FFT_SIZE_COUNT);
        fft_analyzer_configure(&g_fft, next, g_fft.win_type);
        print_status();
    } else if (evt == FFT_UI_EVT_CYCLE_WIN) {
        fft_win_t next = (fft_win_t)((g_fft.win_type + 1U) % FFT_WIN_COUNT);
        fft_analyzer_configure(&g_fft, g_fft.size_idx, next);
        print_status();
    } else if (evt == FFT_UI_EVT_TOGGLE_SCALE) {
        g_log_scale = !g_log_scale;
        print_status();
    } else if (evt == FFT_UI_EVT_TOGGLE_PEAK_HOLD) {
        g_fft.peak_mode = (fft_peak_mode_t)((g_fft.peak_mode + 1U) % FFT_PEAK_MODE_COUNT);
        fft_analyzer_clear_peak_hold(&g_fft);
        printf("[PEAK] mode=%s\n", k_fft_peak_mode_names[g_fft.peak_mode]);
        print_status();
    } else if (evt == FFT_UI_EVT_TOGGLE_FREEZE) {
        g_frozen = !g_frozen;
        print_status();
    } else if (evt == FFT_UI_EVT_CYCLE_INPUT) {
        g_input_sel = (input_sel_t)((g_input_sel + 1U) % INPUT_SEL_COUNT);
        g_line_on_cnt = 0;
        g_line_off_cnt = 0;
        printf("[INPUT] mode=%s\n", k_input_sel_names[g_input_sel]);
    } else if (evt == FFT_UI_EVT_TOGGLE_THEME) {
        g_theme = (g_theme == FB_THEME_DARK) ? FB_THEME_LIGHT : FB_THEME_DARK;
        printf("[THEME] %s\n", (g_theme == FB_THEME_LIGHT) ? "LIGHT" : "DARK");
    }
}

/* ---------- Public entry points ---------- */

void app_fft_init(void)
{
    disco_uart_tx_init();
    dwt_init();
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);

    printf("\n\n=== STM32F769I-DISCO Chapter 7: Real-Time FFT Spectrum Analyzer ===\n");
    printf("fs=48000 Hz, B=%u (10.67 ms), N=512..4096, Rect/Hann/Hamming + Ch7.2 Peak Fit\n",
           (unsigned)BLOCK_SIZE);

    if (BSP_SDRAM_Init() != SDRAM_OK) {
        printf("ERROR: BSP_SDRAM_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }

    run_rfft_benchmark();
    fft_analyzer_init(&g_fft, (float)AUDIO_FS);

    fft_ui_state_t st = {
        .active_linein = g_active_linein,
        .monitor_on = g_monitor_on,
        .log_scale = g_log_scale,
        .peak_mode = g_fft.peak_mode,
        .frozen = g_frozen,
        .theme = g_theme
    };
    if (!fft_ui_init((uint32_t *)LCD_FB_START_ADDRESS, &g_fft, &st)) {
        printf("WARNING: LCD init failed, continuing with UART-only control.\n");
    }

    memset(g_rec_buf, 0, sizeof(g_rec_buf));
    memset(g_linein_buf, 0, sizeof(g_linein_buf));
    memset(g_play_buf, 0, sizeof(g_play_buf));
    memset(g_zero_stereo, 0, sizeof(g_zero_stereo));

    /* Initialize DFSDM1 first so BSP_AUDIO_OUT_Init() is the final PLLI2S
     * configurator and SAI1/WM8994 never see a PLLI2S disable/restart glitch. */
    if (BSP_AUDIO_IN_Init(AUDIO_FS, DEFAULT_AUDIO_IN_BIT_RESOLUTION, AUDIO_CHANNELS) != AUDIO_OK) {
        printf("ERROR: BSP_AUDIO_IN_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
    BSP_AUDIO_IN_AllocScratch(g_scratch, SCRATCH_BUFF_SIZE);

    if (BSP_AUDIO_OUT_Init(OUTPUT_DEVICE_HEADPHONE | INPUT_DEVICE_INPUT_LINE_1,
                           g_volume, AUDIO_FS) != AUDIO_OK) {
        printf("ERROR: BSP_AUDIO_OUT_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
    BSP_AUDIO_OUT_SetAudioFrameSlot(CODEC_AUDIOFRAME_SLOT_02);

    linein_sai_init();

    BSP_LED_On(LED_GREEN);
    print_help();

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
    if (BSP_AUDIO_IN_Record(g_rec_buf, FULL_STEREO_LEN) != AUDIO_OK) {
        printf("ERROR: BSP_AUDIO_IN_Record failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
    if (HAL_SAI_Receive_DMA(&haudio_in_sai, (uint8_t *)g_linein_buf, FULL_STEREO_LEN) != HAL_OK) {
        printf("ERROR: Line-In SAI RX DMA failed!\n");
        BSP_LED_On(LED_RED);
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
        printf("ERROR: BSP_AUDIO_OUT_Play failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
    g_audio_out_started = 1;
}

void app_fft_loop(void)
{
    static uint8_t  prev_btn = 0;
    static uint32_t last_btn_tick = 0;
    static uint32_t last_ui_tick = 0;
    static uint8_t  ui_draw_pending = 0U;
    uint8_t audio_serviced = 0U;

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

    uint32_t now = HAL_GetTick();

    /* Non-blocking blue USER button toggles headphone monitor */
    uint8_t btn = (BSP_PB_GetState(BUTTON_WAKEUP) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 150U)) {
        last_btn_tick = now;
        g_monitor_on = !g_monitor_on;
        if (g_monitor_on) BSP_LED_On(LED_GREEN); else BSP_LED_Off(LED_GREEN);
        print_status();
    }
    prev_btn = btn;

    /* Split FFT compute and LCD redraw across separate post-audio-block windows
     * so each step starts with a full 10.67 ms budget and never overruns DMA. */
    if (audio_serviced && g_tx_state == BUF_NONE) {
        if (ui_draw_pending) {
            ui_draw_pending = 0U;
            fft_ui_state_t st = {
                .active_linein = g_active_linein,
                .monitor_on = g_monitor_on,
                .log_scale = g_log_scale,
                .peak_mode = g_fft.peak_mode,
                .frozen = g_frozen,
                .theme = g_theme
            };
            fft_ui_update(&g_fft, &st);
        } else if (now - last_ui_tick >= 55U) {
            last_ui_tick = now;
            fft_ui_evt_t evt = fft_ui_poll_touch(now);
            if (evt != FFT_UI_EVT_NONE) {
                handle_ui_event(evt);
            }
            if (g_frame_ready && !g_frozen) {
                g_frame_ready = 0;
                fft_analyzer_compute(&g_fft);
            }
            ui_draw_pending = 1U;
        }
    }

    if (g_input_changed) {
        g_input_changed = 0;
        printf("[INPUT] active=%s (%s)\n",
               g_active_linein ? "Line-In" : "PDM Mic",
               k_input_sel_names[g_input_sel]);
    }

    /* Non-blocking single-char serial command poll */
    uint8_t ch = 0;
    if (HAL_UART_Receive(&huart1, &ch, 1, 0) == HAL_OK) {
        if (ch == 'n' || ch == 'N') {
            handle_ui_event(FFT_UI_EVT_CYCLE_SIZE);
        } else if (ch == 'w' || ch == 'W') {
            handle_ui_event(FFT_UI_EVT_CYCLE_WIN);
        } else if (ch == 'x' || ch == 'X') {
            handle_ui_event(FFT_UI_EVT_TOGGLE_SCALE);
        } else if (ch == 'k' || ch == 'K') {
            handle_ui_event(FFT_UI_EVT_TOGGLE_PEAK_HOLD);
        } else if (ch == 'f' || ch == 'F') {
            handle_ui_event(FFT_UI_EVT_TOGGLE_FREEZE);
        } else if (ch == 't' || ch == 'T') {
            handle_ui_event(FFT_UI_EVT_TOGGLE_THEME);
        } else if (ch == 'r' || ch == 'R') {
            run_rfft_benchmark();
        } else if (ch == 'm' || ch == 'M') {
            g_monitor_on = !g_monitor_on;
            if (g_monitor_on) BSP_LED_On(LED_GREEN); else BSP_LED_Off(LED_GREEN);
            print_status();
        } else if (ch == 'i' || ch == 'I') {
            handle_ui_event(FFT_UI_EVT_CYCLE_INPUT);
        } else if (ch == '+' || ch == '=') {
            if (g_volume <= 90) g_volume += 5;
            if (g_audio_out_started) BSP_AUDIO_OUT_SetVolume(g_volume);
            print_status();
        } else if (ch == '-' || ch == '_') {
            if (g_volume >= 5) g_volume -= 5;
            if (g_audio_out_started) BSP_AUDIO_OUT_SetVolume(g_volume);
            print_status();
        } else if (ch == 'p' || ch == 'P') {
            print_status();
        } else if (ch == 'h' || ch == 'H') {
            print_help();
        }
    }
}
