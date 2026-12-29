#include "app_spec.h"

#include "disco_uart_tx.h"
#include "main.h"
#include "spec_engine.h"
#include "spec_ui.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_sdram.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* 22.05 kHz (0..11.025 kHz), 256-sample hop (11.61 ms); 1 px/hop batched 4 cols per DMA2D scroll (~21.5 fps, 8.0 s span) */
#define AUDIO_FS                BSP_AUDIO_FREQUENCY_22K
#define AUDIO_CHANNELS          2U
#define BLOCK_SIZE              SPEC_HOP_SIZE
#define HALF_STEREO_LEN         (BLOCK_SIZE * AUDIO_CHANNELS)
#define FULL_STEREO_LEN         (HALF_STEREO_LEN * 2U)
#define SCRATCH_BUFF_SIZE       512U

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

#define LINEIN_DETECT_THRESH    0.015f
#define LINEIN_ON_BLOCKS        8U
#define LINEIN_OFF_BLOCKS       260U
#define AUDIO_FIFO_SLOTS        4U

extern SAI_HandleTypeDef haudio_in_sai;

static int32_t  g_scratch[SCRATCH_BUFF_SIZE];
static uint16_t g_rec_buf[FULL_STEREO_LEN];
static uint16_t g_linein_buf[FULL_STEREO_LEN];
static uint16_t g_play_buf[FULL_STEREO_LEN];
static uint16_t g_mic_fifo[AUDIO_FIFO_SLOTS][HALF_STEREO_LEN];
static uint16_t g_line_fifo[AUDIO_FIFO_SLOTS][HALF_STEREO_LEN];
static uint16_t g_zero_stereo[HALF_STEREO_LEN];
static DMA_HandleTypeDef g_hdma_sai_rx;

static float g_in_buf[BLOCK_SIZE];
static float g_out_buf[BLOCK_SIZE];
static float g_line_buf[BLOCK_SIZE];
static float g_dc_x1 = 0.0f, g_dc_y1 = 0.0f;
static float g_line_dc_x1 = 0.0f, g_line_dc_y1 = 0.0f;

static spec_engine_t g_eng;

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
static spec_theme_t         g_theme = SPEC_THEME_DARK;
static input_sel_t          g_input_sel = INPUT_AUTO;
static uint8_t              g_active_linein = 0;
static uint8_t              g_input_changed = 0;
static uint32_t             g_line_on_cnt = 0;
static uint32_t             g_line_off_cnt = 0;
static uint8_t              g_volume = 60;
static uint32_t             g_hop_count = 0;
static uint8_t              g_col_pending = 0;

/* ---------- DWT cycle counter ---------- */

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

    if (HAL_SAI_Init(&haudio_in_sai) != HAL_OK) Error_Handler();
}

/* ---------- Audio hop processing ---------- */

static void process_audio_block(const uint16_t *mic_stereo,
                                const uint16_t *line_stereo,
                                uint16_t *out_stereo)
{
    float line_peak = 0.0f;

    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        int32_t l = (int16_t)line_stereo[2U * i];
        int32_t r = (int16_t)line_stereo[2U * i + 1U];
        float x = (float)(l + r) * (0.5f / 32768.0f);
        float y = x - g_line_dc_x1 + 0.995f * g_line_dc_y1;
        g_line_dc_x1 = x; g_line_dc_y1 = y;
        g_line_buf[i] = y;
        float a = fabsf(y);
        if (a > line_peak) line_peak = a;
    }

    uint8_t prev_in = g_active_linein;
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
    if (g_active_linein != prev_in) g_input_changed = 1;

    if (g_active_linein) {
        memcpy(g_in_buf, g_line_buf, sizeof(g_in_buf));
    } else {
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            int32_t l = (int16_t)mic_stereo[2U * i];
            int32_t r = (int16_t)mic_stereo[2U * i + 1U];
            float x = (float)(l + r) * (2.0f / 32768.0f);
            float y = x - g_dc_x1 + 0.995f * g_dc_y1;
            g_dc_x1 = x; g_dc_y1 = y;
            g_in_buf[i] = y;
        }
    }

    spec_engine_process_hop(&g_eng, g_in_buf, g_out_buf);
    g_hop_count++;
    if (!g_frozen) {
        g_col_pending = 1U;
    }

    if (g_monitor_on) {
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            int32_t s = __SSAT((int32_t)(g_out_buf[i] * 32767.0f), 16);
            uint16_t u = (uint16_t)(int16_t)s;
            out_stereo[2U * i]      = u;
            out_stereo[2U * i + 1U] = u;
        }
    } else {
        memset(out_stereo, 0, HALF_STEREO_LEN * sizeof(uint16_t));
    }
}

static spec_ui_state_t build_ui_state(void)
{
    spec_ui_state_t st = {
        .active_linein  = g_active_linein,
        .log_scale      = g_log_scale,
        .denoise_en     = g_eng.denoise_en,
        .noise_learning = g_eng.noise_learning,
        .noise_ready    = g_eng.noise_ready,
        .frozen         = g_frozen,
        .theme          = g_theme,
        .fft_size       = g_eng.fft_size,
        .stft_cycles    = g_eng.last_stft_cycles
    };
    return st;
}

static void print_status(void)
{
    uint32_t hop_cyc = g_eng.last_hop_cycles;
    /* 256 samples @ 22050 Hz @ 216 MHz = 2,507,755.1 cycles/hop */
    float cpu_pct = 100.0f * (float)hop_cyc / 2507755.1f;
    float dma_ms  = (float)spec_ui_last_dma2d_cycles() / 216000.0f;
    printf("[SPEC] N=%lu %s %s dn=%s in=%s stft=%lu mag=%lu dn_cyc=%lu hop=%lu (%.1f%%) dma2d=%.2fms/4col col=%lu drop=%lu ovr=%lu\n",
           (unsigned long)g_eng.fft_size,
           g_log_scale ? "LOG" : "LIN",
           (g_theme == SPEC_THEME_LIGHT) ? "LIGHT" : "DARK",
           g_eng.denoise_en ? "ON" : "OFF",
           g_active_linein ? "LINE" : "MIC",
           (unsigned long)g_eng.last_stft_cycles,
           (unsigned long)g_eng.last_mag_cycles,
           (unsigned long)g_eng.last_dn_cycles,
           (unsigned long)hop_cyc,
           (double)cpu_pct,
           (double)dma_ms,
           (unsigned long)spec_ui_col_produced(),
           (unsigned long)spec_ui_col_dropped(),
           (unsigned long)g_overruns);
}

static void run_spec_benchmark(void)
{
    /* Multi-tone + deterministic pseudo-noise so every bin exceeds 1e-10f */
    uint32_t seed = 0x12345678U;
    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        seed = seed * 1664525U + 1013904223U;
        float noise = ((float)(int32_t)(seed >> 8) / 8388608.0f) * 0.05f;
        float tone = 0.30f * sinf(0.13f * (float)i) + 0.15f * sinf(0.71f * (float)i);
        g_in_buf[i] = tone + noise;
    }

    /* Prime the 2048-sample sliding ring buffer (8 * 256 = 2048) */
    for (uint32_t h = 0; h < 8U; h++) {
        spec_engine_process_hop(&g_eng, g_in_buf, g_out_buf);
    }

    printf("\n=== Chapter 8 STFT + Denoiser + DMA2D Benchmark (@ 216 MHz, -O2, DTCM) ===\n");
    printf("fs=22050 Hz, hop=256 (11.61 ms = 2507755 cyc/hop budget)\n");

    for (uint32_t i = 0; i < SPEC_N_COUNT; i++) {
        spec_engine_set_size(&g_eng, (spec_size_idx_t)i);
        spec_engine_set_denoise(&g_eng, 0U);
        spec_engine_process_hop(&g_eng, g_in_buf, g_out_buf); /* warm-up */
        __disable_irq();
        spec_engine_process_hop(&g_eng, g_in_buf, g_out_buf);
        __enable_irq();

        uint32_t n = g_eng.fft_size;
        float df = (float)AUDIO_FS / (float)n;
        float cpu_pct = 100.0f * (float)g_eng.last_hop_cycles / 2507755.1f;
        printf("  N=%4lu (df=%4.1f Hz) dn=OFF : stft=%6lu mag=%6lu hop=%6lu (%4.1f%%)\n",
               (unsigned long)n, (double)df,
               (unsigned long)g_eng.last_stft_cycles,
               (unsigned long)g_eng.last_mag_cycles,
               (unsigned long)g_eng.last_hop_cycles,
               (double)cpu_pct);
    }

    for (uint32_t k = 0; k < SPEC_DENOISE_BINS; k++) {
        g_eng.noise_mag[k] = 0.5f;
    }
    g_eng.noise_ready = 1U;
    spec_engine_set_denoise(&g_eng, 1U);

    for (uint32_t i = SPEC_N_512; i <= SPEC_N_2048; i++) {
        spec_engine_set_size(&g_eng, (spec_size_idx_t)i);
        spec_engine_process_hop(&g_eng, g_in_buf, g_out_buf); /* warm-up */
        __disable_irq();
        spec_engine_process_hop(&g_eng, g_in_buf, g_out_buf);
        __enable_irq();

        uint32_t n = g_eng.fft_size;
        float df = (float)AUDIO_FS / (float)n;
        float cpu_pct = 100.0f * (float)g_eng.last_hop_cycles / 2507755.1f;
        printf("  N=%4lu (df=%4.1f Hz) dn=ON  : dn=%6lu stft=%6lu mag=%6lu hop=%6lu (%4.1f%%)\n",
               (unsigned long)n, (double)df,
               (unsigned long)g_eng.last_dn_cycles,
               (unsigned long)g_eng.last_stft_cycles,
               (unsigned long)g_eng.last_mag_cycles,
               (unsigned long)g_eng.last_hop_cycles,
               (double)cpu_pct);
    }

    /* Populate N=1024 spectrum before benchmarking column CPU render + DMA2D scroll */
    spec_engine_set_size(&g_eng, SPEC_N_1024);
    spec_engine_process_hop(&g_eng, g_in_buf, g_out_buf);

    uint32_t dma_cyc = 0U, lin_cyc = 0U, log_cyc = 0U;
    spec_ui_bench_scroll(&g_eng, &dma_cyc, &lin_cyc, &log_cyc);
    printf("  DMA2D 2-pass batch scroll (684x340, 4 cols = 46.4ms) : %7lu cyc (%5.2f ms)\n",
           (unsigned long)dma_cyc, (double)((float)dma_cyc / 216000.0f));
    printf("  Column CPU render (N=1024, 340 px)      : LIN=%5lu cyc (%5.1f us), LOG=%5lu cyc (%5.1f us)\n",
           (unsigned long)lin_cyc, (double)((float)lin_cyc / 216.0f),
           (unsigned long)log_cyc, (double)((float)log_cyc / 216.0f));
    printf("==========================================================================\n\n");
}

static void print_help(void)
{
    printf("Controls (USART1 115200 8N1, touchscreen, or blue USER button):\n");
    printf("  n   : cycle STFT window size (256 / 512 / 1024 / 2048)\n");
    printf("  x   : toggle Linear / Log frequency axis\n");
    printf("  d   : toggle 8B STFT spectral subtraction denoiser (also USER button)\n");
    printf("  c   : capture 0.23 s background noise profile for denoiser\n");
    printf("  f   : freeze / resume waterfall (freeze before SWD framebuffer dump)\n");
    printf("  t   : toggle Dark / Light (print-ready white) UI theme\n");
    printf("  m   : toggle headphone monitor pass-through\n");
    printf("  i   : cycle input source (Auto / Mic / Line-In)\n");
    printf("  +/- : headphone volume +/- 5 (current: %u)\n", (unsigned)g_volume);
    printf("  p/h : print status / show help\n\n");
}

static void handle_event(spec_ui_evt_t evt)
{
    if (evt == SPEC_UI_EVT_CYCLE_SIZE) {
        spec_size_idx_t next = (spec_size_idx_t)((g_eng.size_idx + 1U) % SPEC_N_COUNT);
        spec_engine_set_size(&g_eng, next);
        print_status();
    } else if (evt == SPEC_UI_EVT_TOGGLE_SCALE) {
        g_log_scale = !g_log_scale;
        print_status();
    } else if (evt == SPEC_UI_EVT_TOGGLE_DENOISE) {
        if (!g_eng.denoise_en && !g_eng.noise_ready) {
            spec_engine_start_noise_learn(&g_eng);
            printf("[DENOISE] Learning background noise (0.23 s)...\n");
        }
        spec_engine_set_denoise(&g_eng, !g_eng.denoise_en);
        if (g_eng.denoise_en) BSP_LED_On(LED_GREEN); else BSP_LED_Off(LED_GREEN);
        print_status();
    } else if (evt == SPEC_UI_EVT_LEARN_NOISE) {
        spec_engine_start_noise_learn(&g_eng);
        printf("[DENOISE] Learning background noise (0.23 s)...\n");
    } else if (evt == SPEC_UI_EVT_TOGGLE_FREEZE) {
        g_frozen = !g_frozen;
        print_status();
    } else if (evt == SPEC_UI_EVT_TOGGLE_THEME) {
        g_theme = (g_theme == SPEC_THEME_DARK) ? SPEC_THEME_LIGHT : SPEC_THEME_DARK;
        print_status();
    }
}

/* ---------- Public entry points ---------- */

void app_spec_init(void)
{
    disco_uart_tx_init();
    dwt_init();
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);

    printf("\n\n=== STM32F769I-DISCO Chapter 8: STFT Spectrogram & Denoiser ===\n");
    printf("fs=22050 Hz, hop=%u (11.61 ms), 8A DMA2D waterfall + 8B spectral subtraction\n",
           (unsigned)BLOCK_SIZE);

    if (BSP_SDRAM_Init() != SDRAM_OK) Error_Handler();

    spec_engine_init(&g_eng, (float)AUDIO_FS);

    spec_ui_state_t st = build_ui_state();
    if (!spec_ui_init((uint32_t *)LCD_FB_START_ADDRESS, &st, (float)AUDIO_FS)) {
        printf("WARNING: LCD init failed, continuing with UART-only control.\n");
    }

    run_spec_benchmark();
    /* Reset engine & waterfall to clean initial state (N=1024, dn=OFF) after benchmark */
    spec_engine_init(&g_eng, (float)AUDIO_FS);
    st = build_ui_state();
    spec_ui_redraw_chrome(&st, (float)AUDIO_FS);
    spec_ui_clear_waterfall(&st);
    spec_ui_reset_stats();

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

void app_spec_loop(void)
{
    static uint8_t  prev_btn = 0;
    static uint32_t last_btn_tick = 0;
    static uint32_t last_ts_tick = 0;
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

    /* Enqueue new 1-px column into SRAM FIFO immediately (~0.23 ms, never blocked by DMA2D) */
    if (g_col_pending && g_tx_state == BUF_NONE) {
        g_col_pending = 0;
        spec_ui_state_t st = build_ui_state();
        spec_ui_push_column(&g_eng, &st);
    }

    /* Advance non-blocking DMA2D batch scroll state machine (drains 4 cols per 46.4 ms) */
    spec_ui_service_dma();

    /* Refresh top bar / axes / buttons only when DMA2D is idle */
    if (g_tx_state == BUF_NONE && !spec_ui_is_scrolling()) {
        spec_ui_state_t st = build_ui_state();
        spec_ui_update_chrome(&st, (float)AUDIO_FS);
    }

    uint32_t now = HAL_GetTick();

    /* Blue USER button toggles 8B denoiser */
    uint8_t btn = (BSP_PB_GetState(BUTTON_WAKEUP) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 180U)) {
        last_btn_tick = now;
        handle_event(SPEC_UI_EVT_TOGGLE_DENOISE);
    }
    prev_btn = btn;

    /* Poll touch screen at ~20 Hz without colliding with in-flight DMA2D */
    if (audio_serviced && g_tx_state == BUF_NONE && !spec_ui_is_scrolling() &&
        (now - last_ts_tick >= 50U)) {
        last_ts_tick = now;
        spec_ui_evt_t evt = spec_ui_poll_touch(now);
        if (evt != SPEC_UI_EVT_NONE) {
            handle_event(evt);
        }
        spec_ui_state_t st = build_ui_state();
        spec_ui_update_chrome(&st, (float)AUDIO_FS);
    }

    if (g_input_changed) {
        g_input_changed = 0;
        printf("[INPUT] active=%s (%s)\n",
               g_active_linein ? "Line-In" : "PDM Mic",
               k_input_sel_names[g_input_sel]);
    }

    uint8_t ch = 0;
    if (HAL_UART_Receive(&huart1, &ch, 1, 0) == HAL_OK) {
        if (ch == 'n' || ch == 'N')      handle_event(SPEC_UI_EVT_CYCLE_SIZE);
        else if (ch == 'x' || ch == 'X') handle_event(SPEC_UI_EVT_TOGGLE_SCALE);
        else if (ch == 'd' || ch == 'D') handle_event(SPEC_UI_EVT_TOGGLE_DENOISE);
        else if (ch == 'c' || ch == 'C') handle_event(SPEC_UI_EVT_LEARN_NOISE);
        else if (ch == 'f' || ch == 'F') handle_event(SPEC_UI_EVT_TOGGLE_FREEZE);
        else if (ch == 't' || ch == 'T') handle_event(SPEC_UI_EVT_TOGGLE_THEME);
        else if (ch == 'm' || ch == 'M') {
            g_monitor_on = !g_monitor_on;
            printf("[MON] %s\n", g_monitor_on ? "ON" : "OFF");
        } else if (ch == 'i' || ch == 'I') {
            g_input_sel = (input_sel_t)((g_input_sel + 1U) % INPUT_SEL_COUNT);
            g_line_on_cnt = 0;
            g_line_off_cnt = 0;
            printf("[INPUT] mode=%s\n", k_input_sel_names[g_input_sel]);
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
