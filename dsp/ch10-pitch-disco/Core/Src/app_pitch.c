#include "app_pitch.h"

#include "disco_uart_tx.h"
#include "main.h"
#include "pitch_engine.h"
#include "pitch_ui.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_sdram.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Audio stream settings: 32 kHz exact match to Chapter 10.4 pitch-shift experiment */
#define AUDIO_FS            BSP_AUDIO_FREQUENCY_32K
#define AUDIO_CHANNELS      2U
#define BLOCK_SIZE          256U                /* 8.00 ms per block @ 32 kHz */

/* Double-buffered stereo PCM buffers (half = 256 stereo frames = 512 uint16_t) */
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

static const char *k_input_sel_names[INPUT_SEL_COUNT] = {
    "Auto (Line-In > Mic)",
    "PDM Mic",
    "Line-In (3.5 mm)"
};

/* Line-In auto-detect thresholds (after DC blocker, normalized to [-1, +1]) */
#define LINEIN_DETECT_THRESH    0.015f  /* ~ -36 dBFS */
#define LINEIN_ON_BLOCKS        12U     /* ~96 ms of signal to switch to Line-In */
#define LINEIN_OFF_BLOCKS       375U    /* ~3.0 s of silence to fall back to Mic */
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
static float g_out_buf[BLOCK_SIZE];
static float g_line_buf[BLOCK_SIZE];
static pitch_engine_t g_pitch;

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
static uint8_t              g_frozen = 0;
static fb_theme_t           g_theme = FB_THEME_DARK;
static input_sel_t          g_input_sel = INPUT_AUTO;
static uint8_t              g_active_linein = 0;
static uint8_t              g_input_changed = 0;
static uint32_t             g_line_on_cnt = 0;
static uint32_t             g_line_off_cnt = 0;
static uint8_t              g_volume = 60;
static uint32_t             g_last_cycles = 0;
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

static inline uint32_t dwt_cycles(void)
{
    return DWT->CYCCNT;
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

void BSP_AUDIO_IN_Error_CallBack(void)
{
    BSP_LED_On(LED_RED);
}

void BSP_AUDIO_OUT_Error_CallBack(void)
{
    BSP_LED_On(LED_RED);
}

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

    /* Keep DMA2_Stream4 IRQ disabled until HAL_SAI_Receive_DMA() and custom
     * callback assignment complete so BSP's HAL_SAI_Rx*Callback is bypassed. */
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

/* ---------- Audio processing block ---------- */

static void process_audio_block(const uint16_t *in_stereo,
                                const uint16_t *line_stereo,
                                uint16_t *out_stereo)
{
    uint32_t t0 = dwt_cycles();
    float mic_peak = 0.0f;
    float line_peak = 0.0f;

    /* 1a. Line-In stereo -> mono float + 1-pole DC blocker & signal-present detect */
    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        int32_t l = (int16_t)line_stereo[2U * i];
        int32_t r = (int16_t)line_stereo[2U * i + 1U];
        float x = (float)(l + r) * (0.5f / 32768.0f);
        float y = x - g_line_dc_x1 + 0.996f * g_line_dc_y1;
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

    /* 1b. Select Line-In or Stereo PDM mic -> mono float + 1-pole DC blocker */
    if (g_active_linein) {
        memcpy(g_in_buf, g_line_buf, BLOCK_SIZE * sizeof(float));
        g_last_peak = line_peak;
    } else {
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            int32_t l = (int16_t)in_stereo[2U * i];
            int32_t r = (int16_t)in_stereo[2U * i + 1U];
            float x = (float)(l + r) * (2.0f / 32768.0f);
            float y = x - g_dc_x1 + 0.996f * g_dc_y1;
            g_dc_x1 = x;
            g_dc_y1 = y;
            g_in_buf[i] = y;
            float a = fabsf(y);
            if (a > mic_peak) mic_peak = a;
        }
        g_last_peak = mic_peak;
    }

    /* 1. Real-time pitch shift + YIN pitch detection + Auto-Tune */
    pitch_engine_process_block(&g_pitch, g_in_buf, g_out_buf);

    /* 2. Headphone output (soft-clipped to 16-bit PCM) */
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

    g_last_cycles = dwt_cycles() - t0;
}

/* ---------- Console & UI helpers ---------- */

static float get_cpu_pct(void)
{
    /* Budget per 256-sample block at 32000 Hz @ 216 MHz = 1,728,000 cycles (8.00 ms) */
    return 100.0f * (float)g_last_cycles / 1728000.0f;
}

static void print_status(void)
{
    uint32_t peak_pct = (uint32_t)(g_last_peak * 100.0f);
    printf("[PITCH] mode=%s semi=%+ld %s in=%s f0=%.1fHz(%s%+ldc)->%s cpu=%.1f%% pk=%lu%% ovr=%lu\n",
           k_pitch_mode_short[g_pitch.mode],
           (long)g_pitch.semitones,
           g_pitch.use_wsola ? "WSOLA" : "OLA",
           g_active_linein ? "LINE" : "MIC",
           (double)g_pitch.in_f0_hz,
           g_pitch.in_note,
           (long)g_pitch.in_cents,
           g_pitch.out_note,
           (double)get_cpu_pct(),
           (unsigned long)peak_pct,
           (unsigned long)g_overruns);
}

static void fill_pitch_bench_block(float *buf, float *phase, uint32_t *seed)
{
    const float dp = 2.0f * 3.14159265358979323846f * 450.0f / 32000.0f;
    float p = *phase;
    uint32_t s = *seed;
    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        s = s * 1664525U + 1013904223U;
        float noise = ((float)(int32_t)(s >> 8) / 8388608.0f) * 0.01f;
        buf[i] = 0.35f * sinf(p) + 0.15f * sinf(2.0f * p) + 0.08f * sinf(3.0f * p) + noise;
        p += dp;
        if (p >= 2.0f * 3.14159265358979323846f) {
            p -= 2.0f * 3.14159265358979323846f;
        }
    }
    *phase = p;
    *seed = s;
}

static void run_pitch_benchmark(void)
{
    static const struct {
        const char  *label;
        pitch_mode_t mode;
        uint8_t      wsola;
        int32_t      semi;
    } k_cases[] = {
        { "BYPASS (YIN only)   ", PITCH_MODE_BYPASS,   1U, 7 },
        { "SHIFT +7st (OLA)    ", PITCH_MODE_SHIFT,    0U, 7 },
        { "SHIFT +7st (WSOLA)  ", PITCH_MODE_SHIFT,    1U, 7 },
        { "AUTOTUNE (WSOLA+YIN)", PITCH_MODE_AUTOTUNE, 1U, 0 },
        { "HARMONY +7st (WSOLA)", PITCH_MODE_HARMONY,  1U, 7 },
    };
    const uint32_t budget_cyc = 1728000U; /* 256 / 32000 s @ 216 MHz */
    float phase = 0.0f;
    uint32_t seed = 0x12345678U;

    printf("\n=== Chapter 10 WSOLA + YIN Pitch Benchmark (@ 216 MHz, -O2, DTCM) ===\n");
    printf("fs=32000 Hz, B=256 (8.00 ms = %lu cyc/blk), 16-blk avg/peak\n",
           (unsigned long)budget_cyc);

    for (uint32_t c = 0; c < sizeof(k_cases) / sizeof(k_cases[0]); c++) {
        pitch_engine_init(&g_pitch, (float)AUDIO_FS);
        pitch_engine_set_mode(&g_pitch, k_cases[c].mode);
        pitch_engine_set_wsola(&g_pitch, k_cases[c].wsola);
        pitch_engine_set_semitones(&g_pitch, k_cases[c].semi);

        for (uint32_t b = 0; b < 8U; b++) {
            fill_pitch_bench_block(g_in_buf, &phase, &seed);
            pitch_engine_process_block(&g_pitch, g_in_buf, g_out_buf);
        }

        uint64_t sum = 0ULL;
        uint32_t peak = 0U;
        for (uint32_t b = 0; b < 16U; b++) {
            fill_pitch_bench_block(g_in_buf, &phase, &seed);
            __disable_irq();
            uint32_t t0 = dwt_cycles();
            pitch_engine_process_block(&g_pitch, g_in_buf, g_out_buf);
            uint32_t cyc = dwt_cycles() - t0;
            __enable_irq();
            sum += cyc;
            if (cyc > peak) peak = cyc;
        }
        uint32_t avg = (uint32_t)(sum / 16ULL);
        float avg_us = (float)avg / 216.0f;
        float avg_pct = 100.0f * (float)avg / (float)budget_cyc;
        printf("  %s : avg=%6lu peak=%6lu (%6.1f us, %4.1f%%)\n",
               k_cases[c].label,
               (unsigned long)avg,
               (unsigned long)peak,
               (double)avg_us,
               (double)avg_pct);
    }
    printf("=====================================================================\n\n");
}

static void toggle_monitor(void)
{
    g_monitor_on = !g_monitor_on;
    if (g_monitor_on) BSP_LED_On(LED_GREEN); else BSP_LED_Off(LED_GREEN);
    printf("[MON] headphone monitor %s\n", g_monitor_on ? "ON" : "MUTED");
}

static void handle_ui_event(pitch_ui_evt_t evt)
{
    if (evt == PITCH_UI_EVT_CYCLE_MODE) {
        pitch_mode_t next = (pitch_mode_t)((g_pitch.mode + 1U) % PITCH_MODE_COUNT);
        pitch_engine_set_mode(&g_pitch, next);
        printf("[MODE] %s\n", k_pitch_mode_names[g_pitch.mode]);
        print_status();
    } else if (evt == PITCH_UI_EVT_SEMI_DOWN) {
        pitch_engine_set_semitones(&g_pitch, g_pitch.semitones - 1);
        print_status();
    } else if (evt == PITCH_UI_EVT_SEMI_UP) {
        pitch_engine_set_semitones(&g_pitch, g_pitch.semitones + 1);
        print_status();
    } else if (evt == PITCH_UI_EVT_TOGGLE_WSOLA) {
        pitch_engine_set_wsola(&g_pitch, !g_pitch.use_wsola);
        printf("[ALGO] %s\n", g_pitch.use_wsola ? "WSOLA (phase-aligned)" : "OLA (naive Fairbanks)");
        print_status();
    } else if (evt == PITCH_UI_EVT_TOGGLE_FREEZE) {
        g_frozen = !g_frozen;
        print_status();
    } else if (evt == PITCH_UI_EVT_TOGGLE_THEME) {
        g_theme = (g_theme == FB_THEME_DARK) ? FB_THEME_LIGHT : FB_THEME_DARK;
        printf("[THEME] %s\n", (g_theme == FB_THEME_LIGHT) ? "LIGHT" : "DARK");
    }
}

static void print_help(void)
{
    printf("Controls (USART1 115200 8N1, touchscreen, or blue USER button):\n");
    printf("  0-3 : select mode (0=BYPASS, 1=SHIFT, 2=AUTOTUNE, 3=HARMONY; USER btn cycles)\n");
    printf("  [/] : manual pitch shift -1 / +1 semitone (-12..+12, current: %+ld)\n",
           (long)g_pitch.semitones);
    printf("  w   : toggle WSOLA phase alignment vs naive Fairbanks OLA\n");
    printf("  f   : freeze / resume LCD display\n");
    printf("  t   : toggle color theme (DARK / white print-ready LIGHT)\n");
    printf("  m   : mute / unmute headphone monitor\n");
    printf("  i   : cycle input source (Auto / Mic / Line-In)\n");
    printf("  +/- : headphone volume +/- 5 (current: %u)\n", (unsigned)g_volume);
    printf("  p   : print pitch & CPU status\n");
    printf("  h   : show this help\n\n");
}

static pitch_ui_state_t make_ui_state(void)
{
    pitch_ui_state_t st = {
        .active_linein = g_active_linein,
        .frozen = g_frozen,
        .theme = g_theme,
        .mode = g_pitch.mode,
        .semitones = g_pitch.semitones,
        .use_wsola = g_pitch.use_wsola,
        .cpu_pct = get_cpu_pct()
    };
    return st;
}

/* ---------- Public entry points ---------- */

void app_pitch_init(void)
{
    disco_uart_tx_init();
    dwt_init();
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);

    printf("\n\n=== STM32F769I-DISCO Chapter 10: Real-Time Pitch Shift & Auto-Tune ===\n");
    printf("fs=32000 Hz, B=%u (8.00 ms), WSOLA/OLA Dual-Head + YIN Pitch Detector\n",
           (unsigned)BLOCK_SIZE);
    printf("PLEASE WEAR HEADPHONES (3.5 mm jack) or press 'm' to mute monitor!\n");

    if (BSP_SDRAM_Init() != SDRAM_OK) {
        printf("ERROR: BSP_SDRAM_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }

    pitch_engine_init(&g_pitch, (float)AUDIO_FS);
    run_pitch_benchmark();
    pitch_engine_init(&g_pitch, (float)AUDIO_FS);
    pitch_ui_state_t st = make_ui_state();
    if (!pitch_ui_init((uint32_t *)LCD_FB_START_ADDRESS, &g_pitch, &st)) {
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

    /* Initialize WM8994 (Headphone OUT + Line-In IN1) and SAI1_Block_A Master TX */
    if (BSP_AUDIO_OUT_Init(OUTPUT_DEVICE_HEADPHONE | INPUT_DEVICE_INPUT_LINE_1,
                           g_volume, AUDIO_FS) != AUDIO_OK) {
        printf("ERROR: BSP_AUDIO_OUT_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
    BSP_AUDIO_OUT_SetAudioFrameSlot(CODEC_AUDIOFRAME_SLOT_02);

    /* Configure SAI1_Block_B Slave RX synchronous to SAI1_Block_A (started below) */
    linein_sai_init();

    if (g_monitor_on) {
        BSP_LED_On(LED_GREEN);
    }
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

void app_pitch_loop(void)
{
    static uint8_t  prev_btn = 0;
    static uint32_t last_btn_tick = 0;
    static uint32_t last_ui_tick = 0;
    static uint32_t last_stat_tick = 0;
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

    /* Non-blocking blue USER button cycles pitch mode */
    uint8_t btn = (BSP_PB_GetState(BUTTON_WAKEUP) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 150U)) {
        last_btn_tick = now;
        handle_ui_event(PITCH_UI_EVT_CYCLE_MODE);
    }
    prev_btn = btn;

    /* Refresh LCD & poll touchscreen right after servicing an audio block */
    if (audio_serviced && g_tx_state == BUF_NONE && (now - last_ui_tick >= 65U)) {
        last_ui_tick = now;
        pitch_ui_evt_t evt = pitch_ui_poll_touch(now);
        if (evt != PITCH_UI_EVT_NONE) {
            handle_ui_event(evt);
        }
        pitch_ui_state_t st = make_ui_state();
        pitch_ui_update(&g_pitch, &st);
    }

    if (g_input_changed) {
        g_input_changed = 0;
        printf("[INPUT] active=%s (%s)\n",
               g_active_linein ? "Line-In" : "PDM Mic",
               k_input_sel_names[g_input_sel]);
    }
    if (now - last_stat_tick >= 3000U) {
        last_stat_tick = now;
        print_status();
    }

    /* Non-blocking single-char serial command poll */
    uint8_t ch = 0;
    if (HAL_UART_Receive(&huart1, &ch, 1, 0) == HAL_OK) {
        if (ch >= '0' && ch <= '3') {
            pitch_engine_set_mode(&g_pitch, (pitch_mode_t)(ch - '0'));
            printf("[MODE] %s\n", k_pitch_mode_names[g_pitch.mode]);
            print_status();
        } else if (ch == '[') {
            handle_ui_event(PITCH_UI_EVT_SEMI_DOWN);
        } else if (ch == ']') {
            handle_ui_event(PITCH_UI_EVT_SEMI_UP);
        } else if (ch == 'w' || ch == 'W') {
            handle_ui_event(PITCH_UI_EVT_TOGGLE_WSOLA);
        } else if (ch == 'f' || ch == 'F') {
            handle_ui_event(PITCH_UI_EVT_TOGGLE_FREEZE);
        } else if (ch == 't' || ch == 'T') {
            handle_ui_event(PITCH_UI_EVT_TOGGLE_THEME);
        } else if (ch == 'm' || ch == 'M') {
            toggle_monitor();
        } else if (ch == 'i' || ch == 'I') {
            g_input_sel = (input_sel_t)((g_input_sel + 1) % INPUT_SEL_COUNT);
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
