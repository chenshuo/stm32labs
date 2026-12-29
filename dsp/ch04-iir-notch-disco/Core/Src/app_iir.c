#include "app_iir.h"

#include "disco_uart_tx.h"
#include "main.h"
#include "notch_engine.h"
#include "notch_ui.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_sdram.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Audio stream settings: 22.05 kHz low-latency blocks for closed-loop howling experiments */
#define AUDIO_FS            BSP_AUDIO_FREQUENCY_22K
#define AUDIO_CHANNELS      2U
#define BLOCK_SIZE          128U                /* 5.80 ms per block @ 22.05 kHz */

/* Double-buffered stereo PCM buffers (half = 128 stereo frames = 256 uint16_t) */
#define HALF_STEREO_LEN     (BLOCK_SIZE * AUDIO_CHANNELS)
#define FULL_STEREO_LEN     (HALF_STEREO_LEN * 2U)
#define SCRATCH_BUFF_SIZE   512U                /* 256 int32_t per DFSDM channel */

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
#define LINEIN_ON_BLOCKS        16U     /* ~93 ms of signal to switch to Line-In */
#define LINEIN_OFF_BLOCKS       516U    /* ~3.0 s of silence to fall back to Mic */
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
static notch_engine_t g_notch;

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
static uint8_t              g_volume = 50;      /* conservative initial volume for speaker loop */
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
        float y = x - g_line_dc_x1 + 0.995f * g_line_dc_y1;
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
            float y = x - g_dc_x1 + 0.995f * g_dc_y1;
            g_dc_x1 = x;
            g_dc_y1 = y;
            g_in_buf[i] = y;
            float a = fabsf(y);
            if (a > mic_peak) mic_peak = a;
        }
        g_last_peak = mic_peak;
    }

    /* 2. Apply loop gain + cascaded DF2T notch slots + 512-pt FFT howling detector */
    notch_engine_process_block(&g_notch, g_in_buf, g_out_buf);

    /* 3. Output stage with soft limiter (tanhf) + hard 16-bit clamp to protect ears & speaker */
    if (g_monitor_on) {
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            float limited = tanhf(g_out_buf[i]);
            int32_t s = __SSAT((int32_t)(limited * 32767.0f), 16);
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

static void print_status(void)
{
    /* Budget per 128-sample block at 22050 Hz @ 216 MHz = 1,253,878 cycles (5.80 ms) */
    const uint32_t budget = 1253878UL;
    uint32_t pct_x100 = (uint32_t)(((uint64_t)g_last_cycles * 10000ULL) / budget);
    uint32_t peak_pct = (uint32_t)(g_last_peak * 100.0f);
    printf("[NHS] %s slots=%lu/%u Q=%.0f g=%.2fx in=%s v=%u cyc=%lu (%lu.%02lu%%) pk=%lu%% ovr=%lu\n",
           g_notch.nhs_en ? "ON" : "OFF",
           (unsigned long)g_notch.num_active,
           (unsigned)NOTCH_MAX_SLOTS,
           (double)g_notch.q_factor,
           (double)g_notch.loop_gain,
           g_active_linein ? "LINE" : "MIC",
           (unsigned)g_volume,
           (unsigned long)g_last_cycles,
           (unsigned long)(pct_x100 / 100U),
           (unsigned long)(pct_x100 % 100U),
           (unsigned long)peak_pct,
           (unsigned long)g_overruns);
}

static void fill_notch_bench_block(float *buf, uint32_t *sample_idx, uint32_t *seed)
{
    const float w1 = 2.0f * 3.14159265358979323846f * 1000.0f / 22050.0f;
    const float w2 = 2.0f * 3.14159265358979323846f * 2850.0f / 22050.0f;
    uint32_t n = *sample_idx;
    uint32_t s = *seed;
    for (uint32_t i = 0; i < BLOCK_SIZE; i++, n++) {
        s = s * 1664525U + 1013904223U;
        float noise = ((float)(int32_t)(s >> 8) / 8388608.0f) * 0.05f;
        buf[i] = 0.25f * sinf(w1 * (float)n) + 0.15f * sinf(w2 * (float)n) + noise;
    }
    *sample_idx = n;
    *seed = s;
}

static void run_notch_benchmark(void)
{
    static const float k_slots3[3] = { 1000.0f, 2200.0f, 3800.0f };
    static const float k_slots6[6] = { 800.0f, 1400.0f, 2100.0f, 3000.0f, 4200.0f, 5600.0f };
    static const struct {
        const char  *label;
        uint8_t      nhs_en;
        uint8_t      n_slots;
        const float *freqs;
    } k_cases[] = {
        { "NHS OFF (0 slots)", 0U, 0U, NULL     },
        { "NHS ON  (0 slots)", 1U, 0U, NULL     },
        { "NHS ON  (3 slots)", 1U, 3U, k_slots3 },
        { "NHS ON  (6 slots)", 1U, 6U, k_slots6 },
    };
    const uint32_t budget_cyc = 1253878U; /* 128 / 22050 s @ 216 MHz */
    uint32_t sample_idx = 0U;
    uint32_t seed = 0x12345678U;

    printf("\n=== Chapter 4 IIR Notch + 512-pt FFT NHS Benchmark (@ 216 MHz, -O2, DTCM) ===\n");
    printf("fs=22050 Hz, B=128 (5.80 ms = %lu cyc/blk), 8-blk avg (4 odd + 4 even FFT)\n",
           (unsigned long)budget_cyc);

    for (uint32_t c = 0; c < sizeof(k_cases) / sizeof(k_cases[0]); c++) {
        notch_engine_init(&g_notch, (float)AUDIO_FS);
        notch_engine_set_nhs(&g_notch, k_cases[c].nhs_en);
        for (uint32_t s = 0; s < k_cases[c].n_slots; s++) {
            notch_engine_add_slot(&g_notch, k_cases[c].freqs[s]);
        }

        /* Prime 4 blocks (512 samples) so ring buffers are full and hop_cnt is even */
        for (uint32_t b = 0; b < 4U; b++) {
            fill_notch_bench_block(g_in_buf, &sample_idx, &seed);
            notch_engine_process_block(&g_notch, g_in_buf, g_out_buf);
        }

        uint64_t sum_odd = 0ULL, sum_even = 0ULL;
        for (uint32_t b = 0; b < 8U; b++) {
            fill_notch_bench_block(g_in_buf, &sample_idx, &seed);
            uint32_t is_fft_blk = ((g_notch.hop_cnt + 1U) & 1U) == 0U;
            __disable_irq();
            uint32_t t0 = dwt_cycles();
            notch_engine_process_block(&g_notch, g_in_buf, g_out_buf);
            uint32_t cyc = dwt_cycles() - t0;
            __enable_irq();
            if (is_fft_blk) sum_even += cyc; else sum_odd += cyc;
        }
        uint32_t filt_cyc = (uint32_t)(sum_odd / 4ULL);
        uint32_t fft_cyc  = (uint32_t)(sum_even / 4ULL);
        uint32_t avg_cyc  = (uint32_t)((sum_odd + sum_even) / 8ULL);
        float avg_pct = 100.0f * (float)avg_cyc / (float)budget_cyc;
        printf("  %s : filt=%5lu fft_blk=%6lu avg=%6lu (%4.1f%%)\n",
               k_cases[c].label,
               (unsigned long)filt_cyc,
               (unsigned long)fft_cyc,
               (unsigned long)avg_cyc,
               (double)avg_pct);
    }
    printf("============================================================================\n\n");
}

static void toggle_monitor(void)
{
    g_monitor_on = !g_monitor_on;
    if (g_monitor_on) BSP_LED_On(LED_GREEN); else BSP_LED_Off(LED_GREEN);
    printf("[MON] output %s\n", g_monitor_on ? "ON" : "MUTED");
}

static void handle_ui_event(notch_ui_evt_t evt)
{
    if (evt == NOTCH_UI_EVT_TOGGLE_NHS) {
        notch_engine_set_nhs(&g_notch, !g_notch.nhs_en);
        printf("[NHS] %s\n", g_notch.nhs_en ? "ENABLED" : "BYPASSED");
        print_status();
    } else if (evt == NOTCH_UI_EVT_CLEAR_SLOTS) {
        notch_engine_clear_slots(&g_notch);
        printf("[NHS] cleared all notch slots\n");
        print_status();
    } else if (evt == NOTCH_UI_EVT_GAIN_DOWN) {
        notch_engine_set_gain(&g_notch, g_notch.loop_gain * 0.8f);
        print_status();
    } else if (evt == NOTCH_UI_EVT_GAIN_UP) {
        notch_engine_set_gain(&g_notch, g_notch.loop_gain * 1.25f);
        print_status();
    } else if (evt == NOTCH_UI_EVT_CYCLE_Q) {
        notch_engine_cycle_q(&g_notch);
        printf("[NHS] Q=%.0f\n", (double)g_notch.q_factor);
        print_status();
    } else if (evt == NOTCH_UI_EVT_TOGGLE_THEME) {
        g_theme = (g_theme == FB_THEME_DARK) ? FB_THEME_LIGHT : FB_THEME_DARK;
        printf("[THEME] %s\n", (g_theme == FB_THEME_LIGHT) ? "LIGHT" : "DARK");
    }
}

static void print_help(void)
{
    printf("Controls (USART1 115200 8N1, touchscreen, or blue USER button):\n");
    printf("  n   : Toggle automatic howling suppression NHS ON/OFF (also blue USER button)\n");
    printf("  c   : Clear all locked notch slots\n");
    printf("  g/G : Decrease / Increase digital loop gain x0.8 / x1.25\n");
    printf("  q   : Cycle notch Q factor (20 / 30 / 60)\n");
    printf("  k   : Cycle Pre-Notch peak-hold mode (HOLD 3s / INF HOLD / INSTANT)\n");
    printf("  f   : Freeze / resume spectrum display\n");
    printf("  t   : Toggle color theme (DARK / white print-ready LIGHT)\n");
    printf("  m   : Mute / unmute speaker output\n");
    printf("  i   : Cycle input source (Auto / Mic / Line-In)\n");
    printf("  +/- : Output volume +/- 5 (current: %u)\n", (unsigned)g_volume);
    printf("  p   : Print status & locked notch frequencies\n");
    printf("  h   : Show this help\n\n");
}

static notch_ui_state_t make_ui_state(void)
{
    notch_ui_state_t st = {
        .active_linein = g_active_linein,
        .nhs_en = g_notch.nhs_en,
        .frozen = g_frozen,
        .theme = g_theme,
        .loop_gain = g_notch.loop_gain,
        .q_factor = g_notch.q_factor,
        .num_active = g_notch.num_active
    };
    return st;
}

/* ---------- Public entry points ---------- */

void app_iir_init(void)
{
    disco_uart_tx_init();
    dwt_init();
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);

    printf("\n\n=== STM32F769I-DISCO Chapter 4: Real-Time IIR Notch & Howling Suppressor ===\n");
    printf("fs=22050 Hz, B=%u (5.80 ms), %u cascaded DF2T notch slots + 512-pt FFT NHS\n",
           (unsigned)BLOCK_SIZE, (unsigned)NOTCH_MAX_SLOTS);
    printf("WARNING: Connect desktop speaker to 3.5 mm OUT for closed-loop test; DO NOT wear in-ear headphones!\n");

    if (BSP_SDRAM_Init() != SDRAM_OK) {
        printf("ERROR: BSP_SDRAM_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }

    notch_engine_init(&g_notch, (float)AUDIO_FS);
    run_notch_benchmark();
    notch_engine_init(&g_notch, (float)AUDIO_FS);
    notch_ui_state_t st = make_ui_state();
    if (!notch_ui_init((uint32_t *)LCD_FB_START_ADDRESS, &g_notch, &st)) {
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

void app_iir_loop(void)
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

    /* Non-blocking blue USER button toggles NHS ON/OFF */
    uint8_t btn = (BSP_PB_GetState(BUTTON_WAKEUP) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 150U)) {
        last_btn_tick = now;
        handle_ui_event(NOTCH_UI_EVT_TOGGLE_NHS);
    }
    prev_btn = btn;

    /* Refresh LCD & poll touchscreen right after servicing an audio block */
    if (audio_serviced && g_tx_state == BUF_NONE && (now - last_ui_tick >= 65U)) {
        last_ui_tick = now;
        notch_ui_evt_t evt = notch_ui_poll_touch(now);
        if (evt != NOTCH_UI_EVT_NONE) {
            handle_ui_event(evt);
        }
        notch_ui_state_t st = make_ui_state();
        notch_ui_update(&g_notch, &st);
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
        if (ch == 'n' || ch == 'N') {
            handle_ui_event(NOTCH_UI_EVT_TOGGLE_NHS);
        } else if (ch == 'c' || ch == 'C') {
            handle_ui_event(NOTCH_UI_EVT_CLEAR_SLOTS);
        } else if (ch == 'g') {
            handle_ui_event(NOTCH_UI_EVT_GAIN_DOWN);
        } else if (ch == 'G') {
            handle_ui_event(NOTCH_UI_EVT_GAIN_UP);
        } else if (ch == 'q' || ch == 'Q') {
            handle_ui_event(NOTCH_UI_EVT_CYCLE_Q);
        } else if (ch == 'k' || ch == 'K') {
            notch_engine_cycle_peak_mode(&g_notch);
            printf("[PEAK] mode=%s\n", k_notch_peak_mode_names[g_notch.peak_mode]);
        } else if (ch == 'f' || ch == 'F') {
            g_frozen = !g_frozen;
            print_status();
        } else if (ch == 't' || ch == 'T') {
            handle_ui_event(NOTCH_UI_EVT_TOGGLE_THEME);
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
