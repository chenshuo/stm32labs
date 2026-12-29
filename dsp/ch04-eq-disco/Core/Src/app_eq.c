#include "app_eq.h"

#include "biquad_eq.h"
#include "disco_uart_tx.h"
#include "eq_ui.h"
#include "main.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_sdram.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* 48 kHz full-band stereo audio (256 frames/block = 5.33 ms latency) */
#define AUDIO_FS                BSP_AUDIO_FREQUENCY_48K
#define AUDIO_CHANNELS          2U
#define BLOCK_SIZE              256U
#define HALF_STEREO_LEN         (BLOCK_SIZE * AUDIO_CHANNELS)
#define FULL_STEREO_LEN         (HALF_STEREO_LEN * 2U)
#define SCRATCH_BUFF_SIZE       512U

/* Line-In auto-detect thresholds (after DC blocker, normalized to [-1, +1]) */
#define LINEIN_DETECT_THRESH    0.015f  /* ~ -36 dBFS */
#define LINEIN_ON_BLOCKS        18U     /* ~96 ms of signal to switch to Line-In */
#define LINEIN_OFF_BLOCKS       560U    /* ~3.0 s of silence to fall back to Mic */
#define AUDIO_FIFO_SLOTS        4U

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

/* Stereo DSP working buffers */
static biquad_eq_t g_eq;
static float g_in_l[BLOCK_SIZE];
static float g_in_r[BLOCK_SIZE];
static float g_line_l[BLOCK_SIZE];
static float g_line_r[BLOCK_SIZE];
static float g_out_l[BLOCK_SIZE];
static float g_out_r[BLOCK_SIZE];

/* 1-pole DC blocker states */
static float g_mic_dc_x1 = 0.0f, g_mic_dc_y1 = 0.0f;
static float g_lin_dc_xl1 = 0.0f, g_lin_dc_yl1 = 0.0f;
static float g_lin_dc_xr1 = 0.0f, g_lin_dc_yr1 = 0.0f;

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
static uint8_t              g_bypass = 0;
static fb_theme_t           g_theme = FB_THEME_DARK;
static uint8_t              g_selected_band = 3; /* Default 1 kHz */
static eq_preset_t          g_preset_idx = EQ_PRESET_FLAT;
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

/* ---------- Audio Block Processing ---------- */

static void process_audio_block(const uint16_t *mic_stereo,
                                const uint16_t *line_stereo,
                                uint16_t *out_stereo)
{
    uint32_t t0 = dwt_cycles();
    float line_peak = 0.0f;
    float mic_peak = 0.0f;

    /* 1a. Line-In stereo + 1-pole DC blocker & signal-present detect */
    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        float xl = (float)(int16_t)line_stereo[2U * i] * (1.0f / 32768.0f);
        float xr = (float)(int16_t)line_stereo[2U * i + 1U] * (1.0f / 32768.0f);
        float yl = xl - g_lin_dc_xl1 + 0.997f * g_lin_dc_yl1;
        float yr = xr - g_lin_dc_xr1 + 0.997f * g_lin_dc_yr1;
        g_lin_dc_xl1 = xl; g_lin_dc_yl1 = yl;
        g_lin_dc_xr1 = xr; g_lin_dc_yr1 = yr;
        g_line_l[i] = yl;
        g_line_r[i] = yr;
        float al = fabsf(yl);
        float ar = fabsf(yr);
        if (al > line_peak) line_peak = al;
        if (ar > line_peak) line_peak = ar;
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

    /* 1b. Select stereo Line-In or mono-to-stereo PDM Mic */
    if (g_active_linein) {
        memcpy(g_in_l, g_line_l, sizeof(g_in_l));
        memcpy(g_in_r, g_line_r, sizeof(g_in_r));
        g_last_peak = line_peak;
    } else {
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            int32_t l = (int16_t)mic_stereo[2U * i];
            int32_t r = (int16_t)mic_stereo[2U * i + 1U];
            float x = (float)(l + r) * (2.0f / 32768.0f);
            float y = x - g_mic_dc_x1 + 0.997f * g_mic_dc_y1;
            g_mic_dc_x1 = x;
            g_mic_dc_y1 = y;
            g_in_l[i] = y;
            g_in_r[i] = y;
            float a = fabsf(y);
            if (a > mic_peak) mic_peak = a;
        }
        g_last_peak = mic_peak;
    }

    /* 2. Run 7-band stereo IIR biquad cascade (or bypass) */
    if (g_bypass) {
        memcpy(g_out_l, g_in_l, sizeof(g_out_l));
        memcpy(g_out_r, g_in_r, sizeof(g_out_r));
    } else {
        biquad_eq_process_stereo(&g_eq, g_in_l, g_in_r, g_out_l, g_out_r, BLOCK_SIZE);
    }

    /* 3. Saturate back to 16-bit interleaved stereo PCM */
    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        int32_t sl = __SSAT((int32_t)(g_out_l[i] * 32767.0f), 16);
        int32_t sr = __SSAT((int32_t)(g_out_r[i] * 32767.0f), 16);
        out_stereo[2U * i]      = (uint16_t)(int16_t)sl;
        out_stereo[2U * i + 1U] = (uint16_t)(int16_t)sr;
    }

    g_last_cycles = dwt_cycles() - t0;
}

/* ---------- Console helpers ---------- */

static uint32_t calc_cpu_x10(void)
{
    /* Budget per 256-sample block at 48 kHz @ 216 MHz = 1,152,000 cycles */
    const uint32_t budget = 1152000UL;
    return (uint32_t)(((uint64_t)g_last_cycles * 1000ULL) / budget);
}

static void print_status(void)
{
    uint32_t pct_x10 = calc_cpu_x10();
    printf("[EQ] %s in=%s v=%u cyc=%lu (%lu.%lu%%) ovr=%lu |",
           g_bypass ? "BYP" : "ON ",
           g_active_linein ? "LINE" : "MIC",
           (unsigned)g_volume,
           (unsigned long)g_last_cycles,
           (unsigned long)(pct_x10 / 10U),
           (unsigned long)(pct_x10 % 10U),
           (unsigned long)g_overruns);
    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        printf(" %s:%+ld", k_eq_bands[b].label, (long)lroundf(g_eq.gain_db[b]));
    }
    printf("\n");
}

static void print_help(void)
{
    printf("Controls (USART1 115200 8N1, touchscreen, or blue USER button):\n");
    printf("  1..7 : select band (1=125, 2=250, 3=500, 4=1k, 5=2k, 6=4k, 7=8k Hz)\n");
    printf("  u/d  : selected band +1 / -1 dB (U/D for +/-3 dB)\n");
    printf("  b    : toggle EQ ON / BYPASS (or press blue USER button)\n");
    printf("  0    : reset all bands to Flat (0 dB)\n");
    printf("  p    : cycle EQ presets (Flat / Bass / Vocal / V-Shape / Phone)\n");
    printf("  i    : cycle input source (Auto / Mic / Line-In)\n");
    printf("  +/-  : headphone volume +/- 5 (current: %u)\n", (unsigned)g_volume);
    printf("  s    : print status & band gains\n");
    printf("  h    : show this help\n\n");
}

/* ---------- Public entry points ---------- */

void app_eq_init(void)
{
    disco_uart_tx_init();
    dwt_init();
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);

    printf("\n\n=== STM32F769I-DISCO Chapter 4: 7-Band IIR Equalizer ===\n");
    printf("fs=48000 Hz, B=%u (5.33 ms), 7 cascaded DF2T biquads (RBJ Cookbook)\n",
           (unsigned)BLOCK_SIZE);

    if (BSP_SDRAM_Init() != SDRAM_OK) {
        printf("ERROR: BSP_SDRAM_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }

    biquad_eq_init(&g_eq, (float)AUDIO_FS);

    eq_ui_status_t st = {
        .bypass = g_bypass,
        .active_linein = g_active_linein,
        .selected_band = g_selected_band,
        .cpu_x10 = 0,
        .peak = 0.0f,
        .theme = g_theme
    };
    if (!eq_ui_init((uint32_t *)LCD_FB_START_ADDRESS, &g_eq, &st)) {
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

void app_eq_loop(void)
{
    static uint8_t  prev_btn = 0;
    static uint32_t last_btn_tick = 0;
    static uint32_t last_ui_tick = 0;

    buf_state_t state = g_tx_state;
    if (state != BUF_NONE) {
        g_tx_state = BUF_NONE;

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

    /* Non-blocking blue USER button toggles EQ ON / BYPASS */
    uint8_t btn = (BSP_PB_GetState(BUTTON_WAKEUP) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 150U)) {
        last_btn_tick = now;
        g_bypass = !g_bypass;
        if (g_bypass) BSP_LED_Off(LED_GREEN); else BSP_LED_On(LED_GREEN);
        print_status();
    }
    prev_btn = btn;

    /* Poll capacitive touchscreen & refresh LCD at ~20 Hz */
    if (g_tx_state == BUF_NONE && (now - last_ui_tick >= 50U)) {
        last_ui_tick = now;
        eq_ui_event_t evt = eq_ui_poll_touch(now);
        if (evt.type == EQ_UI_EVT_BAND_CHANGED) {
            g_selected_band = evt.band;
            biquad_eq_set_band_db(&g_eq, evt.band, evt.gain_db);
        } else if (evt.type == EQ_UI_EVT_TOGGLE_BYPASS) {
            g_bypass = !g_bypass;
            if (g_bypass) BSP_LED_Off(LED_GREEN); else BSP_LED_On(LED_GREEN);
        } else if (evt.type == EQ_UI_EVT_PRESET) {
            g_preset_idx = evt.preset;
            biquad_eq_apply_preset(&g_eq, evt.preset);
            g_bypass = 0;
            BSP_LED_On(LED_GREEN);
            printf("[PRESET] %s\n", k_eq_preset_names[evt.preset]);
        } else if (evt.type == EQ_UI_EVT_CYCLE_INPUT) {
            g_input_sel = (input_sel_t)((g_input_sel + 1U) % INPUT_SEL_COUNT);
            g_line_on_cnt = 0;
            g_line_off_cnt = 0;
            printf("[INPUT] mode=%s\n", k_input_sel_names[g_input_sel]);
        } else if (evt.type == EQ_UI_EVT_TOGGLE_THEME) {
            g_theme = (g_theme == FB_THEME_DARK) ? FB_THEME_LIGHT : FB_THEME_DARK;
            printf("[THEME] %s\n", (g_theme == FB_THEME_LIGHT) ? "LIGHT" : "DARK");
        }

        eq_ui_status_t st = {
            .bypass = g_bypass,
            .active_linein = g_active_linein,
            .selected_band = g_selected_band,
            .cpu_x10 = calc_cpu_x10(),
            .peak = g_last_peak,
            .theme = g_theme
        };
        eq_ui_update(&g_eq, &st);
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
        if (ch >= '1' && ch <= '7') {
            g_selected_band = (uint8_t)(ch - '1');
            printf("[BAND] %u (%s Hz) = %+.1f dB\n",
                   (unsigned)(g_selected_band + 1U),
                   k_eq_bands[g_selected_band].label,
                   (double)g_eq.gain_db[g_selected_band]);
        } else if (ch == 'u' || ch == 'U') {
            float step = (ch == 'U') ? 3.0f : 1.0f;
            biquad_eq_set_band_db(&g_eq, g_selected_band, g_eq.gain_db[g_selected_band] + step);
            print_status();
        } else if (ch == 'd' || ch == 'D') {
            float step = (ch == 'D') ? 3.0f : 1.0f;
            biquad_eq_set_band_db(&g_eq, g_selected_band, g_eq.gain_db[g_selected_band] - step);
            print_status();
        } else if (ch == 'b' || ch == 'B') {
            g_bypass = !g_bypass;
            if (g_bypass) BSP_LED_Off(LED_GREEN); else BSP_LED_On(LED_GREEN);
            print_status();
        } else if (ch == '0') {
            g_preset_idx = EQ_PRESET_FLAT;
            biquad_eq_apply_preset(&g_eq, EQ_PRESET_FLAT);
            print_status();
        } else if (ch == 'p' || ch == 'P') {
            g_preset_idx = (eq_preset_t)((g_preset_idx + 1U) % EQ_PRESET_COUNT);
            biquad_eq_apply_preset(&g_eq, g_preset_idx);
            g_bypass = 0;
            BSP_LED_On(LED_GREEN);
            printf("[PRESET] %s\n", k_eq_preset_names[g_preset_idx]);
            print_status();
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
        } else if (ch == 's' || ch == 'S') {
            print_status();
        } else if (ch == 't' || ch == 'T') {
            g_theme = (g_theme == FB_THEME_DARK) ? FB_THEME_LIGHT : FB_THEME_DARK;
            printf("[THEME] %s\n", (g_theme == FB_THEME_LIGHT) ? "LIGHT" : "DARK");
        } else if (ch == 'h' || ch == 'H') {
            print_help();
        }
    }
}
