#include "app_reverb.h"

#include "arm_math.h"
#include "disco_uart_tx.h"
#include "main.h"
#include "schroeder_reverb.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Audio stream settings: 22.05 kHz exact match to Chapter 2 UPOLA & Chapter 4 §4.6 */
#define AUDIO_FS            BSP_AUDIO_FREQUENCY_22K
#define AUDIO_CHANNELS      2U
#define BLOCK_SIZE          128U                /* 5.80 ms per block @ 22.05 kHz */
#define BLOCK_CYCLE_BUDGET  1253878UL           /* 5.805 ms @ 216 MHz */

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

static const char *const k_input_sel_names[INPUT_SEL_COUNT] = {
    "Auto (Line-In > Mic)",
    "PDM Mic",
    "Line-In (3.5 mm)"
};

/* Line-In auto-detect thresholds (after DC blocker, normalized to [-1, +1]) */
#define LINEIN_DETECT_THRESH    0.015f  /* ~ -36 dBFS */
#define LINEIN_ON_BLOCKS        16U     /* ~93 ms of signal to switch to Line-In */
#define LINEIN_OFF_BLOCKS       516U    /* ~3.0 s of silence to fall back to Mic */
#define AUDIO_FIFO_SLOTS        4U

static const float k_rt60_presets[]   = { 0.3f, 0.8f, 1.5f, 3.0f, 5.0f };
static const uint8_t k_wet_presets[]  = { 0U, 25U, 45U, 70U, 100U };
static const uint8_t k_damp_presets[] = { 0U, 25U, 45U, 65U, 80U };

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

/* Working buffers & Schroeder IIR reverb state in internal SRAM (zero SDRAM needed) */
static float g_in_buf[BLOCK_SIZE];
static float g_line_buf[BLOCK_SIZE];
static float g_out_l[BLOCK_SIZE];
static float g_out_r[BLOCK_SIZE];
static schroeder_reverb_t g_reverb;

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
static input_sel_t          g_input_sel = INPUT_AUTO;
static uint8_t              g_active_linein = 0;
static uint8_t              g_input_changed = 0;
static uint32_t             g_line_on_cnt = 0;
static uint32_t             g_line_off_cnt = 0;
static uint8_t              g_volume = 60;
static uint8_t              g_rt60_idx = 2U;    /* 1.5 s */
static uint8_t              g_wet_idx = 2U;     /* 45 % */
static uint8_t              g_damp_idx = 2U;    /* 45 % */
static uint32_t             g_last_cycles = 0;
static uint32_t             g_last_reverb_cycles = 0;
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

/* ---------- Soft knee limiter & audio processing block ---------- */

static inline float soft_limit(float x)
{
    const float knee = 0.85f;
    const float head = 0.15f;
    if (x > knee) {
        return knee + head * tanhf((x - knee) / head);
    }
    if (x < -knee) {
        return -knee - head * tanhf((-x - knee) / head);
    }
    return x;
}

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

    /* 2. Run real-time Stereo Schroeder / Damped IIR Reverb */
    uint32_t tr0 = dwt_cycles();
    reverb_process_block(&g_reverb, g_in_buf, g_out_l, g_out_r, BLOCK_SIZE);
    g_last_reverb_cycles = dwt_cycles() - tr0;

    /* 3. Soft knee protection & convert stereo float -> 16-bit PCM */
    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        int32_t sl = __SSAT((int32_t)(soft_limit(g_out_l[i]) * 32767.0f), 16);
        int32_t sr = __SSAT((int32_t)(soft_limit(g_out_r[i]) * 32767.0f), 16);
        out_stereo[2U * i]      = (uint16_t)(int16_t)sl;
        out_stereo[2U * i + 1U] = (uint16_t)(int16_t)sr;
    }

    g_last_cycles = dwt_cycles() - t0;
}

/* ---------- Console helpers ---------- */

static void print_status(void)
{
    uint32_t tot_pct_x100 = (uint32_t)(((uint64_t)g_last_cycles * 10000ULL) / BLOCK_CYCLE_BUDGET);
    uint32_t dsp_pct_x100 = (uint32_t)(((uint64_t)g_last_reverb_cycles * 10000ULL) / BLOCK_CYCLE_BUDGET);
    uint32_t rt60_x10 = (uint32_t)(g_reverb.rt60_sec * 10.0f + 0.5f);
    uint32_t wet_pct = (uint32_t)(g_reverb.wet * 100.0f + 0.5f);
    uint32_t damp_pct = (uint32_t)(g_reverb.damp * 100.0f + 0.5f);
    uint32_t peak_pct = (uint32_t)(g_last_peak * 100.0f);

    printf("[REV] m=%d (%s) | T60=%lu.%lus wet=%lu%% damp=%lu%% st=%s | in=%s v=%u | dsp=%lu cyc (%lu.%02lu%%) tot=%lu.%02lu%% | pk=%lu%% ovr=%lu\n",
           (int)g_reverb.mode,
           reverb_mode_name(g_reverb.mode),
           (unsigned long)(rt60_x10 / 10U),
           (unsigned long)(rt60_x10 % 10U),
           (unsigned long)wet_pct,
           (unsigned long)damp_pct,
           g_reverb.stereo_en ? "ON" : "MONO",
           g_active_linein ? "LINE" : "MIC",
           (unsigned)g_volume,
           (unsigned long)g_last_reverb_cycles,
           (unsigned long)(dsp_pct_x100 / 100U),
           (unsigned long)(dsp_pct_x100 % 100U),
           (unsigned long)(tot_pct_x100 / 100U),
           (unsigned long)(tot_pct_x100 % 100U),
           (unsigned long)peak_pct,
           (unsigned long)g_overruns);
}

static void select_mode(reverb_mode_t mode)
{
    reverb_set_mode(&g_reverb, mode);
    if (g_reverb.mode == REVERB_DRY) {
        BSP_LED_Off(LED_GREEN);
    } else {
        BSP_LED_On(LED_GREEN);
    }
    print_status();
}

static void print_help(void)
{
    printf("Controls (USART1 115200 8N1 or blue USER button):\n");
    printf("  USER btn / 0..4 : Select mode (0:Dry, 1:1-Comb, 2:4-Combs, 3:Schroeder, 4:Damped)\n");
    printf("  t / T           : Decrease / Increase T60 (0.3 / 0.8 / 1.5 / 3.0 / 5.0 s)\n");
    printf("  w / W           : Decrease / Increase Wet mix (0 / 25 / 45 / 70 / 100 %%)\n");
    printf("  d / D           : Decrease / Increase HF Damping in Mode 4 (0 / 25 / 45 / 65 / 80 %%)\n");
    printf("  s               : Toggle Stereo Spread ON/MONO\n");
    printf("  z               : Clear reverb delay lines (cut tail)\n");
    printf("  i               : Cycle input source (Auto / Mic / Line-In)\n");
    printf("  +/-             : Headphone volume +/- 5 (current: %u)\n", (unsigned)g_volume);
    printf("  p               : Print CPU load, T60, wet/damp & overruns\n");
    printf("  h / ?           : Show this help\n\n");
}

/* ---------- Public entry points ---------- */

void app_reverb_init(void)
{
    disco_uart_tx_init();
    dwt_init();
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);

    printf("\n\n=== STM32F769I-DISCO Chapter 4 Schroeder IIR Reverb (22.05 kHz Stereo) ===\n");
    printf("fs=22050 Hz, B=%u (5.80 ms/block), zero SDRAM used\n", (unsigned)BLOCK_SIZE);
    printf("PLEASE WEAR HEADPHONES (3.5 mm jack CN7)!\n");

    reverb_init(&g_reverb);
    reverb_set_rt60(&g_reverb, k_rt60_presets[g_rt60_idx]);
    reverb_set_wet(&g_reverb, (float)k_wet_presets[g_wet_idx] * 0.01f);
    reverb_set_damp(&g_reverb, (float)k_damp_presets[g_damp_idx] * 0.01f);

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

    BSP_LED_On(LED_GREEN); /* default Mode 3: Schroeder Classic */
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

void app_reverb_loop(void)
{
    static uint8_t  prev_btn = 0;
    static uint32_t last_btn_tick = 0;
    static uint32_t last_stat_tick = 0;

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

    /* Non-blocking blue USER button debounce cycles reverb modes 0..4 */
    uint8_t btn = (BSP_PB_GetState(BUTTON_WAKEUP) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 150U)) {
        last_btn_tick = now;
        select_mode((reverb_mode_t)((g_reverb.mode + 1U) % REVERB_MODE_COUNT));
    }
    prev_btn = btn;

    /* Periodic status print every 3 seconds (or immediately on auto input switch) */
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
        if (ch >= '0' && ch <= '4') {
            select_mode((reverb_mode_t)(ch - '0'));
        } else if (ch == 't') {
            if (g_rt60_idx > 0U) g_rt60_idx--;
            reverb_set_rt60(&g_reverb, k_rt60_presets[g_rt60_idx]);
            print_status();
        } else if (ch == 'T') {
            if (g_rt60_idx + 1U < (uint8_t)(sizeof(k_rt60_presets) / sizeof(k_rt60_presets[0]))) g_rt60_idx++;
            reverb_set_rt60(&g_reverb, k_rt60_presets[g_rt60_idx]);
            print_status();
        } else if (ch == 'w') {
            if (g_wet_idx > 0U) g_wet_idx--;
            reverb_set_wet(&g_reverb, (float)k_wet_presets[g_wet_idx] * 0.01f);
            print_status();
        } else if (ch == 'W') {
            if (g_wet_idx + 1U < (uint8_t)(sizeof(k_wet_presets) / sizeof(k_wet_presets[0]))) g_wet_idx++;
            reverb_set_wet(&g_reverb, (float)k_wet_presets[g_wet_idx] * 0.01f);
            print_status();
        } else if (ch == 'd') {
            if (g_damp_idx > 0U) g_damp_idx--;
            reverb_set_damp(&g_reverb, (float)k_damp_presets[g_damp_idx] * 0.01f);
            print_status();
        } else if (ch == 'D') {
            if (g_damp_idx + 1U < (uint8_t)(sizeof(k_damp_presets) / sizeof(k_damp_presets[0]))) g_damp_idx++;
            reverb_set_damp(&g_reverb, (float)k_damp_presets[g_damp_idx] * 0.01f);
            print_status();
        } else if (ch == 's' || ch == 'S') {
            reverb_set_stereo(&g_reverb, !g_reverb.stereo_en);
            print_status();
        } else if (ch == 'z' || ch == 'Z') {
            reverb_clear(&g_reverb);
            printf("[REV] delay lines cleared\n");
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
        } else if (ch == 'h' || ch == 'H' || ch == '?') {
            print_help();
        }
    }
}
