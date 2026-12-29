#include "app_conv.h"

#include "arm_math.h"
#include "disco_uart_tx.h"
#include "ir_hall.h"
#include "ir_tunnel.h"
#include "main.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "stm32f769i_discovery_sdram.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Audio stream settings: 22.05 kHz exact match to Chapter 2 of the book */
#define AUDIO_FS            BSP_AUDIO_FREQUENCY_22K
#define AUDIO_CHANNELS      2U
#define BLOCK_SIZE          IR_TUNNEL_BLOCK     /* 512 mono samples (23.22 ms) */
#define FFT_SIZE            IR_TUNNEL_FFT       /* 1024-pt real FFT */
#define MAX_PARTS           ((IR_TUNNEL_PARTS > IR_HALL_PARTS) ? IR_TUNNEL_PARTS : IR_HALL_PARTS)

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
    MODE_DRY = 0,
    MODE_TUNNEL_MIX,
    MODE_TUNNEL_WET,
    MODE_HALL_MIX,
    MODE_HALL_WET,
    MODE_COUNT
} reverb_mode_t;

static const char *k_mode_names[MODE_COUNT] = {
    "Dry Pass-through (original voice)",
    "Innocent Railway Tunnel 2.50s (35% dry + 100% wet)",
    "Innocent Railway Tunnel 2.50s (100% pure wet)",
    "York Central Hall 2.46s (35% dry + 100% wet)",
    "York Central Hall 2.46s (100% pure wet)"
};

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
#define LINEIN_ON_BLOCKS        4U      /* ~93 ms of signal to switch to Line-In */
#define LINEIN_OFF_BLOCKS       130U    /* ~3.0 s of silence to fall back to Mic */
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

/* UPOLA working buffers in internal SRAM (fast) */
static arm_rfft_fast_instance_f32 g_rfft;
static float g_dry_buf[BLOCK_SIZE];
static float g_line_buf[BLOCK_SIZE];
static float g_ola_tail[BLOCK_SIZE];
static float g_fft_tmp[FFT_SIZE];
static float g_fft_acc[FFT_SIZE];

/* Frequency-domain delay line (FDL): 108 x 1024 floats = 432 KB in 16 MB SDRAM */
static float (*g_fdl)[FFT_SIZE] = (float (*)[FFT_SIZE])SDRAM_DEVICE_ADDR;
static uint32_t g_fdl_head = 0;

/* 1-pole DC blocker states for PDM mic and Line-In (Chapter 4.1) */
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
static reverb_mode_t        g_mode = MODE_TUNNEL_MIX;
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

/* ---------- UPOLA Partitioned FFT Convolution ---------- */

static void upola_reset(void)
{
    memset(g_fdl, 0, (size_t)MAX_PARTS * FFT_SIZE * sizeof(float));
    memset(g_ola_tail, 0, sizeof(g_ola_tail));
    g_fdl_head = 0;
}

/* Complex MAC for CMSIS-DSP arm_rfft_fast_f32 packed spectra:
 *   buf[0] = DC (real), buf[1] = Nyquist (real),
 *   buf[2*k], buf[2*k+1] = Re(X[k]), Im(X[k]) for k = 1..N/2-1
 */
static inline void cmac_rfft_packed(float *restrict acc,
                                    const float *restrict x,
                                    const float *restrict h)
{
    acc[0] += x[0] * h[0];
    acc[1] += x[1] * h[1];
    for (uint32_t i = 2; i < FFT_SIZE; i += 2) {
        float xr = x[i];
        float xi = x[i + 1];
        float hr = h[i];
        float hi = h[i + 1];
        acc[i]     += xr * hr - xi * hi;
        acc[i + 1] += xr * hi + xi * hr;
    }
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
        memcpy(g_dry_buf, g_line_buf, BLOCK_SIZE * sizeof(float));
        g_last_peak = line_peak;
    } else {
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            int32_t l = (int16_t)in_stereo[2U * i];
            int32_t r = (int16_t)in_stereo[2U * i + 1U];
            /* Boost mic slightly (~4x) for comfortable headphone monitoring */
            float x = (float)(l + r) * (2.0f / 32768.0f);
            float y = x - g_dc_x1 + 0.995f * g_dc_y1;
            g_dc_x1 = x;
            g_dc_y1 = y;
            g_dry_buf[i] = y;
            float a = fabsf(y);
            if (a > mic_peak) mic_peak = a;
        }
        g_last_peak = mic_peak;
    }

    if (g_mode == MODE_DRY) {
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            int32_t s = __SSAT((int32_t)(g_dry_buf[i] * 32767.0f), 16);
            uint16_t u = (uint16_t)(int16_t)s;
            out_stereo[2U * i]      = u;
            out_stereo[2U * i + 1U] = u;
        }
        g_last_cycles = dwt_cycles() - t0;
        return;
    }

    /* 2. Zero-pad block to N=1024 and compute forward real FFT into FDL slot */
    memcpy(g_fft_tmp, g_dry_buf, BLOCK_SIZE * sizeof(float));
    memset(&g_fft_tmp[BLOCK_SIZE], 0, BLOCK_SIZE * sizeof(float));
    arm_rfft_fast_f32(&g_rfft, g_fft_tmp, g_fdl[g_fdl_head], 0);

    /* 3. Frequency-domain partitioned convolution across all segments */
    const int is_hall = (g_mode == MODE_HALL_MIX || g_mode == MODE_HALL_WET);
    const float (*ir_fd)[FFT_SIZE] = is_hall ? ir_hall_fd : ir_tunnel_fd;
    const uint32_t n_parts = is_hall ? IR_HALL_PARTS : IR_TUNNEL_PARTS;

    memset(g_fft_acc, 0, sizeof(g_fft_acc));
    uint32_t idx = g_fdl_head;
    for (uint32_t p = 0; p < n_parts; p++) {
        cmac_rfft_packed(g_fft_acc, g_fdl[idx], ir_fd[p]);
        idx = (idx == 0U) ? (MAX_PARTS - 1U) : (idx - 1U);
    }
    g_fdl_head = (g_fdl_head + 1U) % MAX_PARTS;

    /* 4. Inverse real FFT + Overlap-Add + dry/wet mix */
    arm_rfft_fast_f32(&g_rfft, g_fft_acc, g_fft_tmp, 1);

    const float dry_gain = (g_mode == MODE_TUNNEL_MIX || g_mode == MODE_HALL_MIX) ? 0.35f : 0.0f;
    const float wet_gain = 1.0f;

    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        float wet = g_fft_tmp[i] + g_ola_tail[i];
        g_ola_tail[i] = g_fft_tmp[BLOCK_SIZE + i];
        float out = dry_gain * g_dry_buf[i] + wet_gain * wet;
        int32_t s = __SSAT((int32_t)(out * 32767.0f), 16);
        uint16_t u = (uint16_t)(int16_t)s;
        out_stereo[2U * i]      = u;
        out_stereo[2U * i + 1U] = u;
    }

    g_last_cycles = dwt_cycles() - t0;
}

/* ---------- Console helpers ---------- */

static void print_status(void)
{
    /* Budget per 512-sample block at 22050 Hz @ 216 MHz = 5,015,510 cycles */
    const uint32_t budget = 5015510UL;
    uint32_t pct_x10 = (uint32_t)(((uint64_t)g_last_cycles * 1000ULL) / budget);
    uint32_t peak_pct = (uint32_t)(g_last_peak * 100.0f);
    /* Keep line compact (~52 B = ~4.5 ms @ 115200 bps) to stay well inside 23.2 ms block */
    printf("[CONV] m=%d in=%s v=%u cyc=%lu (%lu.%lu%%) pk=%lu%% ovr=%lu\n",
           (int)g_mode,
           g_active_linein ? "LINE" : "MIC",
           (unsigned)g_volume,
           (unsigned long)g_last_cycles,
           (unsigned long)(pct_x10 / 10U),
           (unsigned long)(pct_x10 % 10U),
           (unsigned long)peak_pct,
           (unsigned long)g_overruns);
}

static void set_mode(reverb_mode_t m)
{
    g_mode = m;
    upola_reset();
    if (g_mode == MODE_DRY) {
        BSP_LED_Off(LED_GREEN);
    } else {
        BSP_LED_On(LED_GREEN);
    }
    printf("[MODE] %d: %s\n", (int)g_mode, k_mode_names[g_mode]);
}

static void print_help(void)
{
    printf("Controls (USART1 115200 8N1 or blue USER button):\n");
    printf("  0   : Dry pass-through (original mic -> headphone)\n");
    printf("  1   : Innocent Railway Tunnel 2.50s (35%% dry + 100%% wet)\n");
    printf("  2   : Innocent Railway Tunnel 2.50s (100%% pure wet)\n");
    printf("  3   : York Central Hall 2.46s (35%% dry + 100%% wet)\n");
    printf("  4   : York Central Hall 2.46s (100%% pure wet)\n");
    printf("  i   : Cycle input source (Auto / Mic / Line-In)\n");
    printf("  +/- : Headphone volume +/- 5 (current: %u)\n", (unsigned)g_volume);
    printf("  p   : Print CPU load & mic peak\n");
    printf("  h   : Show this help\n\n");
}

/* ---------- Public entry points ---------- */

void app_conv_init(void)
{
    disco_uart_tx_init();
    dwt_init();
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);

    printf("\n\n=== STM32F769I-DISCO Chapter 2 Real-Time Convolution Reverb ===\n");
    printf("fs=22050 Hz, B=%u (23.2 ms), N=%u, Tunnel=%u parts (2.50s), Hall=%u parts (2.46s)\n",
           (unsigned)BLOCK_SIZE, (unsigned)FFT_SIZE, (unsigned)IR_TUNNEL_PARTS, (unsigned)IR_HALL_PARTS);
    printf("PLEASE WEAR HEADPHONES (3.5 mm jack) to avoid acoustic feedback!\n");

    if (BSP_SDRAM_Init() != SDRAM_OK) {
        printf("ERROR: BSP_SDRAM_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
    printf("SDRAM OK (FDL at 0x%08lX, %lu KB)\n",
           (unsigned long)SDRAM_DEVICE_ADDR,
           (unsigned long)((MAX_PARTS * FFT_SIZE * sizeof(float)) / 1024U));

    if (arm_rfft_fast_init_f32(&g_rfft, FFT_SIZE) != ARM_MATH_SUCCESS) {
        printf("ERROR: arm_rfft_fast_init_f32 failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }

    upola_reset();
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

    print_help();
    set_mode(MODE_TUNNEL_MIX);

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

void app_conv_loop(void)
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

    /* Non-blocking blue USER button debounce (avoids HAL_Delay audio overruns) */
    uint8_t btn = (BSP_PB_GetState(BUTTON_WAKEUP) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 150U)) {
        last_btn_tick = now;
        set_mode((reverb_mode_t)((g_mode + 1) % MODE_COUNT));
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
        if (ch >= '0' && ch < '0' + MODE_COUNT) {
            set_mode((reverb_mode_t)(ch - '0'));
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
