#include "app_fir.h"

#include "arm_math.h"
#include "disco_uart_tx.h"
#include "fir_coeffs.h"
#include "main.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Audio stream settings: 22.05 kHz exact match to Chapter 3 Brahms telephone-band experiment */
#define AUDIO_FS            BSP_AUDIO_FREQUENCY_22K
#define AUDIO_CHANNELS      2U
#define BLOCK_SIZE          256U                /* 11.61 ms per block @ 22.05 kHz */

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
    MODE_DRY = 0,
    MODE_LP_3K4,
    MODE_BP_300_3K4,
    MODE_COUNT
} fir_mode_t;

static const char *k_mode_names[MODE_COUNT] = {
    "Dry Pass-through (bypass)",
    "3.4 kHz Low-Pass (128 taps, 62.4 dB stop)",
    "300-3400 Hz Band-Pass (257 taps, 42.9 dB stop)"
};

typedef enum {
    ENGINE_CMSIS_F32 = 0,
    ENGINE_CMSIS_Q15,
    ENGINE_NAIVE_F32,
    ENGINE_COUNT
} fir_engine_t;

static const char *k_engine_names[ENGINE_COUNT] = {
    "CMSIS_F32",
    "CMSIS_Q15",
    "NAIVE_C"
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
#define LINEIN_ON_BLOCKS        8U      /* ~93 ms of signal to switch to Line-In */
#define LINEIN_OFF_BLOCKS       258U    /* ~3.0 s of silence to fall back to Mic */
#define AUDIO_FIFO_SLOTS        4U      /* Lock-free SPSC FIFOs decoupling RX DMA from SAI TX */

extern SAI_HandleTypeDef haudio_in_sai;
extern SAI_HandleTypeDef haudio_out_sai;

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
static q15_t g_q15_in[BLOCK_SIZE];
static q15_t g_q15_out[BLOCK_SIZE];

/* FIR filter instances & state buffers (length >= MAX_TAPS + BLOCK_SIZE) */
static arm_fir_instance_f32 g_fir_lp_f32;
static arm_fir_instance_f32 g_fir_bp_f32;
static float g_fir_lp_f32_state[FIR_LP_TAPS + BLOCK_SIZE - 1U];
static float g_fir_bp_f32_state[FIR_BP_TAPS + BLOCK_SIZE - 1U];

static arm_fir_instance_q15 g_fir_lp_q15;
static arm_fir_instance_q15 g_fir_bp_q15;
static q15_t g_fir_lp_q15_state[FIR_LP_TAPS + BLOCK_SIZE];
static q15_t g_fir_bp_q15_state[FIR_BP_Q15_TAPS + BLOCK_SIZE];

static float g_naive_lp_state[FIR_LP_TAPS + BLOCK_SIZE];
static float g_naive_bp_state[FIR_BP_TAPS + BLOCK_SIZE];

/* 1-pole DC blocker states for PDM mic and Line-In */
static float g_dc_x1 = 0.0f;
static float g_dc_y1 = 0.0f;
static float g_line_dc_x1 = 0.0f;
static float g_line_dc_y1 = 0.0f;

/* Runtime state */
static volatile buf_state_t g_tx_state = BUF_NONE;
static volatile uint32_t    g_mic_wr = 0;
static volatile uint32_t    g_mic_rd = 0;
static volatile uint32_t    g_mic_overflows = 0;
static volatile uint32_t    g_mic_underflows = 0;
static volatile uint32_t    g_line_wr = 0;
static volatile uint32_t    g_line_rd = 0;
static volatile uint32_t    g_line_overflows = 0;
static volatile uint32_t    g_line_underflows = 0;
static volatile uint32_t    g_overruns = 0;
static volatile uint32_t    g_bench_sink = 0;
static uint8_t              g_audio_out_started = 0;
static fir_mode_t           g_mode = MODE_DRY;
static fir_engine_t         g_engine = ENGINE_CMSIS_F32;
static input_sel_t          g_input_sel = INPUT_AUTO;
static uint8_t              g_active_linein = 0;
static uint8_t              g_input_changed = 0;
static uint32_t             g_line_on_cnt = 0;
static uint32_t             g_line_off_cnt = 0;
static uint8_t              g_volume = 60;
static uint32_t             g_fir_cycles = 0;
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

/* ---------- WM8994 Linear Line-In Register Cleanup ---------- */

static void codec_configure_linein(void)
{
    const uint8_t addr = (uint8_t)AUDIO_I2C_ADDRESS;

    /* Unmute IN1L/IN1R PGAs at 0 dB + IN1_VU latch */
    AUDIO_IO_Write(addr, 0x0018U, 0x010BU);
    AUDIO_IO_Write(addr, 0x001AU, 0x010BU);

    /* IN1L/IN1R -> MIXIN unmuted, 0 dB gain (clears BSP +30 dB bit 4),
     * and mute internal MIXOUT -> MIXIN feedback (bits [2:0] = 000) */
    AUDIO_IO_Write(addr, 0x0029U, 0x0020U);
    AUDIO_IO_Write(addr, 0x002AU, 0x0020U);

    /* Keep 4 Hz ADC HPF, disable AIF1 DRC1 compressor */
    AUDIO_IO_Write(addr, 0x0410U, 0x1800U);
    AUDIO_IO_Write(addr, 0x0440U, 0x0000U);

    /* Set AIF1 ADC1 digital volume to exact 0.0 dB (0xC0) + AIF1ADC1_VU */
    AUDIO_IO_Write(addr, 0x0400U, 0x01C0U);
    AUDIO_IO_Write(addr, 0x0401U, 0x01C0U);

    /* Enable 128x high-performance oversampling on both ADC (bit 1) and DAC (bit 0) */
    AUDIO_IO_Write(addr, 0x0620U, 0x0003U);
}

static void set_headphone_volume(uint8_t vol)
{
    BSP_AUDIO_OUT_SetVolume(vol);
    /* wm8994_SetVolume() also overwrites ADC1 digital volume; restore 0.0 dB */
    AUDIO_IO_Write((uint8_t)AUDIO_I2C_ADDRESS, 0x0400U, 0x01C0U);
    AUDIO_IO_Write((uint8_t)AUDIO_I2C_ADDRESS, 0x0401U, 0x01C0U);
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

/* ---------- SAI1_Block_A I2S-64 Reconfig & Block_B Slave Sync RX ---------- */

static void sai_out_reconfig_i2s64(void)
{
    /* Override BSP SAIx_Out_Init() defaults (FrameLength=128, RISINGEDGE TX):
     * 1. FALLINGEDGE TX (CKSTR=1) drives SD/FS on BCLK falling edge so WM8994
     *    latches cleanly on BCLK rising edge (satisfies t_DS=32ns, t_DH=10ns).
     * 2. FrameLength=64 / ActiveFrameLength=32 matches synchronous SAI1_Block_B
     *    RX bit-for-bit (standard 64fs I2S, slots 0 & 2 = Left & Right). */
    __HAL_SAI_DISABLE(&haudio_out_sai);
    haudio_out_sai.Init.ClockStrobing          = SAI_CLOCKSTROBING_FALLINGEDGE;
    haudio_out_sai.FrameInit.FrameLength       = 64;
    haudio_out_sai.FrameInit.ActiveFrameLength = 32;
    haudio_out_sai.SlotInit.SlotSize           = SAI_SLOTSIZE_DATASIZE;
    haudio_out_sai.SlotInit.SlotNumber         = 4;
    haudio_out_sai.SlotInit.SlotActive         = CODEC_AUDIOFRAME_SLOT_02;
    if (HAL_SAI_Init(&haudio_out_sai) != HAL_OK) {
        Error_Handler();
    }
    __HAL_SAI_ENABLE(&haudio_out_sai);
}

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

/* ---------- FIR filtering helpers ---------- */

static void fir_states_reset(void)
{
    memset(g_fir_lp_f32_state, 0, sizeof(g_fir_lp_f32_state));
    memset(g_fir_bp_f32_state, 0, sizeof(g_fir_bp_f32_state));
    memset(g_fir_lp_q15_state, 0, sizeof(g_fir_lp_q15_state));
    memset(g_fir_bp_q15_state, 0, sizeof(g_fir_bp_q15_state));
    memset(g_naive_lp_state, 0, sizeof(g_naive_lp_state));
    memset(g_naive_bp_state, 0, sizeof(g_naive_bp_state));
}

static void fir_naive_f32(const float *coeffs_rev,
                          uint32_t num_taps,
                          float *state,
                          const float *in,
                          float *out)
{
    memcpy(&state[num_taps - 1U], in, BLOCK_SIZE * sizeof(float));
    for (uint32_t n = 0; n < BLOCK_SIZE; n++) {
        float acc = 0.0f;
        const float *x = &state[n];
        for (uint32_t k = 0; k < num_taps; k++) {
            acc += coeffs_rev[k] * x[k];
        }
        out[n] = acc;
    }
    memmove(state, &state[BLOCK_SIZE], (num_taps - 1U) * sizeof(float));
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
            float x = (float)(l + r) * (1.0f / 32768.0f);
            float y = x - g_dc_x1 + 0.995f * g_dc_y1;
            g_dc_x1 = x;
            g_dc_y1 = y;
            g_in_buf[i] = y;
            float a = fabsf(y);
            if (a > mic_peak) mic_peak = a;
        }
        g_last_peak = mic_peak;
    }

    /* 2. Apply selected FIR mode & engine */
    if (g_mode == MODE_DRY) {
        g_fir_cycles = 0;
        memcpy(g_out_buf, g_in_buf, BLOCK_SIZE * sizeof(float));
    } else if (g_engine == ENGINE_CMSIS_F32) {
        const arm_fir_instance_f32 *inst =
            (g_mode == MODE_LP_3K4) ? &g_fir_lp_f32 : &g_fir_bp_f32;
        uint32_t f0 = dwt_cycles();
        arm_fir_f32(inst, g_in_buf, g_out_buf, BLOCK_SIZE);
        g_fir_cycles = dwt_cycles() - f0;
    } else if (g_engine == ENGINE_CMSIS_Q15) {
        const arm_fir_instance_q15 *inst =
            (g_mode == MODE_LP_3K4) ? &g_fir_lp_q15 : &g_fir_bp_q15;
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            g_q15_in[i] = (q15_t)__SSAT((int32_t)(g_in_buf[i] * 32768.0f), 16);
        }
        uint32_t f0 = dwt_cycles();
        arm_fir_q15(inst, g_q15_in, g_q15_out, BLOCK_SIZE);
        g_fir_cycles = dwt_cycles() - f0;
        for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
            g_out_buf[i] = (float)g_q15_out[i] * (1.0f / 32768.0f);
        }
    } else {
        uint32_t f0 = dwt_cycles();
        if (g_mode == MODE_LP_3K4) {
            fir_naive_f32(fir_lp_f32, FIR_LP_TAPS, g_naive_lp_state, g_in_buf, g_out_buf);
        } else {
            fir_naive_f32(fir_bp_f32, FIR_BP_TAPS, g_naive_bp_state, g_in_buf, g_out_buf);
        }
        g_fir_cycles = dwt_cycles() - f0;
    }

    /* 3. Write stereo headphone DMA buffer */
    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        int32_t s = __SSAT((int32_t)(g_out_buf[i] * 32767.0f), 16);
        uint16_t u = (uint16_t)(int16_t)s;
        out_stereo[2U * i]      = u;
        out_stereo[2U * i + 1U] = u;
    }

    g_last_cycles = dwt_cycles() - t0;
}

/* ---------- Benchmark & Console helpers ---------- */

static void print_bench_row(const char *label, uint32_t taps, uint32_t cyc)
{
    const uint64_t budget = 2507755ULL;
    const uint64_t macs = (uint64_t)BLOCK_SIZE * taps;
    uint32_t cyc_samp_x10 = (uint32_t)(((uint64_t)cyc * 10ULL + (BLOCK_SIZE / 2U)) / BLOCK_SIZE);
    uint32_t cyc_tap_x100 = (uint32_t)(((uint64_t)cyc * 100ULL + (macs / 2ULL)) / macs);
    uint32_t pct_x100 = (uint32_t)(((uint64_t)cyc * 10000ULL + (budget / 2ULL)) / budget);

    printf("  %s : %6lu cyc | %4lu.%lu cyc/samp | %lu.%02lu cyc/tap | %2lu.%02lu%%\n",
           label,
           (unsigned long)cyc,
           (unsigned long)(cyc_samp_x10 / 10U),
           (unsigned long)(cyc_samp_x10 % 10U),
           (unsigned long)(cyc_tap_x100 / 100U),
           (unsigned long)(cyc_tap_x100 % 100U),
           (unsigned long)(pct_x100 / 100U),
           (unsigned long)(pct_x100 % 100U));
}

static void run_benchmark_with(const char *where,
                               const float *lp_f32, const float *bp_f32,
                               const q15_t *lp_q15, const q15_t *bp_q15)
{
    static float in_f32[BLOCK_SIZE];
    static float out_f32[BLOCK_SIZE];
    static q15_t in_q15[BLOCK_SIZE];
    static q15_t out_q15[BLOCK_SIZE];
    static float st_f32[FIR_MAX_TAPS + BLOCK_SIZE];
    static q15_t st_q15[FIR_MAX_TAPS + BLOCK_SIZE];
    static float st_naive[FIR_MAX_TAPS + BLOCK_SIZE];

    for (uint32_t i = 0; i < BLOCK_SIZE; i++) {
        float v = 0.5f * sinf(2.0f * 3.14159265f * 1000.0f * (float)i / 22050.0f);
        in_f32[i] = v;
        in_q15[i] = (q15_t)__SSAT((int32_t)(v * 32768.0f), 16);
    }

    printf("\n=== Chapter 3 FIR Kernel Benchmark (B=%u @ 216 MHz, fs=22050 Hz) ===\n"
           "  app_fir.c -O2, CMSIS-DSP " CMSISDSP_OPT_STR ", coefficients in %s\n",
           (unsigned)BLOCK_SIZE, where);

    arm_fir_instance_f32 fir_f32;
    arm_fir_instance_q15 fir_q15;
    uint32_t t0, cyc;

    /* LPF 128 taps */
    memset(st_f32, 0, sizeof(st_f32));
    arm_fir_init_f32(&fir_f32, FIR_LP_TAPS, lp_f32, st_f32, BLOCK_SIZE);
    arm_fir_f32(&fir_f32, in_f32, out_f32, BLOCK_SIZE);
    __disable_irq();
    t0 = dwt_cycles();
    arm_fir_f32(&fir_f32, in_f32, out_f32, BLOCK_SIZE);
    cyc = dwt_cycles() - t0;
    __enable_irq();
    g_bench_sink ^= (uint32_t)(int32_t)(out_f32[0] * 32768.0f);
    print_bench_row("LPF 128t  CMSIS_F32 (arm_fir_f32)", FIR_LP_TAPS, cyc);

    memset(st_q15, 0, sizeof(st_q15));
    arm_fir_init_q15(&fir_q15, FIR_LP_TAPS, lp_q15, st_q15, BLOCK_SIZE);
    arm_fir_q15(&fir_q15, in_q15, out_q15, BLOCK_SIZE);
    __disable_irq();
    t0 = dwt_cycles();
    arm_fir_q15(&fir_q15, in_q15, out_q15, BLOCK_SIZE);
    cyc = dwt_cycles() - t0;
    __enable_irq();
    g_bench_sink ^= (uint32_t)out_q15[0];
    print_bench_row("LPF 128t  CMSIS_Q15 (arm_fir_q15)", FIR_LP_TAPS, cyc);

    memset(st_naive, 0, sizeof(st_naive));
    fir_naive_f32(lp_f32, FIR_LP_TAPS, st_naive, in_f32, out_f32);
    __disable_irq();
    t0 = dwt_cycles();
    fir_naive_f32(lp_f32, FIR_LP_TAPS, st_naive, in_f32, out_f32);
    cyc = dwt_cycles() - t0;
    __enable_irq();
    g_bench_sink ^= (uint32_t)(int32_t)(out_f32[0] * 32768.0f);
    print_bench_row("LPF 128t  NAIVE_C   (2-loop f32) ", FIR_LP_TAPS, cyc);

    /* BPF 257 taps (Q15 padded to 258; divide cyc/tap by 257 for fair comparison) */
    memset(st_f32, 0, sizeof(st_f32));
    arm_fir_init_f32(&fir_f32, FIR_BP_TAPS, bp_f32, st_f32, BLOCK_SIZE);
    arm_fir_f32(&fir_f32, in_f32, out_f32, BLOCK_SIZE);
    __disable_irq();
    t0 = dwt_cycles();
    arm_fir_f32(&fir_f32, in_f32, out_f32, BLOCK_SIZE);
    cyc = dwt_cycles() - t0;
    __enable_irq();
    g_bench_sink ^= (uint32_t)(int32_t)(out_f32[0] * 32768.0f);
    print_bench_row("BPF 257t  CMSIS_F32 (arm_fir_f32)", FIR_BP_TAPS, cyc);

    memset(st_q15, 0, sizeof(st_q15));
    arm_fir_init_q15(&fir_q15, FIR_BP_Q15_TAPS, bp_q15, st_q15, BLOCK_SIZE);
    arm_fir_q15(&fir_q15, in_q15, out_q15, BLOCK_SIZE);
    __disable_irq();
    t0 = dwt_cycles();
    arm_fir_q15(&fir_q15, in_q15, out_q15, BLOCK_SIZE);
    cyc = dwt_cycles() - t0;
    __enable_irq();
    g_bench_sink ^= (uint32_t)out_q15[0];
    print_bench_row("BPF 257t  CMSIS_Q15 (arm_fir_q15)", FIR_BP_TAPS, cyc);

    memset(st_naive, 0, sizeof(st_naive));
    fir_naive_f32(bp_f32, FIR_BP_TAPS, st_naive, in_f32, out_f32);
    __disable_irq();
    t0 = dwt_cycles();
    fir_naive_f32(bp_f32, FIR_BP_TAPS, st_naive, in_f32, out_f32);
    cyc = dwt_cycles() - t0;
    __enable_irq();
    g_bench_sink ^= (uint32_t)(int32_t)(out_f32[0] * 32768.0f);
    print_bench_row("BPF 257t  NAIVE_C   (2-loop f32) ", FIR_BP_TAPS, cyc);

    printf("===========================================================================\n\n");
}

static void run_benchmark(void)
{
    /* D-Cache is off, so every coefficient read from Flash stalls. Repeat with DTCM copies. */
    static float lp_f32[FIR_LP_TAPS], bp_f32[FIR_BP_TAPS];
    static q15_t lp_q15[FIR_LP_TAPS], bp_q15[FIR_BP_Q15_TAPS];
    memcpy(lp_f32, fir_lp_f32, sizeof(lp_f32));
    memcpy(bp_f32, fir_bp_f32, sizeof(bp_f32));
    memcpy(lp_q15, fir_lp_q15, sizeof(lp_q15));
    memcpy(bp_q15, fir_bp_q15, sizeof(bp_q15));

    run_benchmark_with("Flash", fir_lp_f32, fir_bp_f32, fir_lp_q15, fir_bp_q15);
    run_benchmark_with("DTCM", lp_f32, bp_f32, lp_q15, bp_q15);
}

static void print_status(void)
{
    /* Budget per 256-sample block at 22050 Hz @ 216 MHz = 2,507,755 cycles (11.61 ms) */
    const uint32_t budget = 2507755UL;
    uint32_t pct_x100 = (uint32_t)(((uint64_t)g_last_cycles * 10000ULL) / budget);
    uint32_t peak_pct = (uint32_t)(g_last_peak * 100.0f);
    printf("[FIR] m=%d eng=%s in=%s v=%u fir=%lu tot=%lu (%lu.%02lu%%) pk=%lu%% ovr=%lu lu=%lu\n",
           (int)g_mode,
           k_engine_names[g_engine],
           g_active_linein ? "LINE" : "MIC",
           (unsigned)g_volume,
           (unsigned long)g_fir_cycles,
           (unsigned long)g_last_cycles,
           (unsigned long)(pct_x100 / 100U),
           (unsigned long)(pct_x100 % 100U),
           (unsigned long)peak_pct,
           (unsigned long)g_overruns,
           (unsigned long)(g_line_underflows + g_line_overflows));
}

static void set_mode(fir_mode_t m)
{
    g_mode = m;
    fir_states_reset();
    if (g_mode == MODE_DRY) {
        BSP_LED_Off(LED_GREEN);
    } else {
        BSP_LED_On(LED_GREEN);
    }
    printf("[MODE] %d: %s\n", (int)g_mode, k_mode_names[g_mode]);
}

static void set_engine(fir_engine_t e)
{
    g_engine = e;
    fir_states_reset();
    printf("[ENG] %s\n", k_engine_names[g_engine]);
}

static void print_help(void)
{
    printf("Controls (USART1 115200 8N1 or blue USER button):\n");
    printf("  0   : Dry pass-through (bypass)\n");
    printf("  1   : 3.4 kHz Low-Pass (128 taps, Equiripple)\n");
    printf("  2   : 300-3400 Hz Band-Pass (257 taps, Equiripple)\n");
    printf("  e   : Cycle FIR engine (CMSIS_F32 / CMSIS_Q15 / NAIVE_C)\n");
    printf("  i   : Cycle input source (Auto / Mic / Line-In)\n");
    printf("  +/- : Headphone volume +/- 5 (current: %u)\n", (unsigned)g_volume);
    printf("  r   : Re-run DWT FIR kernel benchmark\n");
    printf("  p   : Print FIR & total CPU load\n");
    printf("  h   : Show this help\n\n");
}

/* ---------- Public entry points ---------- */

void app_fir_init(void)
{
    disco_uart_tx_init();
    dwt_init();
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);

    printf("\n\n=== STM32F769I-DISCO Chapter 3 Real-Time Telephone FIR Filter ===\n");
    printf("fs=22050 Hz, B=%u (11.61 ms), LPF=%u taps, BPF=%u taps\n",
           (unsigned)BLOCK_SIZE, (unsigned)FIR_LP_TAPS, (unsigned)FIR_BP_TAPS);
    printf("PLEASE WEAR HEADPHONES (3.5 mm jack) to avoid acoustic feedback!\n");

    run_benchmark();

    fir_states_reset();
    arm_fir_init_f32(&g_fir_lp_f32, FIR_LP_TAPS, fir_lp_f32, g_fir_lp_f32_state, BLOCK_SIZE);
    arm_fir_init_f32(&g_fir_bp_f32, FIR_BP_TAPS, fir_bp_f32, g_fir_bp_f32_state, BLOCK_SIZE);

    if (arm_fir_init_q15(&g_fir_lp_q15, FIR_LP_TAPS, fir_lp_q15, g_fir_lp_q15_state, BLOCK_SIZE) != ARM_MATH_SUCCESS ||
        arm_fir_init_q15(&g_fir_bp_q15, FIR_BP_Q15_TAPS, fir_bp_q15, g_fir_bp_q15_state, BLOCK_SIZE) != ARM_MATH_SUCCESS) {
        printf("ERROR: arm_fir_init_q15 failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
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
    sai_out_reconfig_i2s64();
    codec_configure_linein();

    /* Configure SAI1_Block_B Slave RX synchronous to SAI1_Block_A (started below) */
    linein_sai_init();

    print_help();
    set_mode(MODE_DRY);

    g_overruns = 0;
    g_mic_wr = 0;
    g_mic_rd = 0;
    g_mic_overflows = 0;
    g_mic_underflows = 0;
    g_line_wr = 0;
    g_line_rd = 0;
    g_line_overflows = 0;
    g_line_underflows = 0;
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

    /* Prime 1 PDM mic block before starting SAI TX so the FIFO stays centered */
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

void app_fir_loop(void)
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
        uint8_t mic_popped = 0;
        if ((uint32_t)(g_mic_wr - g_mic_rd) > 0U) {
            __DMB();
            mic_stereo = g_mic_fifo[g_mic_rd & (AUDIO_FIFO_SLOTS - 1U)];
            mic_popped = 1;
        } else {
            g_mic_underflows++;
        }

        if ((uint32_t)(g_line_wr - g_line_rd) > 2U) {
            g_line_rd = g_line_wr - 1U;
        }
        const uint16_t *line_stereo = g_zero_stereo;
        uint8_t line_popped = 0;
        if ((uint32_t)(g_line_wr - g_line_rd) > 0U) {
            __DMB();
            line_stereo = g_line_fifo[g_line_rd & (AUDIO_FIFO_SLOTS - 1U)];
            line_popped = 1;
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

    /* Non-blocking blue USER button debounce */
    uint8_t btn = (BSP_PB_GetState(BUTTON_WAKEUP) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 150U)) {
        last_btn_tick = now;
        set_mode((fir_mode_t)((g_mode + 1) % MODE_COUNT));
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
            set_mode((fir_mode_t)(ch - '0'));
        } else if (ch == 'e' || ch == 'E') {
            set_engine((fir_engine_t)((g_engine + 1) % ENGINE_COUNT));
        } else if (ch == 'i' || ch == 'I') {
            g_input_sel = (input_sel_t)((g_input_sel + 1) % INPUT_SEL_COUNT);
            g_line_on_cnt = 0;
            g_line_off_cnt = 0;
            printf("[INPUT] mode=%s\n", k_input_sel_names[g_input_sel]);
        } else if (ch == '+' || ch == '=') {
            if (g_volume <= 90) g_volume += 5;
            if (g_audio_out_started) set_headphone_volume(g_volume);
            print_status();
        } else if (ch == '-' || ch == '_') {
            if (g_volume >= 5) g_volume -= 5;
            if (g_audio_out_started) set_headphone_volume(g_volume);
            print_status();
        } else if (ch == 'r' || ch == 'R') {
            run_benchmark();
        } else if (ch == 'p' || ch == 'P') {
            print_status();
        } else if (ch == 'h' || ch == 'H') {
            print_help();
        }
    }
}
