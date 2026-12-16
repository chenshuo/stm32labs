#include "app_spec.h"

#include "arm_math.h"
#include "main.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "stm32f769i_discovery_sdram.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* 22.05 kHz / 24 kHz audio pass-through starter for Chapter 7 STFT waterfall & spectral subtraction */
#define AUDIO_FS                BSP_AUDIO_FREQUENCY_22K
#define AUDIO_CHANNELS          2U
#define BLOCK_SIZE              256U            /* 11.61 ms hop (50% overlap for N=512 STFT) */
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

#define LINEIN_DETECT_THRESH    0.015f
#define LINEIN_ON_BLOCKS        8U
#define LINEIN_OFF_BLOCKS       260U

extern SAI_HandleTypeDef haudio_in_sai;

static int32_t  g_scratch[SCRATCH_BUFF_SIZE];
static uint16_t g_rec_buf[FULL_STEREO_LEN];
static uint16_t g_linein_buf[FULL_STEREO_LEN];
static uint16_t g_play_buf[FULL_STEREO_LEN];
static DMA_HandleTypeDef g_hdma_sai_rx;

static float g_in_buf[BLOCK_SIZE];
static float g_line_buf[BLOCK_SIZE];
static float g_dc_x1 = 0.0f, g_dc_y1 = 0.0f;
static float g_line_dc_x1 = 0.0f, g_line_dc_y1 = 0.0f;

static volatile buf_state_t g_rec_state = BUF_NONE;
static volatile uint32_t    g_overruns = 0;
static uint8_t              g_audio_out_started = 0;
static uint8_t              g_monitor_on = 1;
static input_sel_t          g_input_sel = INPUT_AUTO;
static uint8_t              g_active_linein = 0;
static uint32_t             g_line_on_cnt = 0;
static uint32_t             g_line_off_cnt = 0;
static uint8_t              g_volume = 60;

int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    if (c == '\n') {
        uint8_t cr = '\r';
        HAL_UART_Transmit(&huart1, &cr, 1, 10);
    }
    HAL_UART_Transmit(&huart1, &c, 1, 10);
    return ch;
}

void BSP_AUDIO_IN_HalfTransfer_CallBack(void)
{
    if (g_rec_state != BUF_NONE) g_overruns++;
    g_rec_state = BUF_HALF;
}

void BSP_AUDIO_IN_TransferComplete_CallBack(void)
{
    if (g_rec_state != BUF_NONE) g_overruns++;
    g_rec_state = BUF_FULL;
}

void BSP_AUDIO_IN_Error_CallBack(void)  { BSP_LED_On(LED_RED); }
void BSP_AUDIO_OUT_Error_CallBack(void) { BSP_LED_On(LED_RED); }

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
    __HAL_SAI_ENABLE(&haudio_in_sai);
}

static void process_audio_block(const uint16_t *mic_stereo, uint16_t *out_stereo)
{
    float line_peak = 0.0f;
    const uint16_t *line_stereo =
        (__HAL_DMA_GET_COUNTER(&g_hdma_sai_rx) > HALF_STEREO_LEN)
            ? &g_linein_buf[HALF_STEREO_LEN]
            : &g_linein_buf[0];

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
            float y = x - g_dc_x1 + 0.995f * g_dc_y1;
            g_dc_x1 = x; g_dc_y1 = y;
            g_in_buf[i] = y;
        }
    }

    /* TODO (7A): Compute Hann-windowed 50%-overlap STFT (256/512/1024/2048) and
     *            scroll 256-color viridis/magma waterfall column via DMA2D.
     * TODO (7B): Optional STFT spectral subtraction + ISTFT overlap-add denoiser.
     */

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

void app_spec_init(void)
{
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);

    printf("\n\n=== STM32F769I-DISCO Chapter 7: Spectrogram Waterfall Starter ===\n");
    printf("fs=22050 Hz, B=%u (11.61 ms), pass-through ready for STFT + DMA2D waterfall\n",
           (unsigned)BLOCK_SIZE);

    if (BSP_SDRAM_Init() != SDRAM_OK) Error_Handler();

    memset(g_rec_buf, 0, sizeof(g_rec_buf));
    memset(g_linein_buf, 0, sizeof(g_linein_buf));
    memset(g_play_buf, 0, sizeof(g_play_buf));

    if (BSP_AUDIO_OUT_Init(OUTPUT_DEVICE_HEADPHONE | INPUT_DEVICE_INPUT_LINE_1,
                           g_volume, AUDIO_FS) != AUDIO_OK) Error_Handler();
    BSP_AUDIO_OUT_SetAudioFrameSlot(CODEC_AUDIOFRAME_SLOT_02);

    linein_sai_init();
    if (HAL_SAI_Receive_DMA(&haudio_in_sai, (uint8_t *)g_linein_buf, FULL_STEREO_LEN) != HAL_OK) {
        Error_Handler();
    }

    if (BSP_AUDIO_IN_Init(AUDIO_FS, DEFAULT_AUDIO_IN_BIT_RESOLUTION, AUDIO_CHANNELS) != AUDIO_OK) {
        Error_Handler();
    }
    BSP_AUDIO_IN_AllocScratch(g_scratch, SCRATCH_BUFF_SIZE);

    BSP_LED_On(LED_GREEN);
    g_overruns = 0;
    g_rec_state = BUF_NONE;
    if (BSP_AUDIO_IN_Record(g_rec_buf, FULL_STEREO_LEN) != AUDIO_OK) Error_Handler();
}

void app_spec_loop(void)
{
    buf_state_t state = g_rec_state;
    if (state != BUF_NONE) {
        g_rec_state = BUF_NONE;
        if (state == BUF_HALF) {
            process_audio_block(&g_rec_buf[0], &g_play_buf[0]);
            if (!g_audio_out_started) {
                BSP_AUDIO_OUT_Play(g_play_buf, FULL_STEREO_LEN * sizeof(uint16_t));
                g_audio_out_started = 1;
            }
        } else {
            process_audio_block(&g_rec_buf[HALF_STEREO_LEN], &g_play_buf[HALF_STEREO_LEN]);
        }
    }
}
