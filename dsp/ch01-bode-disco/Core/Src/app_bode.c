#include "app_bode.h"

#include "bode_engine.h"
#include "bode_ui.h"
#include "disco_uart_tx.h"
#include "main.h"
#include "stm32f769i_discovery.h"
#include "stm32f769i_discovery_audio.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Full-duplex audio stream: 48 kHz stereo (L = Reference, R = DUT Output) */
#define AUDIO_FS            BSP_AUDIO_FREQUENCY_48K
#define AUDIO_CHANNELS      2U
#define BLOCK_SIZE          256U                /* 5.33 ms @ 48 kHz */
#define BODE_OUT_VOLUME     85U

#define HALF_STEREO_LEN     (BLOCK_SIZE * AUDIO_CHANNELS)
#define FULL_STEREO_LEN     (HALF_STEREO_LEN * 2U)
#define AUDIO_FIFO_SLOTS    4U

typedef enum {
    BUF_NONE = 0,
    BUF_HALF = 1,
    BUF_FULL = 2
} buf_state_t;

extern SAI_HandleTypeDef haudio_in_sai;

/* Circular double buffers & lock-free SPSC RX FIFO in internal SRAM */
static uint16_t          g_linein_buf[FULL_STEREO_LEN];
static uint16_t          g_line_fifo[AUDIO_FIFO_SLOTS][HALF_STEREO_LEN];
static uint16_t          g_zero_stereo[HALF_STEREO_LEN];
static uint16_t          g_play_buf[FULL_STEREO_LEN];
static DMA_HandleTypeDef g_hdma_sai_rx;

static bode_engine_t     g_bode;

static volatile buf_state_t g_tx_state = BUF_NONE;
static volatile uint32_t    g_line_wr = 0U;
static volatile uint32_t    g_line_rd = 0U;
static volatile uint32_t    g_line_overflows = 0U;
static volatile uint32_t    g_line_underflows = 0U;
static volatile uint32_t    g_overruns = 0U;
static uint32_t             g_last_block_cycles = 0U;

static void fmt_signed_tenth(char *buf, size_t sz, float val)
{
    int32_t t = (int32_t)lroundf(val * 10.0f);
    char sign = (t < 0) ? '-' : '+';
    if (t < 0) {
        t = -t;
    }
    snprintf(buf, sz, "%c%ld.%ld", sign, (long)(t / 10), (long)(t % 10));
}

static void fmt_freq_tenth(char *buf, size_t sz, float val)
{
    uint32_t t = (uint32_t)lroundf(val * 10.0f);
    snprintf(buf, sz, "%lu.%lu", (unsigned long)(t / 10U), (unsigned long)(t % 10U));
}

/* ---------- DWT CPU cycle counter ---------- */

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t dwt_cycles(void)
{
    return DWT->CYCCNT;
}

/* ---------- WM8994 Linear Line-In Register Configuration ---------- */

/* Override ST BSP's default +30 dB mixer boost, accidental internal output->input
 * feedback (0x0035 lower bits), and AIF1 DRC1 compression so the analog measurement
 * path stays flat, linear (~25 kOhm input impedance), and phase-coherent. */
static void bode_codec_configure_linear(void)
{
    const uint8_t addr = (uint8_t)AUDIO_I2C_ADDRESS;

    /* Unmute IN1L and IN1R PGAs at 0 dB (IN1L/R_VOL = 0x0B) + IN1_VU latch */
    AUDIO_IO_Write(addr, 0x0018U, 0x010BU);
    AUDIO_IO_Write(addr, 0x001AU, 0x010BU);

    /* IN1L->MIXINL and IN1R->MIXINR unmuted, 0 dB gain (clear +30 dB bit 4),
     * and mute MIXOUTL/R_MIXINL/R feedback (bits [2:0] = 000) */
    AUDIO_IO_Write(addr, 0x0029U, 0x0020U);
    AUDIO_IO_Write(addr, 0x002AU, 0x0020U);

    /* Disable AIF1 ADC1 high-pass filter and DRC1 compressor */
    AUDIO_IO_Write(addr, 0x0410U, 0x0000U);
    AUDIO_IO_Write(addr, 0x0440U, 0x0000U);

    /* Set AIF1 ADC1 digital volume to exact 0.0 dB (0xC0) + AIF1ADC1_VU */
    AUDIO_IO_Write(addr, 0x0400U, 0x01C0U);
    AUDIO_IO_Write(addr, 0x0401U, 0x01C0U);

    /* Explicit 128x high-performance oversampling on both ADC and DAC */
    AUDIO_IO_Write(addr, 0x0620U, 0x0003U);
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

/* ---------- SAI1_Block_B Line-In Slave RX (sync to SAI1_Block_A TX) ---------- */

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

/* ---------- BSP TX DMA Callbacks ---------- */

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

void BSP_AUDIO_OUT_Error_CallBack(void)
{
    g_overruns++;
    BSP_LED_On(LED_RED);
}

/* ---------- UART Help, Status & CSV Dump ---------- */

static void print_help(void)
{
    printf("\n=== STM32F769I-DISCO Chapter 1 Bode Plotter (20 Hz - 20 kHz) ===\n");
    printf("Wiring: CN7 (OUT) -> Reference L (CN6 Tip) + DUT Input\n");
    printf("        DUT Output -> DUT R (CN6 Ring), Shared GND (CN6 Sleeve)\n");
    printf("Commands (USART1 115200 8N1):\n");
    printf("  s / S   : Start or restart sweep from 20 Hz\n");
    printf("  p / Spc : Pause or resume (HOLD <-> LIVE)\n");
    printf("  c / C   : Start Through Calibration sweep (short L == R)\n");
    printf("  k       : Clear calibration (unity reference)\n");
    printf("  K       : Toggle Continuous <-> Single-Shot sweep\n");
    printf("  d / D   : Dump 81 measured points as CSV\n");
    printf("  t / T   : Toggle color theme (DARK <-> white print LIGHT)\n");
    printf("  + / -   : Adjust drive amplitude (+10%% / -10%%, 10..90%%)\n");
    printf("  h / ?   : Show this help\n");
    printf("Button: Short press = Pause/Resume, Hold >= 1.2 s = Through Cal\n\n");
}

static void print_sweep_summary(void)
{
    char pk_mag[16];
    char pk_freq[16];
    char fc_str[16];
    char ref_str[16];
    const bode_summary_t *s = &g_bode.summary;

    fmt_signed_tenth(pk_mag, sizeof(pk_mag), s->peak_mag_db);
    fmt_freq_tenth(pk_freq, sizeof(pk_freq), s->peak_freq_hz);
    fmt_freq_tenth(fc_str, sizeof(fc_str), s->f_minus3db_hz);
    fmt_signed_tenth(ref_str, sizeof(ref_str), s->min_ref_dbfs);

    printf("[SWEEP #%lu] mode=%s cal=%s drv=%u%% pk=%sdB@%sHz -3dB=%sHz ref_min=%sdBFS ovr=%lu blk=%lucyc%s%s\n",
           (unsigned long)g_bode.sweep_count,
           g_bode.continuous ? "CONT" : "ONCE",
           g_bode.cal_failed ? "FAIL" : (g_bode.cal_valid ? "ON" : "OFF"),
           (unsigned)g_bode.drive_pct,
           pk_mag, pk_freq,
           (s->f_minus3db_hz > 0.0f) ? fc_str : "none",
           ref_str,
           (unsigned long)g_overruns,
           (unsigned long)g_last_block_cycles,
           s->any_clip ? " [CLIP]" : "",
           s->any_ref_low ? " [REF_LOW]" : "");
}

static void dump_csv(void)
{
    char fstr[16];
    char mstr[16];
    char pstr[16];
    char rstr[16];

    printf("idx,freq_hz,mag_db,phase_deg,ref_dbfs,flags\n");
    for (uint16_t k = 0U; k < BODE_NUM_POINTS; k++) {
        const bode_point_t *p = &g_bode.points[k];
        fmt_freq_tenth(fstr, sizeof(fstr), p->freq_hz);
        fmt_signed_tenth(mstr, sizeof(mstr), p->mag_db);
        fmt_signed_tenth(pstr, sizeof(pstr), p->phase_deg);
        fmt_signed_tenth(rstr, sizeof(rstr), p->ref_dbfs);
        printf("%u,%s,%s,%s,%s,0x%02X\n",
               (unsigned)k, fstr, mstr, pstr, rstr, (unsigned)p->flags);
    }
}

/* ---------- Public Entry Points ---------- */

void app_bode_init(void)
{
    disco_uart_tx_init();
    dwt_init();
    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_RED);
    BSP_PB_Init(BUTTON_WAKEUP, BUTTON_MODE_GPIO);

    memset(g_linein_buf, 0, sizeof(g_linein_buf));
    memset(g_zero_stereo, 0, sizeof(g_zero_stereo));
    memset(g_play_buf, 0, sizeof(g_play_buf));

    bode_engine_init(&g_bode, 1U);

    /* Initialize SDRAM + 800x480 DSI LCD BEFORE starting audio DMA */
    bode_ui_init(&g_bode);

    print_help();

    if (BSP_AUDIO_OUT_Init(OUTPUT_DEVICE_HEADPHONE | INPUT_DEVICE_INPUT_LINE_1,
                           BODE_OUT_VOLUME, AUDIO_FS) != AUDIO_OK) {
        printf("ERROR: BSP_AUDIO_OUT_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
    BSP_AUDIO_OUT_SetAudioFrameSlot(CODEC_AUDIOFRAME_SLOT_02);
    bode_codec_configure_linear();

    /* Configure SAI1_Block_B Slave RX synchronous to SAI1_Block_A */
    linein_sai_init();

    /* Pre-fill both halves of TX buffer so SAI TX starts seamlessly */
    bode_engine_process_block(&g_bode, NULL, (int16_t *)&g_play_buf[0], BLOCK_SIZE);
    bode_engine_process_block(&g_bode, NULL, (int16_t *)&g_play_buf[HALF_STEREO_LEN], BLOCK_SIZE);

    g_overruns = 0U;
    g_line_wr = 0U;
    g_line_rd = 0U;
    g_line_overflows = 0U;
    g_line_underflows = 0U;
    g_tx_state = BUF_NONE;

    if (HAL_SAI_Receive_DMA(&haudio_in_sai, (uint8_t *)g_linein_buf, FULL_STEREO_LEN) != HAL_OK) {
        printf("ERROR: Line-In SAI RX DMA failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
    g_hdma_sai_rx.XferHalfCpltCallback = linein_dma_half_cb;
    g_hdma_sai_rx.XferCpltCallback = linein_dma_full_cb;
    HAL_NVIC_ClearPendingIRQ(AUDIO_IN_SAIx_DMAx_IRQ);
    HAL_NVIC_EnableIRQ(AUDIO_IN_SAIx_DMAx_IRQ);

    if (BSP_AUDIO_OUT_Play(g_play_buf, FULL_STEREO_LEN * sizeof(uint16_t)) != AUDIO_OK) {
        printf("ERROR: BSP_AUDIO_OUT_Play failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }

    BSP_LED_On(LED_GREEN);
}

void app_bode_loop(void)
{
    static uint32_t prev_sweep_count = 0U;
    static uint8_t  prev_btn = 0U;
    static uint32_t btn_down_tick = 0U;
    static uint8_t  btn_long_fired = 0U;

    /* 1. Service full-duplex DMA block immediately when TX half/full fires */
    buf_state_t state = g_tx_state;
    if (state != BUF_NONE) {
        g_tx_state = BUF_NONE;

        int16_t *tx_dst = (state == BUF_HALF)
                              ? (int16_t *)&g_play_buf[0]
                              : (int16_t *)&g_play_buf[HALF_STEREO_LEN];

        if ((uint32_t)(g_line_wr - g_line_rd) > 2U) {
            g_line_rd = g_line_wr - 1U;
        }
        const int16_t *rx_src = (const int16_t *)g_zero_stereo;
        uint8_t line_popped = 0U;
        if ((uint32_t)(g_line_wr - g_line_rd) > 0U) {
            __DMB();
            rx_src = (const int16_t *)g_line_fifo[g_line_rd & (AUDIO_FIFO_SLOTS - 1U)];
            line_popped = 1U;
        } else {
            g_line_underflows++;
        }

        uint32_t t0 = dwt_cycles();
        bode_engine_process_block(&g_bode, rx_src, tx_dst, BLOCK_SIZE);
        g_last_block_cycles = dwt_cycles() - t0;

        if (line_popped) {
            __DMB();
            g_line_rd++;
        }
    }

    /* 2. Incremental DSI LCD update for completed frequency points & badges */
    if (g_tx_state == BUF_NONE) {
        bode_ui_update(&g_bode);
    }

    /* 3. LED indicators & completion log */
    if (g_bode.running) {
        BSP_LED_On(LED_GREEN);
    } else {
        BSP_LED_Off(LED_GREEN);
    }
    if (g_bode.summary.any_clip || g_bode.summary.any_ref_low ||
        g_bode.cal_failed || g_overruns > 0U) {
        BSP_LED_On(LED_RED);
    } else {
        BSP_LED_Off(LED_RED);
    }

    if (g_bode.sweep_count != prev_sweep_count) {
        prev_sweep_count = g_bode.sweep_count;
        print_sweep_summary();
    }

    /* 4. Non-blocking USER button: short press toggles Pause/Run, hold >= 1.2s starts Cal */
    uint32_t now = HAL_GetTick();
    uint8_t btn = (BSP_PB_GetState(BUTTON_WAKEUP) == GPIO_PIN_SET) ? 1U : 0U;
    if (btn && !prev_btn) {
        btn_down_tick = now;
        btn_long_fired = 0U;
    } else if (btn && !btn_long_fired && (now - btn_down_tick >= 1200U)) {
        btn_long_fired = 1U;
        printf("[CAL] Through Calibration started (short L == R)...\n");
        bode_engine_start_cal(&g_bode);
    } else if (!btn && prev_btn) {
        if (!btn_long_fired && (now - btn_down_tick >= 30U)) {
            if (g_bode.running) {
                bode_engine_set_paused(&g_bode, 1U);
                printf("[SWEEP] Paused (HOLD)\n");
            } else if (!g_bode.continuous && g_bode.cur_idx + 1U >= BODE_NUM_POINTS) {
                bode_engine_start_sweep(&g_bode);
                printf("[SWEEP] Started from 20 Hz\n");
            } else {
                bode_engine_set_paused(&g_bode, 0U);
                printf("[SWEEP] Resumed (LIVE)\n");
            }
        }
    }
    prev_btn = btn;

    /* 5. Non-blocking single-char UART CLI */
    uint8_t ch = 0U;
    if (HAL_UART_Receive(&huart1, &ch, 1, 0) == HAL_OK) {
        if (ch == 's' || ch == 'S') {
            bode_engine_start_sweep(&g_bode);
            printf("[SWEEP] Restarted from 20 Hz\n");
        } else if (ch == 'p' || ch == 'P' || ch == ' ') {
            bode_engine_set_paused(&g_bode, g_bode.running ? 1U : 0U);
            printf("[SWEEP] %s\n", g_bode.running ? "LIVE" : "HOLD");
        } else if (ch == 'c' || ch == 'C') {
            bode_engine_start_cal(&g_bode);
            printf("[CAL] Through Calibration started (short L == R)...\n");
        } else if (ch == 'k') {
            bode_engine_clear_cal(&g_bode);
            printf("[CAL] Cleared (unity reference)\n");
        } else if (ch == 'K') {
            bode_engine_set_continuous(&g_bode, g_bode.continuous ? 0U : 1U);
            printf("[MODE] %s\n", g_bode.continuous ? "Continuous loop" : "Single-shot");
        } else if (ch == 'd' || ch == 'D') {
            dump_csv();
        } else if (ch == 't' || ch == 'T') {
            fb_theme_t next = (bode_ui_get_theme() == FB_THEME_DARK) ? FB_THEME_LIGHT : FB_THEME_DARK;
            bode_ui_set_theme(next, &g_bode);
            printf("[THEME] %s\n", (next == FB_THEME_LIGHT) ? "LIGHT" : "DARK");
        } else if (ch == '+' || ch == '=') {
            bode_engine_set_drive_pct(&g_bode, (uint8_t)(g_bode.drive_pct + 10U));
            printf("[DRV] %u%%\n", (unsigned)g_bode.drive_pct);
        } else if (ch == '-' || ch == '_') {
            uint8_t next = (g_bode.drive_pct > 10U) ? (uint8_t)(g_bode.drive_pct - 10U) : 10U;
            bode_engine_set_drive_pct(&g_bode, next);
            printf("[DRV] %u%%\n", (unsigned)g_bode.drive_pct);
        } else if (ch == 'h' || ch == '?') {
            print_help();
            print_sweep_summary();
        }
    }
}
