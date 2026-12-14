#include "app_conv.h"

#include "arm_math.h"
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

/* DMA audio buffers in internal SRAM */
static int32_t  g_scratch[SCRATCH_BUFF_SIZE];
static uint16_t g_rec_buf[FULL_STEREO_LEN];
static uint16_t g_play_buf[FULL_STEREO_LEN];

/* UPOLA working buffers in internal SRAM (fast) */
static arm_rfft_fast_instance_f32 g_rfft;
static float g_dry_buf[BLOCK_SIZE];
static float g_ola_tail[BLOCK_SIZE];
static float g_fft_tmp[FFT_SIZE];
static float g_fft_acc[FFT_SIZE];

/* Frequency-domain delay line (FDL): 108 x 1024 floats = 432 KB in 16 MB SDRAM */
static float (*g_fdl)[FFT_SIZE] = (float (*)[FFT_SIZE])SDRAM_DEVICE_ADDR;
static uint32_t g_fdl_head = 0;

/* 1-pole DC blocker state for PDM mic (Chapter 4.1) */
static float g_dc_x1 = 0.0f;
static float g_dc_y1 = 0.0f;

/* Runtime state */
static volatile buf_state_t g_rec_state = BUF_NONE;
static volatile uint32_t    g_overruns = 0;
static uint8_t              g_audio_out_started = 0;
static reverb_mode_t        g_mode = MODE_TUNNEL_MIX;
static uint8_t              g_volume = 75;
static uint32_t             g_last_cycles = 0;
static float                g_last_peak = 0.0f;

/* ---------- UART printf hook (USART1 -> ST-LINK Virtual COM) ---------- */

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

/* ---------- BSP Audio IN DMA callbacks ---------- */

void BSP_AUDIO_IN_HalfTransfer_CallBack(void)
{
    if (g_rec_state != BUF_NONE) {
        g_overruns++;
    }
    g_rec_state = BUF_HALF;
}

void BSP_AUDIO_IN_TransferComplete_CallBack(void)
{
    if (g_rec_state != BUF_NONE) {
        g_overruns++;
    }
    g_rec_state = BUF_FULL;
}

void BSP_AUDIO_IN_Error_CallBack(void)
{
    BSP_LED_On(LED_RED);
}

void BSP_AUDIO_OUT_Error_CallBack(void)
{
    BSP_LED_On(LED_RED);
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

static void process_audio_block(const uint16_t *in_stereo, uint16_t *out_stereo)
{
    uint32_t t0 = dwt_cycles();
    float peak = 0.0f;

    /* 1. Stereo PDM mic -> mono float + 1-pole DC blocker */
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
        if (a > peak) peak = a;
    }
    g_last_peak = peak;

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
    /* Keep line compact (~45 B = ~3.9 ms @ 115200 bps) to stay well inside 23.2 ms block */
    printf("[CONV] m=%d v=%u cyc=%lu (%lu.%lu%%) pk=%lu%% ovr=%lu\n",
           (int)g_mode,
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
    printf("  +/- : Headphone volume +/- 5 (current: %u)\n", (unsigned)g_volume);
    printf("  p   : Print CPU load & mic peak\n");
    printf("  h   : Show this help\n\n");
}

/* ---------- Public entry points ---------- */

void app_conv_init(void)
{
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
    memset(g_play_buf, 0, sizeof(g_play_buf));

    /* Initialize Audio OUT (WM8994 + SAI1) BEFORE starting Audio IN recording
     * so WM8994 init delays and PLLI2S setup cannot disturb DMA phase alignment. */
    if (BSP_AUDIO_OUT_Init(OUTPUT_DEVICE_HEADPHONE, g_volume, AUDIO_FS) != AUDIO_OK) {
        printf("ERROR: BSP_AUDIO_OUT_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
    BSP_AUDIO_OUT_SetAudioFrameSlot(CODEC_AUDIOFRAME_SLOT_02);

    if (BSP_AUDIO_IN_Init(AUDIO_FS, DEFAULT_AUDIO_IN_BIT_RESOLUTION, AUDIO_CHANNELS) != AUDIO_OK) {
        printf("ERROR: BSP_AUDIO_IN_Init failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
    BSP_AUDIO_IN_AllocScratch(g_scratch, SCRATCH_BUFF_SIZE);

    print_help();
    set_mode(MODE_TUNNEL_MIX);

    g_overruns = 0;
    g_rec_state = BUF_NONE;
    if (BSP_AUDIO_IN_Record(g_rec_buf, FULL_STEREO_LEN) != AUDIO_OK) {
        printf("ERROR: BSP_AUDIO_IN_Record failed!\n");
        BSP_LED_On(LED_RED);
        Error_Handler();
    }
}

void app_conv_loop(void)
{
    static uint8_t  prev_btn = 0;
    static uint32_t last_btn_tick = 0;
    static uint32_t last_stat_tick = 0;

    buf_state_t state = g_rec_state;
    if (state != BUF_NONE) {
        g_rec_state = BUF_NONE;

        if (state == BUF_HALF) {
            process_audio_block(&g_rec_buf[0], &g_play_buf[0]);
            if (!g_audio_out_started) {
                /* Start playback right after the first half-buffer is ready so
                 * SAI DMA reads [0..HALF-1] while DFSDM DMA records [HALF..FULL-1]. */
                BSP_AUDIO_OUT_Play(g_play_buf, FULL_STEREO_LEN * sizeof(uint16_t));
                g_audio_out_started = 1;
            }
        } else {
            process_audio_block(&g_rec_buf[HALF_STEREO_LEN], &g_play_buf[HALF_STEREO_LEN]);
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

    /* Periodic status print every 3 seconds */
    if (now - last_stat_tick >= 3000U) {
        last_stat_tick = now;
        print_status();
    }

    /* Non-blocking single-char serial command poll */
    uint8_t ch = 0;
    if (HAL_UART_Receive(&huart1, &ch, 1, 0) == HAL_OK) {
        if (ch >= '0' && ch < '0' + MODE_COUNT) {
            set_mode((reverb_mode_t)(ch - '0'));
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
