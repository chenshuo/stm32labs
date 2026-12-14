#include "app_am.h"

#include "am_synth.h"
#include "dac.h"
#include "main.h"
#include "tim.h"
#include "usart.h"

#include <stdio.h>

/* 4.000 MS/s dual-DAC ping-pong DMA: 2048 RF samples = 512 us per half-buffer */
#define BUF_HALF        2048U
#define BUF_LEN         (BUF_HALF * 2U)
#define BUDGET_CYCLES   110592UL    /* 512 us @ 216 MHz */

extern DMA_HandleTypeDef hdma_dac1;

/* 16 KB internal SRAM circular buffer holding packed 32-bit (CH2<<16 | CH1) words */
static uint32_t g_dac_buf[BUF_LEN];
static am_synth_t g_synth;

/* Telemetry updated inside DMA IRQ */
static volatile uint32_t g_last_cycles = 0U;
static volatile uint32_t g_max_cycles = 0U;
static volatile uint32_t g_underruns = 0U;

/* Parameter requests posted by main loop and applied at DMA half-buffer boundary */
static volatile uint32_t g_req_carrier_hz = 0U;
static volatile int8_t   g_req_mode = -1;
static volatile int16_t  g_req_mod_pct = -1;
static volatile int8_t   g_req_mute = -1;

/* Main-loop shadow configuration */
static uint32_t  g_carrier_idx = 0U;
static am_mode_t g_mode = AM_MODE_ODE_TO_JOY;
static int16_t   g_mod_pct = 80;
static uint8_t   g_mute = 0U;
static uint8_t   g_pa4_boff = 1U;   /* 1 = Buffer OFF (wide RF bandwidth) */

/* ---------- UART printf hook (USART3 -> ST-LINK Virtual COM) ---------- */

int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    if (c == '\n') {
        uint8_t cr = '\r';
        HAL_UART_Transmit(&huart3, &cr, 1, 10);
    }
    HAL_UART_Transmit(&huart3, &c, 1, 10);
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

/* ---------- DMA callbacks (priority 0) ---------- */

static void apply_pending_updates(void)
{
    uint32_t f = g_req_carrier_hz;
    if (f != 0U) {
        am_synth_set_carrier(&g_synth, f);
        g_req_carrier_hz = 0U;
    }

    int8_t m = g_req_mode;
    if (m >= 0) {
        am_synth_set_mode(&g_synth, (am_mode_t)m);
        g_req_mode = -1;
    }

    int16_t mp = g_req_mod_pct;
    if (mp >= 0) {
        am_synth_set_mod_depth(&g_synth, (float)mp * 0.01f);
        g_req_mod_pct = -1;
    }

    int8_t mt = g_req_mute;
    if (mt >= 0) {
        am_synth_set_mute(&g_synth, (uint8_t)mt);
        g_req_mute = -1;
    }
}

static void check_dac_underrun(void)
{
    if (DAC->SR & DAC_SR_DMAUDR1) {
        g_underruns++;
        DAC->SR = DAC_SR_DMAUDR1;
        HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
    }
}

static void fill_half_buffer(uint32_t *dst)
{
    uint32_t t0 = dwt_cycles();
    apply_pending_updates();
    am_synth_fill_dual(&g_synth, dst, BUF_HALF);
    uint32_t cyc = dwt_cycles() - t0;

    g_last_cycles = cyc;
    if (cyc > g_max_cycles) {
        g_max_cycles = cyc;
    }
    check_dac_underrun();
}

static void dma_half_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    fill_half_buffer(&g_dac_buf[0]);
}

static void dma_full_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    fill_half_buffer(&g_dac_buf[BUF_HALF]);
}

static void dma_err_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
}

/* ---------- Hardware & CLI helpers ---------- */

static void print_status(void)
{
    uint32_t cyc = g_last_cycles;
    uint32_t max_cyc = g_max_cycles;
    uint32_t pct_x10 = (uint32_t)(((uint64_t)cyc * 1000ULL) / BUDGET_CYCLES);
    uint32_t max_pct_x10 = (uint32_t)(((uint64_t)max_cyc * 1000ULL) / BUDGET_CYCLES);

    printf("[AM] fc=%lu kHz | mode=%d (%s) | mod=%d%% | PA4_buf=%s | %s | cpu=%lu.%lu%% (max %lu.%lu%%, %lu cyc) | udr=%lu\n",
           (unsigned long)(am_carrier_freqs_hz[g_carrier_idx] / 1000U),
           (int)g_mode + 1,
           am_mode_name(g_mode),
           (int)g_mod_pct,
           g_pa4_boff ? "OFF" : "ON",
           g_mute ? "MUTED" : "TX",
           (unsigned long)(pct_x10 / 10U),
           (unsigned long)(pct_x10 % 10U),
           (unsigned long)(max_pct_x10 / 10U),
           (unsigned long)(max_pct_x10 % 10U),
           (unsigned long)cyc,
           (unsigned long)g_underruns);
}

static void toggle_pa4_buffer(void)
{
    HAL_TIM_Base_Stop(&htim6);
    CLEAR_BIT(DAC->CR, DAC_CR_EN1);
    g_pa4_boff = !g_pa4_boff;
    if (g_pa4_boff) {
        SET_BIT(DAC->CR, DAC_CR_BOFF1);
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
    } else {
        CLEAR_BIT(DAC->CR, DAC_CR_BOFF1);
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    }
    SET_BIT(DAC->CR, DAC_CR_EN1);
    HAL_TIM_Base_Start(&htim6);

    printf("[DAC] PA4 output buffer %s (%s)\n",
           g_pa4_boff ? "OFF" : "ON",
           g_pa4_boff ? "wide RF bandwidth for antenna" : "internal ~3us buffer");
}

static void select_mode(am_mode_t mode)
{
    g_mode = mode;
    g_req_mode = (int8_t)mode;
    g_max_cycles = 0U;
    printf("[MODE] %d: %s\n", (int)mode + 1, am_mode_name(mode));
}

static void print_help(void)
{
    printf("Controls (USART3 115200 8N1 or blue USER button):\n");
    printf("  USER btn / 1..4 : Select mode (1:Ode to Joy, 2:Mary Lamb, 3:1kHz Tone, 4:Carrier)\n");
    printf("  f               : Cycle carrier freq (540/630/720/810/900/600 kHz)\n");
    printf("  +/-             : Adjust AM modulation depth +/-10%% (10%%..100%%)\n");
    printf("  b               : Toggle PA4 output buffer OFF/ON (LD2 ON = Buffer OFF RF mode)\n");
    printf("  m               : Mute/unmute RF carrier output on PA4\n");
    printf("  p               : Print status, CPU load & underrun counter\n");
    printf("  h / ?           : Show this help\n\n");
}

/* ---------- Public entry points called from main.c ---------- */

void app_am_init(void)
{
    dwt_init();

    printf("\n\n=== NUCLEO-F767ZI Chapter 1 Medium-Wave AM Transmitter (fs = 4.000 MS/s) ===\n");
    printf("  PA4 (CN7 pin 17 / D24) : AM RF output -> 20-30 cm jumper wire antenna (+ Scope CH1)\n");
    printf("  PA5 (CN7 pin 10 / D13) : Baseband melody monitor (+ Scope CH2 / audio amp)\n");
    printf("  Tip: Tune portable AM radio to 540 kHz near antenna; use battery/longer USB if noisy.\n\n");

    am_synth_init(&g_synth, am_carrier_freqs_hz[g_carrier_idx], g_mode, (float)g_mod_pct * 0.01f);
    am_synth_fill_dual(&g_synth, g_dac_buf, BUF_LEN);

    /* LD2 indicates PA4 output buffer OFF (wide RF bandwidth active by default) */
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, g_pa4_boff ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* Hook circular DMA callbacks before starting DMA1_Stream5 -> DAC->DHR12RD */
    hdma_dac1.XferHalfCpltCallback = dma_half_cb;
    hdma_dac1.XferCpltCallback = dma_full_cb;
    hdma_dac1.XferErrorCallback = dma_err_cb;
    if (HAL_DMA_Start_IT(&hdma_dac1, (uint32_t)g_dac_buf, (uint32_t)&DAC->DHR12RD, BUF_LEN) != HAL_OK) {
        Error_Handler();
    }

    DAC->DHR12RD = g_dac_buf[0];
    DAC->SR = DAC_SR_DMAUDR1 | DAC_SR_DMAUDR2;
    SET_BIT(DAC->CR, DAC_CR_DMAEN1 | DAC_CR_EN1 | DAC_CR_EN2);

    if (HAL_TIM_Base_Start(&htim6) != HAL_OK) {
        Error_Handler();
    }

    print_help();
    print_status();
}

void app_am_loop(void)
{
    static uint32_t last_led_tick = 0U;
    static uint32_t last_note_seq = 0U;
    static uint8_t  prev_btn = 0U;
    static uint32_t last_btn_tick = 0U;

    uint32_t now = HAL_GetTick();

    /* LD1 blinks in sync with melody notes (or 2 Hz heartbeat in continuous modes) */
    if (g_mode == AM_MODE_ODE_TO_JOY || g_mode == AM_MODE_MARY_LAMB) {
        uint32_t seq = g_synth.note_change_seq;
        if (seq != last_note_seq) {
            last_note_seq = seq;
            HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
        }
    } else if (now - last_led_tick >= 250U) {
        last_led_tick = now;
        HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
    }

    /* Non-blocking blue USER button (PC13) cycles transmitter mode */
    uint8_t btn = (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin) == GPIO_PIN_SET);
    if (btn && !prev_btn && (now - last_btn_tick >= 150U)) {
        last_btn_tick = now;
        select_mode((am_mode_t)((g_mode + 1U) % AM_MODE_COUNT));
    }
    prev_btn = btn;

    /* Non-blocking single-char UART CLI */
    uint8_t ch = 0U;
    if (HAL_UART_Receive(&huart3, &ch, 1, 0) == HAL_OK) {
        if (ch >= '1' && ch <= '4') {
            select_mode((am_mode_t)(ch - '1'));
        } else if (ch == 'f' || ch == 'F') {
            g_carrier_idx = (g_carrier_idx + 1U) % AM_NUM_CARRIERS;
            g_req_carrier_hz = am_carrier_freqs_hz[g_carrier_idx];
            g_max_cycles = 0U;
            printf("[FREQ] %lu kHz\n", (unsigned long)(am_carrier_freqs_hz[g_carrier_idx] / 1000U));
        } else if (ch == '+' || ch == '=') {
            if (g_mod_pct <= 90) g_mod_pct += 10;
            g_req_mod_pct = g_mod_pct;
            printf("[MOD] depth = %d%%\n", (int)g_mod_pct);
        } else if (ch == '-' || ch == '_') {
            if (g_mod_pct >= 20) g_mod_pct -= 10;
            g_req_mod_pct = g_mod_pct;
            printf("[MOD] depth = %d%%\n", (int)g_mod_pct);
        } else if (ch == 'b' || ch == 'B') {
            toggle_pa4_buffer();
        } else if (ch == 'm' || ch == 'M') {
            g_mute = !g_mute;
            g_req_mute = (int8_t)g_mute;
            printf("[TX] RF output %s\n", g_mute ? "MUTED" : "ACTIVE");
        } else if (ch == 'p' || ch == 'P') {
            print_status();
        } else if (ch == 'h' || ch == 'H' || ch == '?') {
            print_help();
        }
    }
}
