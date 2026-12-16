#include "app_fir_phase.h"

#include "arm_math.h"
#include "dac.h"
#include "main.h"
#include "tim.h"
#include "usart.h"

#include <stdio.h>

/* TIM6: 108 MHz / (0 + 1) / (2249 + 1) = 48000 Hz exact */
#define SAMPLE_RATE     48000U
#define DAC_MID         2048
#define DAC_AMP         1400    /* Headroom for Gibbs / IIR overshoot without clipping */
#define BUF_HALF        128U
#define BUF_LEN         (BUF_HALF * 2U)

extern DMA_HandleTypeDef hdma_dac1;

/* Dual 12-bit right-aligned DAC buffer: low 16 bits = PA4 (CH1), high 16 bits = PA5 (CH2) */
static uint32_t g_dac_buf[BUF_LEN];
static uint32_t g_phase_cnt = 0;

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

static inline uint16_t float_to_dac(float v)
{
    int32_t code = DAC_MID + (int32_t)(v * (float)DAC_AMP);
    if (code < 0) code = 0;
    if (code > 4095) code = 4095;
    return (uint16_t)code;
}

static void fill_block(uint32_t *dst, uint32_t len)
{
    /* Starter: 200 Hz square wave on both PA4 (CH1) and PA5 (CH2).
     * TODO: Run linear-phase FIR (Rect / Hann / Remez, 31/63/127 taps) on CH1
     *       and matched nonlinear-phase IIR (Butterworth / Elliptic) on CH2.
     */
    const uint32_t period = SAMPLE_RATE / 200U; /* 240 samples = 5 ms */
    for (uint32_t i = 0; i < len; i++) {
        float x = (g_phase_cnt < period / 2U) ? +1.0f : -1.0f;
        if (++g_phase_cnt >= period) {
            g_phase_cnt = 0;
        }
        uint16_t ch1 = float_to_dac(x);
        uint16_t ch2 = float_to_dac(x);
        dst[i] = ((uint32_t)ch2 << 16) | (uint32_t)ch1;
    }
}

static void dma_half_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    fill_block(&g_dac_buf[0], BUF_HALF);
}

static void dma_full_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    fill_block(&g_dac_buf[BUF_HALF], BUF_HALF);
}

static void dma_err_cb(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
}

void app_fir_phase_init(void)
{
    printf("\n\nNUCLEO-F767ZI Chapter 3 Dual-DAC Linear-Phase FIR vs IIR Starter (fs=48 kHz)\n");
    printf("  PA4 (CN7 pin 17 / D24) : CH1 (Linear-phase FIR)\n");
    printf("  PA5 (CN7 pin 10 / D13) : CH2 (Nonlinear-phase IIR)\n");

    fill_block(&g_dac_buf[0], BUF_LEN);

    /* Dual-channel simultaneous DAC DMA into DAC->DHR12RD */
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
}

void app_fir_phase_loop(void)
{
    static uint32_t last_led_tick = 0;
    uint32_t now = HAL_GetTick();
    if (now - last_led_tick >= 250U) {
        last_led_tick = now;
        HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
    }
}
