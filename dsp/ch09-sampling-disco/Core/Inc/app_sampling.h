#ifndef APP_SAMPLING_H
#define APP_SAMPLING_H

void app_sampling_init(void);
void app_sampling_loop(void);

/* Hardware ISR hooks called from stm32f7xx_it.c */
void app_sampling_adc_irq(void);
void app_sampling_dac_dma_irq(void);

#endif /* APP_SAMPLING_H */
