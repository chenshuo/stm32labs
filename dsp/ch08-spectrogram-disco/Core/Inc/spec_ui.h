#ifndef SPEC_UI_HEADER_H
#define SPEC_UI_HEADER_H

#include "spec_engine.h"
#include <stdint.h>

#define SPEC_UI_W           800U
#define SPEC_UI_H           480U

typedef enum {
    SPEC_THEME_DARK = 0,
    SPEC_THEME_LIGHT
} spec_theme_t;

typedef enum {
    SPEC_UI_EVT_NONE = 0,
    SPEC_UI_EVT_CYCLE_SIZE,
    SPEC_UI_EVT_TOGGLE_SCALE,
    SPEC_UI_EVT_TOGGLE_DENOISE,
    SPEC_UI_EVT_LEARN_NOISE,
    SPEC_UI_EVT_TOGGLE_FREEZE,
    SPEC_UI_EVT_TOGGLE_THEME
} spec_ui_evt_t;

typedef struct {
    uint8_t      active_linein;
    uint8_t      log_scale;
    uint8_t      denoise_en;
    uint8_t      noise_learning;
    uint8_t      noise_ready;
    uint8_t      frozen;
    spec_theme_t theme;
    uint32_t     fft_size;
    uint32_t     stft_cycles;
} spec_ui_state_t;

/* Initialize UI onto an 800x480 ARGB8888 framebuffer (LCD_FB_START_ADDRESS on STM32, RAM on host) */
uint8_t       spec_ui_init(uint32_t *fb, const spec_ui_state_t *st, float fs);
void          spec_ui_redraw_chrome(const spec_ui_state_t *st, float fs);
void          spec_ui_clear_waterfall(const spec_ui_state_t *st);
void          spec_ui_push_column(const spec_engine_t *eng, const spec_ui_state_t *st);
void          spec_ui_update_chrome(const spec_ui_state_t *st, float fs);

#ifndef HOST_SIM
spec_ui_evt_t spec_ui_poll_touch(uint32_t now_ms);
void          spec_ui_service_dma(void);
uint8_t       spec_ui_is_scrolling(void);
uint32_t      spec_ui_last_dma2d_cycles(void);
uint32_t      spec_ui_last_col_cpu_cycles(void);
uint32_t      spec_ui_col_produced(void);
uint32_t      spec_ui_col_dropped(void);
void          spec_ui_reset_stats(void);
void          spec_ui_bench_scroll(const spec_engine_t *eng,
                                   uint32_t *out_dma2d_cyc,
                                   uint32_t *out_col_lin_cyc,
                                   uint32_t *out_col_log_cyc);
#endif

#endif /* SPEC_UI_H */
