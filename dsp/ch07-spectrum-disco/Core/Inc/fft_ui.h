#ifndef FFT_UI_H
#define FFT_UI_H

#include "fb_draw.h"
#include "fft_analyzer.h"
#include <stdint.h>

typedef enum {
    FFT_UI_EVT_NONE = 0,
    FFT_UI_EVT_CYCLE_SIZE,
    FFT_UI_EVT_CYCLE_WIN,
    FFT_UI_EVT_TOGGLE_SCALE,
    FFT_UI_EVT_TOGGLE_PEAK_HOLD,
    FFT_UI_EVT_TOGGLE_FREEZE,
    FFT_UI_EVT_CYCLE_INPUT,
    FFT_UI_EVT_TOGGLE_THEME
} fft_ui_evt_t;

typedef struct {
    uint8_t         active_linein;
    uint8_t         monitor_on;
    uint8_t         log_scale;
    fft_peak_mode_t peak_mode;
    uint8_t         frozen;
    fb_theme_t      theme;
} fft_ui_state_t;

/* Initialize UI onto an 800x480 ARGB8888 framebuffer (LCD_FB_START_ADDRESS on STM32, RAM on host) */
uint8_t fft_ui_init(uint32_t *fb, const fft_analyzer_t *an, const fft_ui_state_t *st);
void    fft_ui_redraw_all(const fft_analyzer_t *an, const fft_ui_state_t *st);
void    fft_ui_update(const fft_analyzer_t *an, const fft_ui_state_t *st);

#ifndef HOST_SIM
fft_ui_evt_t fft_ui_poll_touch(uint32_t now_ms);
#endif

#endif /* FFT_UI_H */
