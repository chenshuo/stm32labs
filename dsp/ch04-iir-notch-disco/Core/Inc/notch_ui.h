#ifndef NOTCH_UI_H
#define NOTCH_UI_H

#include "fb_draw.h"
#include "notch_engine.h"
#include <stdint.h>

typedef enum {
    NOTCH_UI_EVT_NONE = 0,
    NOTCH_UI_EVT_TOGGLE_NHS,
    NOTCH_UI_EVT_CLEAR_SLOTS,
    NOTCH_UI_EVT_GAIN_DOWN,
    NOTCH_UI_EVT_GAIN_UP,
    NOTCH_UI_EVT_CYCLE_Q,
    NOTCH_UI_EVT_TOGGLE_THEME
} notch_ui_evt_t;

typedef struct {
    uint8_t    active_linein;
    uint8_t    nhs_en;
    uint8_t    frozen;
    fb_theme_t theme;
    float      loop_gain;
    float      q_factor;
    uint32_t   num_active;
} notch_ui_state_t;

/* Initialize UI onto an 800x480 ARGB8888 framebuffer (LCD_FB_START_ADDRESS on STM32, RAM on host) */
uint8_t notch_ui_init(uint32_t *fb, const notch_engine_t *eng, const notch_ui_state_t *st);
void    notch_ui_redraw_all(const notch_engine_t *eng, const notch_ui_state_t *st);
void    notch_ui_update(const notch_engine_t *eng, const notch_ui_state_t *st);

#ifndef HOST_SIM
notch_ui_evt_t notch_ui_poll_touch(uint32_t now_ms);
#endif

#endif /* NOTCH_UI_H */
