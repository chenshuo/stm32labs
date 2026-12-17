#ifndef PITCH_UI_H
#define PITCH_UI_H

#include "fb_draw.h"
#include "pitch_engine.h"
#include <stdint.h>

typedef enum {
    PITCH_UI_EVT_NONE = 0,
    PITCH_UI_EVT_CYCLE_MODE,
    PITCH_UI_EVT_SEMI_DOWN,
    PITCH_UI_EVT_SEMI_UP,
    PITCH_UI_EVT_TOGGLE_WSOLA,
    PITCH_UI_EVT_TOGGLE_FREEZE,
    PITCH_UI_EVT_TOGGLE_THEME
} pitch_ui_evt_t;

typedef struct {
    uint8_t      active_linein;
    uint8_t      frozen;
    fb_theme_t   theme;
    pitch_mode_t mode;
    int32_t      semitones;
    uint8_t      use_wsola;
    float        cpu_pct;       /* 0.0f on host simulator */
} pitch_ui_state_t;

/* Initialize UI onto an 800x480 ARGB8888 framebuffer (LCD_FB_START_ADDRESS on STM32, RAM on host) */
uint8_t pitch_ui_init(uint32_t *fb, const pitch_engine_t *eng, const pitch_ui_state_t *st);
void    pitch_ui_redraw_all(const pitch_engine_t *eng, const pitch_ui_state_t *st);
void    pitch_ui_update(const pitch_engine_t *eng, const pitch_ui_state_t *st);

#ifndef HOST_SIM
pitch_ui_evt_t pitch_ui_poll_touch(uint32_t now_ms);
#endif

#endif /* PITCH_UI_H */
