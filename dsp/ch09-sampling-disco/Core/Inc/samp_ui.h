#ifndef SAMP_UI_H
#define SAMP_UI_H

#include "fb_draw.h"
#include "samp_engine.h"
#include <stdint.h>

typedef enum {
    SAMP_UI_EVT_NONE = 0,
    SAMP_UI_EVT_CYCLE_MODE,     /* Button 0: ALIAS -> INVERT -> QUANT -> DITHER -> NSHAPE */
    SAMP_UI_EVT_BTN1,           /* Button 1: FREQ - (9A) or BITS 4/5/6 (9B) */
    SAMP_UI_EVT_BTN2,           /* Button 2: FREQ + (9A) or INPUT AUTO/MIC/LINE (9B) */
    SAMP_UI_EVT_BTN3,           /* Button 3: SWEEP ON/OFF (9A) or MON ON/MUTE (9B) */
    SAMP_UI_EVT_TOGGLE_FREEZE,  /* Button 4: FREEZE / RESUME */
    SAMP_UI_EVT_TOGGLE_THEME    /* Button 5: DARK / LIGHT */
} samp_ui_evt_t;

typedef struct {
    uint8_t     active_linein;  /* 1 = Line-In active, 0 = MEMS Mic active */
    uint8_t     input_sel;      /* 0 = AUTO, 1 = MIC, 2 = LINE */
    uint8_t     muted;          /* 1 = headphone output muted */
    uint8_t     frozen;         /* 1 = display frozen */
    fb_theme_t  theme;
    samp_mode_t mode;
    uint8_t     bits;
    uint8_t     auto_sweep;
    uint8_t     hw_jumper_ok;
} samp_ui_state_t;

/* Initialize UI onto an 800x480 ARGB8888 framebuffer (LCD_FB_START_ADDRESS on STM32, RAM on host) */
uint8_t samp_ui_init(uint32_t *fb, const samp_engine_t *eng, const samp_ui_state_t *st);
void    samp_ui_redraw_all(const samp_engine_t *eng, const samp_ui_state_t *st);
void    samp_ui_update(const samp_engine_t *eng, const samp_ui_state_t *st);

/* Incremental non-blocking UI refresh (keeps each slice well below one 5.33 ms audio block) */
void    samp_ui_begin_update(const samp_engine_t *eng, const samp_ui_state_t *st);
uint8_t samp_ui_step(void);
uint8_t samp_ui_is_busy(void);

#ifndef HOST_SIM
samp_ui_evt_t samp_ui_poll_touch(uint32_t now_ms);
#endif

#endif /* SAMP_UI_H */
