#ifndef BODE_UI_H
#define BODE_UI_H

#include "bode_engine.h"
#include "fb_draw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize UI onto an explicit 800x480 ARGB8888 framebuffer (LCD_FB_START_ADDRESS on STM32, RAM on host) */
void       bode_ui_init_fb(uint32_t *fb, const bode_engine_t *eng, fb_theme_t theme);

#ifndef HOST_SIM
/* Initialize 800x480 DSI LCD (must be called BEFORE audio/SAI init) and draw static frame */
void       bode_ui_init(const bode_engine_t *eng);
#endif

void       bode_ui_set_theme(fb_theme_t theme, const bode_engine_t *eng);
fb_theme_t bode_ui_get_theme(void);

/* Full clear and redraw of grid, headers, trace, and summary card */
void       bode_ui_redraw_all(const bode_engine_t *eng);

/* Incremental dirty-region update for newly finished points and status badges */
void       bode_ui_update(bode_engine_t *eng);

#ifdef __cplusplus
}
#endif

#endif /* BODE_UI_H */
