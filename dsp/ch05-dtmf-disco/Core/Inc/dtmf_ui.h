#ifndef DTMF_UI_H
#define DTMF_UI_H

#include "dtmf_decoder.h"
#include "fb_draw.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float       tone_db[DTMF_NUM_TONES];
    int8_t      active_row;
    int8_t      active_col;
    char        active_digit;
    uint8_t     harm_check_en;
    uint8_t     harm_rejected;
    uint8_t     monitor_on;
    uint8_t     active_linein;
    uint32_t    cpu_pct_x10;
    const char *history;
    uint8_t     history_len;
    uint32_t    history_seq;
    uint32_t    total_digits;
    fb_theme_t  theme;
} dtmf_ui_state_t;

/* Initialize onto an explicit 800x480 ARGB8888 framebuffer */
uint8_t dtmf_ui_init_fb(uint32_t *fb, fb_theme_t theme);

#ifndef HOST_SIM
/* Initializes DSI LCD (800x480) and draws static chrome. Returns 1 on success, 0 on failure. */
uint8_t dtmf_ui_init(void);
#endif

/* Performs incremental dirty-region LCD update from the current decoder/app state. */
void dtmf_ui_update(const dtmf_ui_state_t *st);

#ifdef __cplusplus
}
#endif

#endif /* DTMF_UI_H */
