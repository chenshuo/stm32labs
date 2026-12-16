#ifndef EQ_UI_H
#define EQ_UI_H

#include "biquad_eq.h"
#include <stdint.h>

typedef enum {
    EQ_UI_EVT_NONE = 0,
    EQ_UI_EVT_BAND_CHANGED,
    EQ_UI_EVT_TOGGLE_BYPASS,
    EQ_UI_EVT_PRESET,
    EQ_UI_EVT_CYCLE_INPUT
} eq_ui_evt_type_t;

typedef struct {
    eq_ui_evt_type_t type;
    uint8_t          band;
    float            gain_db;
    eq_preset_t      preset;
} eq_ui_event_t;

typedef struct {
    uint8_t  bypass;
    uint8_t  active_linein;
    uint8_t  selected_band;
    uint32_t cpu_x10;
    float    peak;
} eq_ui_status_t;

uint8_t       eq_ui_init(const biquad_eq_t *eq, const eq_ui_status_t *st);
void          eq_ui_mark_curve_dirty(void);
void          eq_ui_update(const biquad_eq_t *eq, const eq_ui_status_t *st);
eq_ui_event_t eq_ui_poll_touch(uint32_t now_ms);

#endif /* EQ_UI_H */
