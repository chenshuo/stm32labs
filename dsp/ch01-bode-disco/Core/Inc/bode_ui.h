#ifndef BODE_UI_H
#define BODE_UI_H

#include "bode_engine.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize 800x480 DSI LCD (must be called BEFORE audio/SAI init) and draw static frame */
void bode_ui_init(const bode_engine_t *eng);

/* Full clear and redraw of grid, headers, trace, and summary card */
void bode_ui_redraw_all(const bode_engine_t *eng);

/* Incremental dirty-region update for newly finished points and status badges */
void bode_ui_update(bode_engine_t *eng);

#ifdef __cplusplus
}
#endif

#endif /* BODE_UI_H */
