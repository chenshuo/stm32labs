#include "eq_ui.h"

#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_ts.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define UI_W                800U
#define UI_H                480U

/* Dark slate color palette (ARGB8888) */
#define COL_BG              0xFF0F172AU
#define COL_TOPBAR          0xFF1E293BU
#define COL_CARD            0xFF162033U
#define COL_BORDER          0xFF334155U
#define COL_GRID            0xFF263449U
#define COL_TEXT            0xFFF1F5F9U
#define COL_MUTED           0xFF94A3B8U
#define COL_CYAN            0xFF22D3EEU
#define COL_BLUE            0xFF38BDF8U
#define COL_GREEN           0xFF22C55EU
#define COL_AMBER           0xFFF59E0BU
#define COL_GOLD            0xFFFACC15U
#define COL_RED             0xFFEF4444U
#define COL_PILL_ON         0xFF16A34AU
#define COL_PILL_OFF        0xFFDC2626U
#define COL_BTN_BG          0xFF1E293BU
#define COL_BTN_ACT         0xFF0284C7U

/* Frequency response plot geometry (20 Hz .. 20 kHz, -18 .. +18 dB) */
#define PLOT_X0             56U
#define PLOT_Y0             54U
#define PLOT_W              720U
#define PLOT_H              148U
#define PLOT_X1             (PLOT_X0 + PLOT_W)
#define PLOT_Y1             (PLOT_Y0 + PLOT_H)
#define PLOT_Y_MID          (PLOT_Y0 + PLOT_H / 2U) /* 0 dB line = y 128 */
#define PLOT_DB_RANGE       18.0f
#define PLOT_PX_PER_DB      ((float)(PLOT_H / 2U) / PLOT_DB_RANGE)
#define PLOT_F_MIN          20.0f
#define PLOT_F_MAX          20000.0f

/* 7 vertical sliders */
#define SLIDER_AREA_Y0      224U
#define SLIDER_AREA_Y1      414U
#define SLIDER_TOP_Y        252U
#define SLIDER_BOT_Y        372U
#define SLIDER_MID_Y        312U /* 0 dB center */
#define SLIDER_HALF_H       60U  /* 5 px / dB for +/-12 dB */
#define SLIDER_TRACK_W      12U
#define SLIDER_THUMB_W      46U
#define SLIDER_THUMB_H      18U
#define SLIDER_COL_W        104U
#define SLIDER_X_START      36U

/* Bottom touch buttons (6 buttons across 800 px) */
#define BTN_COUNT           6U
#define BTN_Y0              426U
#define BTN_H               44U
#define BTN_W               122U
#define BTN_GAP             8U
#define BTN_X0              14U

static const char *const k_btn_labels[BTN_COUNT] = {
    "BYPASS", "FLAT", "BASS", "VOCAL", "V-SHAPE", "INPUT"
};

static struct {
    uint8_t  ready;
    uint8_t  ts_ok;
    uint8_t  curve_dirty;
    uint8_t  prev_bypass;
    uint8_t  prev_linein;
    uint8_t  prev_sel_band;
    uint32_t prev_cpu_x10;
    float    prev_gain[EQ_NUM_BANDS];
    uint32_t last_btn_touch_ms;
} g_ui;

static uint16_t freq_to_x(float f)
{
    float t = log10f(f / PLOT_F_MIN) / log10f(PLOT_F_MAX / PLOT_F_MIN);
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return (uint16_t)(PLOT_X0 + (uint16_t)(t * (float)(PLOT_W - 1U)));
}

static uint16_t db_to_y(float db)
{
    if (db > PLOT_DB_RANGE) db = PLOT_DB_RANGE;
    if (db < -PLOT_DB_RANGE) db = -PLOT_DB_RANGE;
    int32_t y = (int32_t)PLOT_Y_MID - (int32_t)lroundf(db * PLOT_PX_PER_DB);
    if (y < (int32_t)PLOT_Y0 + 1) y = (int32_t)PLOT_Y0 + 1;
    if (y > (int32_t)PLOT_Y1 - 1) y = (int32_t)PLOT_Y1 - 1;
    return (uint16_t)y;
}

static uint16_t slider_center_x(uint32_t band)
{
    return (uint16_t)(SLIDER_X_START + band * SLIDER_COL_W + SLIDER_COL_W / 2U);
}

static void draw_topbar(const eq_ui_status_t *st)
{
    char buf[40];

    BSP_LCD_SetTextColor(COL_TOPBAR);
    BSP_LCD_FillRect(0, 0, UI_W, 44);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawHLine(0, 44, UI_W);

    BSP_LCD_SetFont(&Font20);
    BSP_LCD_SetBackColor(COL_TOPBAR);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_DisplayStringAt(14, 12, (uint8_t *)"Ch4: 7-Band IIR EQ (48 kHz)", LEFT_MODE);

    /* Input badge */
    uint32_t in_col = st->active_linein ? COL_BTN_ACT : COL_BORDER;
    BSP_LCD_SetTextColor(in_col);
    BSP_LCD_FillRect(438, 8, 108, 28);
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(in_col);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_DisplayStringAt(446, 14,
                            (uint8_t *)(st->active_linein ? "IN: LINE" : "IN: MIC "),
                            LEFT_MODE);

    /* Bypass / Active pill */
    uint32_t pill_col = st->bypass ? COL_PILL_OFF : COL_PILL_ON;
    BSP_LCD_SetTextColor(pill_col);
    BSP_LCD_FillRect(556, 8, 104, 28);
    BSP_LCD_SetBackColor(pill_col);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_DisplayStringAt(566, 14,
                            (uint8_t *)(st->bypass ? "BYPASS " : " EQ ON "),
                            LEFT_MODE);

    /* CPU load */
    snprintf(buf, sizeof(buf), "CPU %lu.%lu%%",
             (unsigned long)(st->cpu_x10 / 10U),
             (unsigned long)(st->cpu_x10 % 10U));
    BSP_LCD_SetBackColor(COL_TOPBAR);
    BSP_LCD_SetTextColor(COL_MUTED);
    BSP_LCD_DisplayStringAt(672, 14, (uint8_t *)buf, LEFT_MODE);
}

static void draw_curve(const biquad_eq_t *eq, uint8_t bypass)
{
    static const float k_grid_freqs[] = {
        50.0f, 100.0f, 200.0f, 500.0f, 1000.0f, 2000.0f, 5000.0f, 10000.0f
    };

    /* Background & border */
    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(PLOT_X0, PLOT_Y0, PLOT_W, PLOT_H);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawRect(PLOT_X0, PLOT_Y0, PLOT_W, PLOT_H);

    /* Vertical frequency gridlines */
    BSP_LCD_SetTextColor(COL_GRID);
    for (uint32_t i = 0; i < sizeof(k_grid_freqs) / sizeof(k_grid_freqs[0]); i++) {
        uint16_t gx = freq_to_x(k_grid_freqs[i]);
        BSP_LCD_DrawVLine(gx, PLOT_Y0 + 1, PLOT_H - 2);
    }

    /* Horizontal dB gridlines (+12, 0, -12 dB) */
    uint16_t y_p12 = db_to_y(+12.0f);
    uint16_t y_n12 = db_to_y(-12.0f);
    BSP_LCD_DrawHLine(PLOT_X0 + 1, y_p12, PLOT_W - 2);
    BSP_LCD_DrawHLine(PLOT_X0 + 1, y_n12, PLOT_W - 2);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawHLine(PLOT_X0 + 1, PLOT_Y_MID, PLOT_W - 2);

    /* Y-axis labels */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(COL_BG);
    BSP_LCD_SetTextColor(COL_MUTED);
    BSP_LCD_DisplayStringAt(12, y_p12 - 5, (uint8_t *)"+12", LEFT_MODE);
    BSP_LCD_DisplayStringAt(18, PLOT_Y_MID - 5, (uint8_t *)" 0", LEFT_MODE);
    BSP_LCD_DisplayStringAt(12, y_n12 - 5, (uint8_t *)"-12", LEFT_MODE);

    /* X-axis frequency labels */
    BSP_LCD_DisplayStringAt(PLOT_X0 - 6, PLOT_Y1 + 4, (uint8_t *)"20", LEFT_MODE);
    BSP_LCD_DisplayStringAt(freq_to_x(100.0f) - 10, PLOT_Y1 + 4, (uint8_t *)"100", LEFT_MODE);
    BSP_LCD_DisplayStringAt(freq_to_x(500.0f) - 10, PLOT_Y1 + 4, (uint8_t *)"500", LEFT_MODE);
    BSP_LCD_DisplayStringAt(freq_to_x(1000.0f) - 6, PLOT_Y1 + 4, (uint8_t *)"1k", LEFT_MODE);
    BSP_LCD_DisplayStringAt(freq_to_x(4000.0f) - 6, PLOT_Y1 + 4, (uint8_t *)"4k", LEFT_MODE);
    BSP_LCD_DisplayStringAt(freq_to_x(10000.0f) - 10, PLOT_Y1 + 4, (uint8_t *)"10k", LEFT_MODE);
    BSP_LCD_DisplayStringAt(PLOT_X1 - 22, PLOT_Y1 + 4, (uint8_t *)"20k", LEFT_MODE);

    /* Composite frequency response curve (step every 4 px = 180 points) */
    uint32_t curve_col = bypass ? COL_MUTED : COL_CYAN;
    BSP_LCD_SetTextColor(curve_col);
    uint16_t prev_x = PLOT_X0 + 1;
    uint16_t prev_y = PLOT_Y_MID;
    for (uint16_t dx = 0; dx < PLOT_W; dx += 4U) {
        float t = (float)dx / (float)(PLOT_W - 1U);
        float f = PLOT_F_MIN * powf(PLOT_F_MAX / PLOT_F_MIN, t);
        float mag_db = bypass ? 0.0f : biquad_eq_eval_mag_db(eq, f);
        uint16_t x = (uint16_t)(PLOT_X0 + dx);
        uint16_t y = db_to_y(mag_db);
        if (dx > 0U) {
            BSP_LCD_DrawLine(prev_x, prev_y, x, y);
            if (y + 1U < PLOT_Y1) {
                BSP_LCD_DrawLine(prev_x, prev_y + 1U, x, y + 1U);
            }
        }
        prev_x = x;
        prev_y = y;
    }

    /* Band center markers */
    BSP_LCD_SetTextColor(bypass ? COL_BORDER : COL_GOLD);
    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        uint16_t bx = freq_to_x(k_eq_bands[b].freq_hz);
        float mag_db = bypass ? 0.0f : biquad_eq_eval_mag_db(eq, k_eq_bands[b].freq_hz);
        uint16_t by = db_to_y(mag_db);
        BSP_LCD_FillCircle(bx, by, 4);
    }
}

static void draw_slider(uint32_t band, float gain_db, uint8_t selected, uint8_t bypass)
{
    uint16_t cx = slider_center_x(band);
    uint16_t card_x = (uint16_t)(SLIDER_X_START + band * SLIDER_COL_W + 4U);
    uint16_t card_w = SLIDER_COL_W - 8U;
    char buf[16];

    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(card_x, SLIDER_AREA_Y0, card_w, SLIDER_AREA_Y1 - SLIDER_AREA_Y0);
    BSP_LCD_SetTextColor(selected ? COL_GOLD : COL_BORDER);
    BSP_LCD_DrawRect(card_x, SLIDER_AREA_Y0, card_w, SLIDER_AREA_Y1 - SLIDER_AREA_Y0);

    /* Gain readout at top of slider card */
    int32_t db_i = (int32_t)lroundf(gain_db);
    if (db_i > 0) {
        snprintf(buf, sizeof(buf), "+%lddB", (long)db_i);
    } else {
        snprintf(buf, sizeof(buf), "%lddB", (long)db_i);
    }
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_SetTextColor(db_i == 0 ? COL_MUTED : (db_i > 0 ? COL_GREEN : COL_AMBER));
    BSP_LCD_DisplayStringAt(card_x + 12, SLIDER_AREA_Y0 + 6, (uint8_t *)buf, LEFT_MODE);

    /* Track background */
    uint16_t tx = (uint16_t)(cx - SLIDER_TRACK_W / 2U);
    BSP_LCD_SetTextColor(COL_BG);
    BSP_LCD_FillRect(tx, SLIDER_TOP_Y, SLIDER_TRACK_W, SLIDER_BOT_Y - SLIDER_TOP_Y);

    /* Zero tick line */
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawHLine(cx - 22, SLIDER_MID_Y, 44);

    /* Active fill from 0 dB center to knob */
    int32_t knob_y = (int32_t)SLIDER_MID_Y - (int32_t)lroundf(gain_db * 5.0f);
    if (knob_y < (int32_t)SLIDER_TOP_Y) knob_y = (int32_t)SLIDER_TOP_Y;
    if (knob_y > (int32_t)SLIDER_BOT_Y) knob_y = (int32_t)SLIDER_BOT_Y;

    uint32_t fill_col = bypass ? COL_MUTED : (gain_db >= 0.0f ? COL_CYAN : COL_AMBER);
    BSP_LCD_SetTextColor(fill_col);
    if (knob_y < (int32_t)SLIDER_MID_Y) {
        BSP_LCD_FillRect(tx + 2, (uint16_t)knob_y, SLIDER_TRACK_W - 4,
                         (uint16_t)(SLIDER_MID_Y - knob_y));
    } else if (knob_y > (int32_t)SLIDER_MID_Y) {
        BSP_LCD_FillRect(tx + 2, SLIDER_MID_Y, SLIDER_TRACK_W - 4,
                         (uint16_t)(knob_y - SLIDER_MID_Y));
    }

    /* Thumb knob */
    uint16_t kx = (uint16_t)(cx - SLIDER_THUMB_W / 2U);
    uint16_t ky = (uint16_t)(knob_y - SLIDER_THUMB_H / 2U);
    BSP_LCD_SetTextColor(selected ? COL_GOLD : COL_TEXT);
    BSP_LCD_FillRect(kx, ky, SLIDER_THUMB_W, SLIDER_THUMB_H);
    BSP_LCD_SetTextColor(COL_BG);
    BSP_LCD_DrawHLine(kx + 8, (uint16_t)knob_y, SLIDER_THUMB_W - 16);

    /* Band frequency label at bottom */
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_SetTextColor(selected ? COL_GOLD : COL_TEXT);
    uint16_t lbl_len = (uint16_t)strlen(k_eq_bands[band].label);
    uint16_t lx = (uint16_t)(cx - (lbl_len * 11U) / 2U);
    BSP_LCD_DisplayStringAt(lx, SLIDER_AREA_Y1 - 24,
                            (uint8_t *)k_eq_bands[band].label, LEFT_MODE);
}

static void draw_buttons(uint8_t bypass)
{
    BSP_LCD_SetFont(&Font16);
    for (uint32_t i = 0; i < BTN_COUNT; i++) {
        uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
        uint32_t bg = (i == 0U && bypass) ? COL_PILL_OFF : COL_BTN_BG;
        BSP_LCD_SetTextColor(bg);
        BSP_LCD_FillRect(bx, BTN_Y0, BTN_W, BTN_H);
        BSP_LCD_SetTextColor(COL_BORDER);
        BSP_LCD_DrawRect(bx, BTN_Y0, BTN_W, BTN_H);

        BSP_LCD_SetBackColor(bg);
        BSP_LCD_SetTextColor(COL_TEXT);
        uint16_t len = (uint16_t)strlen(k_btn_labels[i]);
        uint16_t tx = (uint16_t)(bx + (BTN_W - len * 11U) / 2U);
        BSP_LCD_DisplayStringAt(tx, BTN_Y0 + 14, (uint8_t *)k_btn_labels[i], LEFT_MODE);
    }
}

uint8_t eq_ui_init(const biquad_eq_t *eq, const eq_ui_status_t *st)
{
    memset(&g_ui, 0, sizeof(g_ui));

    if (BSP_LCD_Init() != LCD_OK) {
        return 0;
    }
    BSP_LCD_LayerDefaultInit(0, LCD_FB_START_ADDRESS);
    BSP_LCD_SelectLayer(0);
    BSP_LCD_DisplayOn();
    BSP_LCD_Clear(COL_BG);

    g_ui.ts_ok = (BSP_TS_Init(UI_W, UI_H) == TS_OK) ? 1U : 0U;
    g_ui.ready = 1U;
    g_ui.curve_dirty = 1U;

    draw_topbar(st);
    draw_curve(eq, st->bypass);
    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        draw_slider(b, eq->gain_db[b], (b == st->selected_band), st->bypass);
        g_ui.prev_gain[b] = eq->gain_db[b];
    }
    draw_buttons(st->bypass);

    g_ui.prev_bypass = st->bypass;
    g_ui.prev_linein = st->active_linein;
    g_ui.prev_sel_band = st->selected_band;
    g_ui.prev_cpu_x10 = st->cpu_x10;
    g_ui.curve_dirty = 0;
    return 1U;
}

void eq_ui_mark_curve_dirty(void)
{
    g_ui.curve_dirty = 1U;
}

void eq_ui_update(const biquad_eq_t *eq, const eq_ui_status_t *st)
{
    if (!g_ui.ready) {
        return;
    }

    uint8_t top_dirty = (st->bypass != g_ui.prev_bypass) ||
                        (st->active_linein != g_ui.prev_linein) ||
                        (st->cpu_x10 != g_ui.prev_cpu_x10);
    if (top_dirty) {
        draw_topbar(st);
    }

    if (st->bypass != g_ui.prev_bypass) {
        g_ui.curve_dirty = 1U;
        draw_buttons(st->bypass);
    }

    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        uint8_t sel_changed = ((b == st->selected_band) != (b == g_ui.prev_sel_band));
        uint8_t gain_changed = (fabsf(eq->gain_db[b] - g_ui.prev_gain[b]) > 0.05f);
        if (sel_changed || gain_changed || (st->bypass != g_ui.prev_bypass)) {
            draw_slider(b, eq->gain_db[b], (b == st->selected_band), st->bypass);
            g_ui.prev_gain[b] = eq->gain_db[b];
            if (gain_changed) {
                g_ui.curve_dirty = 1U;
            }
        }
    }

    if (g_ui.curve_dirty) {
        draw_curve(eq, st->bypass);
        g_ui.curve_dirty = 0;
    }

    g_ui.prev_bypass = st->bypass;
    g_ui.prev_linein = st->active_linein;
    g_ui.prev_sel_band = st->selected_band;
    g_ui.prev_cpu_x10 = st->cpu_x10;
}

eq_ui_event_t eq_ui_poll_touch(uint32_t now_ms)
{
    eq_ui_event_t evt = { EQ_UI_EVT_NONE, 0, 0.0f, EQ_PRESET_FLAT };
    if (!g_ui.ready || !g_ui.ts_ok) {
        return evt;
    }

    TS_StateTypeDef ts;
    if (BSP_TS_GetState(&ts) != TS_OK || ts.touchDetected == 0U) {
        return evt;
    }

    uint16_t x = ts.touchX[0];
    uint16_t y = ts.touchY[0];

    /* 1. Slider drag area */
    if (y >= SLIDER_AREA_Y0 && y <= SLIDER_AREA_Y1 &&
        x >= SLIDER_X_START && x < SLIDER_X_START + EQ_NUM_BANDS * SLIDER_COL_W) {
        uint8_t band = (uint8_t)((x - SLIDER_X_START) / SLIDER_COL_W);
        if (band < EQ_NUM_BANDS) {
            int32_t cy = (int32_t)y;
            if (cy < (int32_t)SLIDER_TOP_Y) cy = (int32_t)SLIDER_TOP_Y;
            if (cy > (int32_t)SLIDER_BOT_Y) cy = (int32_t)SLIDER_BOT_Y;
            float db = (float)((int32_t)SLIDER_MID_Y - cy) / 5.0f;
            /* Snap to 0.5 dB steps */
            db = floorf(db * 2.0f + 0.5f) * 0.5f;
            evt.type = EQ_UI_EVT_BAND_CHANGED;
            evt.band = band;
            evt.gain_db = db;
            return evt;
        }
    }

    /* 2. Bottom button bar (debounced 220 ms) */
    if (y >= BTN_Y0 && y <= BTN_Y0 + BTN_H && (now_ms - g_ui.last_btn_touch_ms >= 220U)) {
        for (uint32_t i = 0; i < BTN_COUNT; i++) {
            uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
            if (x >= bx && x <= bx + BTN_W) {
                g_ui.last_btn_touch_ms = now_ms;
                if (i == 0U) {
                    evt.type = EQ_UI_EVT_TOGGLE_BYPASS;
                } else if (i == 1U) {
                    evt.type = EQ_UI_EVT_PRESET;
                    evt.preset = EQ_PRESET_FLAT;
                } else if (i == 2U) {
                    evt.type = EQ_UI_EVT_PRESET;
                    evt.preset = EQ_PRESET_BASS;
                } else if (i == 3U) {
                    evt.type = EQ_UI_EVT_PRESET;
                    evt.preset = EQ_PRESET_VOCAL;
                } else if (i == 4U) {
                    evt.type = EQ_UI_EVT_PRESET;
                    evt.preset = EQ_PRESET_VSHAPE;
                } else if (i == 5U) {
                    evt.type = EQ_UI_EVT_CYCLE_INPUT;
                }
                return evt;
            }
        }
    }

    return evt;
}
