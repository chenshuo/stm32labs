#include "eq_ui.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef HOST_SIM
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_ts.h"
#endif

/* Frequency response plot geometry (20 Hz .. 20 kHz, -18 .. +18 dB) */
#define PLOT_X0             56U
#define PLOT_Y0             54U
#define PLOT_W              720U
#define PLOT_H              148U
#define PLOT_X1             (PLOT_X0 + PLOT_W)
#define PLOT_Y1             (PLOT_Y0 + PLOT_H)
#define PLOT_Y_MID          (PLOT_Y0 + PLOT_H / 2U)
#define PLOT_DB_RANGE       18.0f
#define PLOT_PX_PER_DB      ((float)(PLOT_H / 2U) / PLOT_DB_RANGE)
#define PLOT_F_MIN          20.0f
#define PLOT_F_MAX          20000.0f

/* 7 vertical sliders */
#define SLIDER_AREA_Y0      224U
#define SLIDER_AREA_Y1      414U
#define SLIDER_TOP_Y        252U
#define SLIDER_BOT_Y        372U
#define SLIDER_MID_Y        312U
#define SLIDER_HALF_H       60U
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

typedef struct {
    uint32_t bg;
    uint32_t topbar;
    uint32_t card;
    uint32_t track_bg;
    uint32_t border;
    uint32_t grid;
    uint32_t text;
    uint32_t muted;
    uint32_t curve;
    uint32_t boost;
    uint32_t cut;
    uint32_t accent;
    uint32_t pill_on;
    uint32_t pill_off;
    uint32_t pill_idle;
    uint32_t pill_text;
    uint32_t btn_bg;
    uint32_t btn_act;
    uint32_t thumb;
    uint32_t thumb_line;
} eq_pal_t;

static const eq_pal_t k_pal_dark = {
    .bg         = 0xFF0F172AU,
    .topbar     = 0xFF1E293BU,
    .card       = 0xFF162033U,
    .track_bg   = 0xFF0F172AU,
    .border     = 0xFF334155U,
    .grid       = 0xFF263449U,
    .text       = 0xFFF1F5F9U,
    .muted      = 0xFF94A3B8U,
    .curve      = 0xFF22D3EEU,
    .boost      = 0xFF22C55EU,
    .cut        = 0xFFF59E0BU,
    .accent     = 0xFFFACC15U,
    .pill_on    = 0xFF16A34AU,
    .pill_off   = 0xFFDC2626U,
    .pill_idle  = 0xFF334155U,
    .pill_text  = 0xFFFFFFFFU,
    .btn_bg     = 0xFF1E293BU,
    .btn_act    = 0xFF0284C7U,
    .thumb      = 0xFFF1F5F9U,
    .thumb_line = 0xFF0F172AU
};

static const eq_pal_t k_pal_light = {
    .bg         = 0xFFFFFFFFU,
    .topbar     = 0xFFF1F5F9U,
    .card       = 0xFFFFFFFFU,
    .track_bg   = 0xFFE2E8F0U,
    .border     = 0xFF94A3B8U,
    .grid       = 0xFFE2E8F0U,
    .text       = 0xFF0F172AU,
    .muted      = 0xFF475569U,
    .curve      = 0xFF0369A1U,
    .boost      = 0xFF15803DU,
    .cut        = 0xFFEA580CU,
    .accent     = 0xFFB45309U,
    .pill_on    = 0xFF15803DU,
    .pill_off   = 0xFFB91C1CU,
    .pill_idle  = 0xFF64748BU,
    .pill_text  = 0xFFFFFFFFU,
    .btn_bg     = 0xFFE2E8F0U,
    .btn_act    = 0xFF0369A1U,
    .thumb      = 0xFF1E293BU,
    .thumb_line = 0xFFFFFFFFU
};

static const char *const k_btn_labels[BTN_COUNT] = {
    "BYPASS", "FLAT", "BASS", "VOCAL", "V-SHAPE", "INPUT"
};

static struct {
    uint32_t  *fb;
    uint8_t    ready;
    uint8_t    ts_ok;
    uint8_t    curve_dirty;
    uint8_t    prev_bypass;
    uint8_t    prev_linein;
    uint8_t    prev_sel_band;
    uint32_t   prev_cpu_x10;
    fb_theme_t prev_theme;
    float      prev_gain[EQ_NUM_BANDS];
    uint32_t   last_btn_touch_ms;
} g_ui;

static inline const eq_pal_t *get_pal(fb_theme_t theme)
{
    return (theme == FB_THEME_LIGHT) ? &k_pal_light : &k_pal_dark;
}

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
    const eq_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char buf[40];

    fb_fill_rect(fb, 0, 0, FB_UI_W, 44, p->topbar);
    fb_hline(fb, 0, 44, FB_UI_W, p->border);
    fb_draw_text(fb, 14, 12, "Ch4: 7-Band IIR EQ (48 kHz)", &Font20, p->text, p->topbar);

    uint32_t in_col = st->active_linein ? p->btn_act : p->pill_idle;
    fb_fill_rect(fb, 438, 8, 108, 28, in_col);
    fb_draw_text(fb, 446, 14, st->active_linein ? "IN: LINE" : "IN: MIC ", &Font16, p->pill_text, in_col);

    uint32_t pill_col = st->bypass ? p->pill_off : p->pill_on;
    fb_fill_rect(fb, 556, 8, 104, 28, pill_col);
    fb_draw_text(fb, 566, 14, st->bypass ? "BYPASS " : " EQ ON ", &Font16, p->pill_text, pill_col);

    if (st->cpu_x10 > 0U) {
        snprintf(buf, sizeof(buf), "CPU %lu.%lu%%",
                 (unsigned long)(st->cpu_x10 / 10U), (unsigned long)(st->cpu_x10 % 10U));
    } else {
        snprintf(buf, sizeof(buf), " 48.0 kHz");
    }
    fb_draw_text(fb, 672, 14, buf, &Font16, p->muted, p->topbar);
}

static void draw_curve(const biquad_eq_t *eq, const eq_ui_status_t *st)
{
    const eq_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    static const float k_grid_freqs[] = {
        50.0f, 100.0f, 200.0f, 500.0f, 1000.0f, 2000.0f, 5000.0f, 10000.0f
    };

    fb_fill_rect(fb, PLOT_X0, PLOT_Y0, PLOT_W, PLOT_H, p->card);
    fb_draw_rect(fb, PLOT_X0, PLOT_Y0, PLOT_W, PLOT_H, p->border);

    for (uint32_t i = 0; i < sizeof(k_grid_freqs) / sizeof(k_grid_freqs[0]); i++) {
        fb_vline(fb, freq_to_x(k_grid_freqs[i]), PLOT_Y0 + 1U, PLOT_H - 2U, p->grid);
    }

    uint16_t y_p12 = db_to_y(+12.0f);
    uint16_t y_n12 = db_to_y(-12.0f);
    fb_hline(fb, PLOT_X0 + 1U, y_p12, PLOT_W - 2U, p->grid);
    fb_hline(fb, PLOT_X0 + 1U, y_n12, PLOT_W - 2U, p->grid);
    fb_hline(fb, PLOT_X0 + 1U, PLOT_Y_MID, PLOT_W - 2U, p->border);

    fb_draw_text(fb, 12, y_p12 - 5U, "+12", &Font12, p->muted, p->bg);
    fb_draw_text(fb, 18, PLOT_Y_MID - 5U, " 0", &Font12, p->muted, p->bg);
    fb_draw_text(fb, 12, y_n12 - 5U, "-12", &Font12, p->muted, p->bg);

    fb_draw_text(fb, PLOT_X0 - 6U, PLOT_Y1 + 4U, "20", &Font12, p->muted, p->bg);
    fb_draw_text(fb, freq_to_x(100.0f) - 10U, PLOT_Y1 + 4U, "100", &Font12, p->muted, p->bg);
    fb_draw_text(fb, freq_to_x(500.0f) - 10U, PLOT_Y1 + 4U, "500", &Font12, p->muted, p->bg);
    fb_draw_text(fb, freq_to_x(1000.0f) - 6U, PLOT_Y1 + 4U, "1k", &Font12, p->muted, p->bg);
    fb_draw_text(fb, freq_to_x(4000.0f) - 6U, PLOT_Y1 + 4U, "4k", &Font12, p->muted, p->bg);
    fb_draw_text(fb, freq_to_x(10000.0f) - 10U, PLOT_Y1 + 4U, "10k", &Font12, p->muted, p->bg);
    fb_draw_text(fb, PLOT_X1 - 22U, PLOT_Y1 + 4U, "20k", &Font12, p->muted, p->bg);

    uint32_t curve_col = st->bypass ? p->muted : p->curve;
    uint16_t prev_x = PLOT_X0 + 1U;
    uint16_t prev_y = PLOT_Y_MID;
    for (uint16_t dx = 0; dx < PLOT_W; dx += 4U) {
        float t = (float)dx / (float)(PLOT_W - 1U);
        float f = PLOT_F_MIN * powf(PLOT_F_MAX / PLOT_F_MIN, t);
        float mag_db = st->bypass ? 0.0f : biquad_eq_eval_mag_db(eq, f);
        uint16_t x = (uint16_t)(PLOT_X0 + dx);
        uint16_t y = db_to_y(mag_db);
        if (dx > 0U) {
            fb_draw_line(fb, prev_x, prev_y, x, y, curve_col);
            if (y + 1U < PLOT_Y1) {
                fb_draw_line(fb, prev_x, prev_y + 1U, x, y + 1U, curve_col);
            }
        }
        prev_x = x;
        prev_y = y;
    }

    uint32_t dot_col = st->bypass ? p->border : p->accent;
    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        uint16_t bx = freq_to_x(k_eq_bands[b].freq_hz);
        float mag_db = st->bypass ? 0.0f : biquad_eq_eval_mag_db(eq, k_eq_bands[b].freq_hz);
        fb_fill_circle(fb, bx, db_to_y(mag_db), 4, dot_col);
    }
}

static void draw_slider(uint32_t band, float gain_db, uint8_t selected, const eq_ui_status_t *st)
{
    const eq_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    uint16_t cx = slider_center_x(band);
    uint16_t card_x = (uint16_t)(SLIDER_X_START + band * SLIDER_COL_W + 4U);
    uint16_t card_w = SLIDER_COL_W - 8U;
    char buf[16];

    fb_fill_rect(fb, card_x, SLIDER_AREA_Y0, card_w, SLIDER_AREA_Y1 - SLIDER_AREA_Y0, p->card);
    fb_draw_rect(fb, card_x, SLIDER_AREA_Y0, card_w, SLIDER_AREA_Y1 - SLIDER_AREA_Y0,
                 selected ? p->accent : p->border);

    int32_t db_i = (int32_t)lroundf(gain_db);
    if (db_i > 0) snprintf(buf, sizeof(buf), "+%lddB", (long)db_i);
    else          snprintf(buf, sizeof(buf), "%lddB", (long)db_i);
    uint32_t val_col = (db_i == 0) ? p->muted : (db_i > 0 ? p->boost : p->cut);
    uint16_t vlen = (uint16_t)strlen(buf);
    uint16_t vx = (uint16_t)(cx - (vlen * Font16.Width) / 2U);
    fb_draw_text(fb, vx, SLIDER_AREA_Y0 + 6U, buf, &Font16, val_col, p->card);

    uint16_t tx = (uint16_t)(cx - SLIDER_TRACK_W / 2U);
    fb_fill_rect(fb, tx, SLIDER_TOP_Y, SLIDER_TRACK_W, SLIDER_BOT_Y - SLIDER_TOP_Y, p->track_bg);
    fb_hline(fb, cx - 22U, SLIDER_MID_Y, 44U, p->border);

    int32_t knob_y = (int32_t)SLIDER_MID_Y - (int32_t)lroundf(gain_db * 5.0f);
    if (knob_y < (int32_t)SLIDER_TOP_Y) knob_y = (int32_t)SLIDER_TOP_Y;
    if (knob_y > (int32_t)SLIDER_BOT_Y) knob_y = (int32_t)SLIDER_BOT_Y;

    uint32_t fill_col = st->bypass ? p->muted : (gain_db >= 0.0f ? p->curve : p->cut);
    if (knob_y < (int32_t)SLIDER_MID_Y) {
        fb_fill_rect(fb, tx + 2U, (uint16_t)knob_y, SLIDER_TRACK_W - 4U,
                     (uint16_t)(SLIDER_MID_Y - knob_y), fill_col);
    } else if (knob_y > (int32_t)SLIDER_MID_Y) {
        fb_fill_rect(fb, tx + 2U, SLIDER_MID_Y, SLIDER_TRACK_W - 4U,
                     (uint16_t)(knob_y - SLIDER_MID_Y), fill_col);
    }

    uint16_t kx = (uint16_t)(cx - SLIDER_THUMB_W / 2U);
    uint16_t ky = (uint16_t)(knob_y - SLIDER_THUMB_H / 2U);
    fb_fill_rect(fb, kx, ky, SLIDER_THUMB_W, SLIDER_THUMB_H, selected ? p->accent : p->thumb);
    fb_hline(fb, kx + 8U, (uint16_t)knob_y, SLIDER_THUMB_W - 16U, p->thumb_line);

    uint16_t lbl_len = (uint16_t)strlen(k_eq_bands[band].label);
    uint16_t lx = (uint16_t)(cx - (lbl_len * Font16.Width) / 2U);
    fb_draw_text(fb, lx, SLIDER_AREA_Y1 - 24U, k_eq_bands[band].label, &Font16,
                 selected ? p->accent : p->text, p->card);
}

static void draw_buttons(const eq_ui_status_t *st)
{
    const eq_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;

    for (uint32_t i = 0; i < BTN_COUNT; i++) {
        uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
        uint32_t bg = (i == 0U && st->bypass) ? p->pill_off : p->btn_bg;
        uint32_t fg = (i == 0U && st->bypass) ? p->pill_text : p->text;
        fb_fill_rect(fb, bx, BTN_Y0, BTN_W, BTN_H, bg);
        fb_draw_rect(fb, bx, BTN_Y0, BTN_W, BTN_H, p->border);

        uint16_t len = (uint16_t)strlen(k_btn_labels[i]);
        uint16_t tx = (uint16_t)(bx + (BTN_W - len * Font16.Width) / 2U);
        fb_draw_text(fb, tx, BTN_Y0 + 14U, k_btn_labels[i], &Font16, fg, bg);
    }
}

uint8_t eq_ui_init(uint32_t *fb, const biquad_eq_t *eq, const eq_ui_status_t *st)
{
    memset(&g_ui, 0, sizeof(g_ui));
    g_ui.fb = fb;

#ifndef HOST_SIM
    if (BSP_LCD_Init() != LCD_OK) return 0;
    BSP_LCD_LayerDefaultInit(0, (uint32_t)fb);
    BSP_LCD_SelectLayer(0);
    BSP_LCD_DisplayOn();
    g_ui.ts_ok = (BSP_TS_Init(FB_UI_W, FB_UI_H) == TS_OK) ? 1U : 0U;
#endif

    g_ui.ready = 1U;
    eq_ui_redraw_all(eq, st);
    return 1U;
}

void eq_ui_redraw_all(const biquad_eq_t *eq, const eq_ui_status_t *st)
{
    if (!g_ui.ready) return;
    const eq_pal_t *p = get_pal(st->theme);
    fb_clear(g_ui.fb, p->bg);

    draw_topbar(st);
    draw_curve(eq, st);
    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        draw_slider(b, eq->gain_db[b], (b == st->selected_band), st);
        g_ui.prev_gain[b] = eq->gain_db[b];
    }
    draw_buttons(st);

    g_ui.prev_bypass = st->bypass;
    g_ui.prev_linein = st->active_linein;
    g_ui.prev_sel_band = st->selected_band;
    g_ui.prev_cpu_x10 = st->cpu_x10;
    g_ui.prev_theme = st->theme;
    g_ui.curve_dirty = 0;
}

void eq_ui_mark_curve_dirty(void)
{
    g_ui.curve_dirty = 1U;
}

void eq_ui_update(const biquad_eq_t *eq, const eq_ui_status_t *st)
{
    if (!g_ui.ready) return;

    if (st->theme != g_ui.prev_theme) {
        eq_ui_redraw_all(eq, st);
        return;
    }

    uint8_t top_dirty = (st->bypass != g_ui.prev_bypass) ||
                        (st->active_linein != g_ui.prev_linein) ||
                        (st->cpu_x10 != g_ui.prev_cpu_x10);
    if (top_dirty) draw_topbar(st);

    if (st->bypass != g_ui.prev_bypass) {
        g_ui.curve_dirty = 1U;
        draw_buttons(st);
    }

    for (uint32_t b = 0; b < EQ_NUM_BANDS; b++) {
        uint8_t sel_changed = ((b == st->selected_band) != (b == g_ui.prev_sel_band));
        uint8_t gain_changed = (fabsf(eq->gain_db[b] - g_ui.prev_gain[b]) > 0.05f);
        if (sel_changed || gain_changed || (st->bypass != g_ui.prev_bypass)) {
            draw_slider(b, eq->gain_db[b], (b == st->selected_band), st);
            g_ui.prev_gain[b] = eq->gain_db[b];
            if (gain_changed) g_ui.curve_dirty = 1U;
        }
    }

    if (g_ui.curve_dirty) {
        draw_curve(eq, st);
        g_ui.curve_dirty = 0;
    }

    g_ui.prev_bypass = st->bypass;
    g_ui.prev_linein = st->active_linein;
    g_ui.prev_sel_band = st->selected_band;
    g_ui.prev_cpu_x10 = st->cpu_x10;
}

#ifndef HOST_SIM
eq_ui_event_t eq_ui_poll_touch(uint32_t now_ms)
{
    eq_ui_event_t evt = { EQ_UI_EVT_NONE, 0, 0.0f, EQ_PRESET_FLAT };
    if (!g_ui.ready || !g_ui.ts_ok) return evt;

    TS_StateTypeDef ts;
    if (BSP_TS_GetState(&ts) != TS_OK || ts.touchDetected == 0U) return evt;

    uint16_t x = ts.touchX[0];
    uint16_t y = ts.touchY[0];

    /* 0. Tap top bar to toggle DARK/LIGHT theme */
    if (y < 44U && (now_ms - g_ui.last_btn_touch_ms >= 250U)) {
        g_ui.last_btn_touch_ms = now_ms;
        evt.type = EQ_UI_EVT_TOGGLE_THEME;
        return evt;
    }

    /* 1. Slider drag area */
    if (y >= SLIDER_AREA_Y0 && y <= SLIDER_AREA_Y1 &&
        x >= SLIDER_X_START && x < SLIDER_X_START + EQ_NUM_BANDS * SLIDER_COL_W) {
        uint8_t band = (uint8_t)((x - SLIDER_X_START) / SLIDER_COL_W);
        if (band < EQ_NUM_BANDS) {
            int32_t cy = (int32_t)y;
            if (cy < (int32_t)SLIDER_TOP_Y) cy = (int32_t)SLIDER_TOP_Y;
            if (cy > (int32_t)SLIDER_BOT_Y) cy = (int32_t)SLIDER_BOT_Y;
            float db = floorf(((float)((int32_t)SLIDER_MID_Y - cy) / 5.0f) * 2.0f + 0.5f) * 0.5f;
            evt.type = EQ_UI_EVT_BAND_CHANGED;
            evt.band = band;
            evt.gain_db = db;
            return evt;
        }
    }

    /* 2. Bottom button bar */
    if (y >= BTN_Y0 && y <= BTN_Y0 + BTN_H && (now_ms - g_ui.last_btn_touch_ms >= 220U)) {
        for (uint32_t i = 0; i < BTN_COUNT; i++) {
            uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
            if (x >= bx && x <= bx + BTN_W) {
                g_ui.last_btn_touch_ms = now_ms;
                if (i == 0U) evt.type = EQ_UI_EVT_TOGGLE_BYPASS;
                else if (i == 1U) { evt.type = EQ_UI_EVT_PRESET; evt.preset = EQ_PRESET_FLAT; }
                else if (i == 2U) { evt.type = EQ_UI_EVT_PRESET; evt.preset = EQ_PRESET_BASS; }
                else if (i == 3U) { evt.type = EQ_UI_EVT_PRESET; evt.preset = EQ_PRESET_VOCAL; }
                else if (i == 4U) { evt.type = EQ_UI_EVT_PRESET; evt.preset = EQ_PRESET_VSHAPE; }
                else if (i == 5U) evt.type = EQ_UI_EVT_CYCLE_INPUT;
                return evt;
            }
        }
    }
    return evt;
}
#endif
