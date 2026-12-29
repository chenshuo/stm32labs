#include "fft_ui.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef HOST_SIM
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_ts.h"
#endif

/* Main spectrum plot geometry */
#define PLOT_X0             56U
#define PLOT_Y0             102U
#define PLOT_W              720U
#define PLOT_H              290U
#define PLOT_X1             (PLOT_X0 + PLOT_W)
#define PLOT_Y1             (PLOT_Y0 + PLOT_H)
#define PLOT_DB_TOP         0.0f
#define PLOT_DB_BOT         (-100.0f)
#define PLOT_LIN_FMAX       12000.0f
#define PLOT_LOG_FMIN       20.0f
#define PLOT_LOG_FMAX       20000.0f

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
    uint32_t border;
    uint32_t grid;
    uint32_t text;
    uint32_t muted;
    uint32_t trace;
    uint32_t trace_fill;
    uint32_t peak_env;
    uint32_t marker;
    uint32_t tune_ok;
    uint32_t tune_off;
    uint32_t thd_text;
    uint32_t pill_on;
    uint32_t pill_off;
    uint32_t pill_idle;
    uint32_t pill_text;
    uint32_t btn_bg;
    uint32_t btn_act;
} fft_pal_t;

static const fft_pal_t k_pal_dark = {
    .bg         = 0xFF0F172AU,
    .topbar     = 0xFF1E293BU,
    .card       = 0xFF162033U,
    .border     = 0xFF334155U,
    .grid       = 0xFF263449U,
    .text       = 0xFFF1F5F9U,
    .muted      = 0xFF94A3B8U,
    .trace      = 0xFF22D3EEU,
    .trace_fill = 0xFF0E4F66U,
    .peak_env   = 0xFFF59E0BU,
    .marker     = 0xFFFACC15U,
    .tune_ok    = 0xFF22C55EU,
    .tune_off   = 0xFF22D3EEU,
    .thd_text   = 0xFFF59E0BU,
    .pill_on    = 0xFF16A34AU,
    .pill_off   = 0xFFDC2626U,
    .pill_idle  = 0xFF334155U,
    .pill_text  = 0xFFFFFFFFU,
    .btn_bg     = 0xFF1E293BU,
    .btn_act    = 0xFF0284C7U
};

static const fft_pal_t k_pal_light = {
    .bg         = 0xFFFFFFFFU,
    .topbar     = 0xFFF1F5F9U,
    .card       = 0xFFFFFFFFU,
    .border     = 0xFF94A3B8U,
    .grid       = 0xFFE2E8F0U,
    .text       = 0xFF0F172AU,
    .muted      = 0xFF475569U,
    .trace      = 0xFF0369A1U,
    .trace_fill = 0xFFBAE6FDU,
    .peak_env   = 0xFFEA580CU,
    .marker     = 0xFFB45309U,
    .tune_ok    = 0xFF15803DU,
    .tune_off   = 0xFF0369A1U,
    .thd_text   = 0xFFC2410CU,
    .pill_on    = 0xFF15803DU,
    .pill_off   = 0xFFB91C1CU,
    .pill_idle  = 0xFF64748BU,
    .pill_text  = 0xFFFFFFFFU,
    .btn_bg     = 0xFFE2E8F0U,
    .btn_act    = 0xFF0369A1U
};

static struct {
    uint32_t       *fb;
    uint8_t         ready;
    uint8_t         ts_ok;
    uint32_t        last_touch_ms;
    uint8_t         prev_linein;
    uint8_t         prev_frozen;
    uint8_t         prev_log;
    fft_peak_mode_t prev_pkmode;
    uint32_t        prev_fft_size;
    fft_win_t       prev_win;
    fb_theme_t      prev_theme;
} g_ui;

static inline const fft_pal_t *get_pal(fb_theme_t theme)
{
    return (theme == FB_THEME_LIGHT) ? &k_pal_light : &k_pal_dark;
}

static uint16_t db_to_y(float db)
{
    if (db > PLOT_DB_TOP) db = PLOT_DB_TOP;
    if (db < PLOT_DB_BOT) db = PLOT_DB_BOT;
    float frac = (PLOT_DB_TOP - db) / (PLOT_DB_TOP - PLOT_DB_BOT);
    uint16_t y = (uint16_t)(PLOT_Y0 + (uint16_t)(frac * (float)(PLOT_H - 2U)) + 1U);
    if (y >= PLOT_Y1) y = PLOT_Y1 - 1U;
    return y;
}

static uint16_t freq_to_x(float f, uint8_t log_scale)
{
    float t;
    if (log_scale) {
        if (f < PLOT_LOG_FMIN) f = PLOT_LOG_FMIN;
        if (f > PLOT_LOG_FMAX) f = PLOT_LOG_FMAX;
        t = log10f(f / PLOT_LOG_FMIN) / log10f(PLOT_LOG_FMAX / PLOT_LOG_FMIN);
    } else {
        if (f < 0.0f) f = 0.0f;
        if (f > PLOT_LIN_FMAX) f = PLOT_LIN_FMAX;
        t = f / PLOT_LIN_FMAX;
    }
    return (uint16_t)(PLOT_X0 + (uint16_t)(t * (float)(PLOT_W - 1U)));
}

static void ui_fill_rect(uint32_t *fb, uint16_t x, uint16_t y,
                         uint16_t w, uint16_t h, uint32_t col)
{
    if (x >= FB_UI_W || y >= FB_UI_H || w == 0U || h == 0U) return;
    if ((uint32_t)x + w > FB_UI_W) w = (uint16_t)(FB_UI_W - x);
    if ((uint32_t)y + h > FB_UI_H) h = (uint16_t)(FB_UI_H - y);
#ifndef HOST_SIM
    if ((uint32_t)w * (uint32_t)h >= 256U) {
        BSP_LCD_SetTextColor(col);
        BSP_LCD_FillRect(x, y, w, h);
        return;
    }
#endif
    fb_fill_rect(fb, x, y, w, h, col);
}

static void draw_topbar(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    const fft_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char buf[40];

    ui_fill_rect(fb, 0, 0, FB_UI_W, 44, p->topbar);
    fb_hline(fb, 0, 44, FB_UI_W, p->border);

    fb_draw_text(fb, 14, 12, "Ch7: Real-Time FFT Analyzer", &Font20, p->text, p->topbar);

    /* Input badge */
    uint32_t in_col = st->active_linein ? p->btn_act : p->pill_idle;
    ui_fill_rect(fb, 430, 8, 108, 28, in_col);
    fb_draw_text(fb, 440, 14, st->active_linein ? "IN: LINE" : "IN: MIC ", &Font16, p->pill_text, in_col);

    /* Freeze badge */
    uint32_t fr_col = st->frozen ? p->pill_off : p->pill_on;
    ui_fill_rect(fb, 548, 8, 92, 28, fr_col);
    fb_draw_text(fb, 561, 14, st->frozen ? "FROZEN" : " LIVE ", &Font16, p->pill_text, fr_col);

    /* Resolution readout */
    float df = an->fs / (float)an->fft_size;
    snprintf(buf, sizeof(buf), "df=%.1fHz", (double)df);
    fb_draw_text(fb, 652, 14, buf, &Font16, p->muted, p->topbar);
}

static void draw_readout_strip(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    const fft_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char buf[48];

    ui_fill_rect(fb, 14, 50, FB_UI_W - 28U, 44, p->card);
    fb_draw_rect(fb, 14, 50, FB_UI_W - 28U, 44, p->border);

    if (an->res.has_tone) {
        snprintf(buf, sizeof(buf), "f0: %7.1f Hz", (double)an->res.peak_freq_hz);
        fb_draw_text(fb, 26, 62, buf, &Font20, p->marker, p->card);

        snprintf(buf, sizeof(buf), "%-3s %+3ldc", an->res.note_name, (long)an->res.cents);
        uint32_t tune_col = (an->res.cents >= -10 && an->res.cents <= 10) ? p->tune_ok : p->tune_off;
        fb_draw_text(fb, 246, 62, buf, &Font20, tune_col, p->card);

        snprintf(buf, sizeof(buf), "%5.1f dBFS", (double)an->res.peak_db);
        fb_draw_text(fb, 382, 62, buf, &Font20, p->text, p->card);
    } else {
        fb_draw_text(fb, 26, 62, "f0:    ---  Hz   --         (low signal)", &Font20, p->muted, p->card);
    }

    if (an->res.has_thd) {
        snprintf(buf, sizeof(buf), "THD %4.1f%%", (double)an->res.thd_pct);
        fb_draw_text(fb, 544, 64, buf, &Font16, p->thd_text, p->card);
    } else {
        fb_draw_text(fb, 544, 64, "THD  --- ", &Font16, p->muted, p->card);
    }

    if (an->res.fft_cycles > 0U) {
        snprintf(buf, sizeof(buf), "%5lu cyc", (unsigned long)an->res.fft_cycles);
    } else {
        snprintf(buf, sizeof(buf), "%4.1f kHz", (double)(an->fs * 0.001f));
    }
    fb_draw_text(fb, 670, 64, buf, &Font16, p->muted, p->card);
}

static void draw_x_axis_labels(const fft_ui_state_t *st)
{
    const fft_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;

    ui_fill_rect(fb, PLOT_X0 - 10U, PLOT_Y1 + 2U, FB_UI_W - (PLOT_X0 - 10U), 22U, p->bg);

    if (st->log_scale) {
        fb_draw_text(fb, PLOT_X0 - 6U, PLOT_Y1 + 6U, "20", &Font12, p->muted, p->bg);
        fb_draw_text(fb, freq_to_x(100.0f, 1) - 10U, PLOT_Y1 + 6U, "100", &Font12, p->muted, p->bg);
        fb_draw_text(fb, freq_to_x(500.0f, 1) - 10U, PLOT_Y1 + 6U, "500", &Font12, p->muted, p->bg);
        fb_draw_text(fb, freq_to_x(1000.0f, 1) - 6U, PLOT_Y1 + 6U, "1k", &Font12, p->muted, p->bg);
        fb_draw_text(fb, freq_to_x(4000.0f, 1) - 6U, PLOT_Y1 + 6U, "4k", &Font12, p->muted, p->bg);
        fb_draw_text(fb, freq_to_x(10000.0f, 1) - 10U, PLOT_Y1 + 6U, "10k", &Font12, p->muted, p->bg);
        fb_draw_text(fb, PLOT_X1 - 22U, PLOT_Y1 + 6U, "20k", &Font12, p->muted, p->bg);
    } else {
        static const char *const k_lin_lbl[] = { "0", "2k", "4k", "6k", "8k", "10k", "12k" };
        for (uint32_t i = 0; i <= 6U; i++) {
            uint16_t lx = (uint16_t)(PLOT_X0 + i * (PLOT_W / 6U));
            if (i == 6U) lx -= 20U;
            else if (i > 0U) lx -= 8U;
            fb_draw_text(fb, lx, PLOT_Y1 + 6U, k_lin_lbl[i], &Font12, p->muted, p->bg);
        }
    }
}

static void draw_y_axis_labels(const fft_ui_state_t *st)
{
    const fft_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    static const int32_t k_dbs[] = { 0, -20, -40, -60, -80, -100 };
    char buf[16];

    for (uint32_t i = 0; i < 6U; i++) {
        uint16_t y = db_to_y((float)k_dbs[i]);
        snprintf(buf, sizeof(buf), "%4ld", (long)k_dbs[i]);
        fb_draw_text(fb, 8, (y > 6U) ? (y - 5U) : 0U, buf, &Font12, p->muted, p->bg);
    }
}

static void draw_spectrum(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    const fft_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    const uint32_t n_bins = an->fft_size / 2U;
    const float bin_hz = an->fs / (float)an->fft_size;

    /* Clear plot area */
    ui_fill_rect(fb, PLOT_X0 + 1U, PLOT_Y0 + 1U, PLOT_W - 2U, PLOT_H - 2U, p->card);

    /* Horizontal dB gridlines every 20 dB */
    for (int32_t db = -20; db >= -80; db -= 20) {
        uint16_t gy = db_to_y((float)db);
        fb_hline(fb, PLOT_X0 + 1U, gy, PLOT_W - 2U, p->grid);
    }

    /* Vertical frequency gridlines */
    if (st->log_scale) {
        static const float k_gf[] = { 50, 100, 200, 500, 1000, 2000, 5000, 10000 };
        for (uint32_t i = 0; i < sizeof(k_gf) / sizeof(k_gf[0]); i++) {
            uint16_t gx = freq_to_x(k_gf[i], 1);
            fb_vline(fb, gx, PLOT_Y0 + 1U, PLOT_H - 2U, p->grid);
        }
    } else {
        for (uint32_t i = 1; i < 6U; i++) {
            uint16_t gx = (uint16_t)(PLOT_X0 + i * (PLOT_W / 6U));
            fb_vline(fb, gx, PLOT_Y0 + 1U, PLOT_H - 2U, p->grid);
        }
    }

    /* Draw spectrum in 2-px horizontal steps (360 columns, max-bin aggregation) */
    uint16_t prev_x = PLOT_X0 + 1U;
    uint16_t prev_y = PLOT_Y1 - 1U;
    uint16_t prev_py = PLOT_Y1 - 1U;
    const uint8_t show_pk = (st->peak_mode != FFT_PEAK_OFF);
    float f_cur = st->log_scale ? PLOT_LOG_FMIN : 0.0f;
    const float f_step_mul = st->log_scale
                                 ? powf(PLOT_LOG_FMAX / PLOT_LOG_FMIN,
                                        2.0f / (float)(PLOT_W - 1U))
                                 : 1.0f;
    const float f_step_add = st->log_scale
                                 ? 0.0f
                                 : (PLOT_LIN_FMAX * (2.0f / (float)(PLOT_W - 1U)));

    for (uint16_t dx = 0; dx < PLOT_W - 2U; dx += 2U) {
        float f0 = f_cur;
        float f1 = st->log_scale ? (f_cur * f_step_mul) : (f_cur + f_step_add);
        f_cur = f1;
        int32_t k0 = (int32_t)floorf(f0 / bin_hz);
        int32_t k1 = (int32_t)ceilf(f1 / bin_hz);
        if (k0 < 1) k0 = 1;
        if (k1 > (int32_t)n_bins) k1 = (int32_t)n_bins;
        if (k1 < k0) k1 = k0;

        float col_db = FFT_MIN_DB;
        float col_pk = FFT_MIN_DB;
        for (int32_t k = k0; k <= k1; k++) {
            if (an->mag_db[k] > col_db) col_db = an->mag_db[k];
            if (show_pk && an->peak_db[k] > col_pk) col_pk = an->peak_db[k];
        }

        uint16_t x = (uint16_t)(PLOT_X0 + 1U + dx);
        uint16_t y = db_to_y(col_db);

        /* Subtle vertical fill under live curve */
        if (y < PLOT_Y1 - 2U) {
            fb_vline(fb, x, y, (uint16_t)((PLOT_Y1 - 1U) - y), p->trace_fill);
        }

        /* Peak hold envelope */
        if (show_pk) {
            uint16_t py = db_to_y(col_pk);
            if (dx > 0U) {
                fb_draw_line(fb, prev_x, prev_py, x, py, p->peak_env);
            }
            prev_py = py;
        }

        /* Live spectrum trace (2 px stroke for print crispness) */
        if (dx > 0U) {
            fb_draw_line(fb, prev_x, prev_y, x, y, p->trace);
            if (prev_y > PLOT_Y0 + 1U && y > PLOT_Y0 + 1U) {
                fb_draw_line(fb, prev_x, prev_y - 1, x, y - 1, p->trace);
            }
        }

        prev_x = x;
        prev_y = y;
    }

    /* Interpolated peak marker */
    if (an->res.has_tone) {
        float fmax = st->log_scale ? PLOT_LOG_FMAX : PLOT_LIN_FMAX;
        float fmin = st->log_scale ? PLOT_LOG_FMIN : 0.0f;
        if (an->res.peak_freq_hz >= fmin && an->res.peak_freq_hz <= fmax) {
            uint16_t px = freq_to_x(an->res.peak_freq_hz, st->log_scale);
            uint16_t py = db_to_y(an->res.peak_db);
            if (px > PLOT_X0 + 4U && px < PLOT_X1 - 4U &&
                py > PLOT_Y0 + 4U && py < PLOT_Y1 - 4U) {
                fb_fill_circle(fb, px, py, 4, p->marker);
            }
        }
    }

    /* Plot border */
    fb_draw_rect(fb, PLOT_X0, PLOT_Y0, PLOT_W, PLOT_H, p->border);
}

static void draw_buttons(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    const fft_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char labels[BTN_COUNT][16];
    snprintf(labels[0], sizeof(labels[0]), "N:%lu", (unsigned long)an->fft_size);
    snprintf(labels[1], sizeof(labels[1]), "WIN:%s", k_fft_win_names[an->win_type]);
    snprintf(labels[2], sizeof(labels[2]), "%s", st->log_scale ? "LOG 20k" : "LIN 12k");
    snprintf(labels[3], sizeof(labels[3]), "PK:%s", k_fft_peak_mode_names[st->peak_mode]);
    snprintf(labels[4], sizeof(labels[4]), "%s", st->frozen ? "RESUME" : "FREEZE");
    snprintf(labels[5], sizeof(labels[5]), "INPUT");

    for (uint32_t i = 0; i < BTN_COUNT; i++) {
        uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
        uint32_t bg = p->btn_bg;
        uint32_t fg = p->text;
        if (i == 3U && st->peak_mode != FFT_PEAK_OFF) { bg = p->btn_act; fg = p->pill_text; }
        if (i == 4U && st->frozen) { bg = p->pill_off; fg = p->pill_text; }

        ui_fill_rect(fb, bx, BTN_Y0, BTN_W, BTN_H, bg);
        fb_draw_rect(fb, bx, BTN_Y0, BTN_W, BTN_H, p->border);

        uint16_t len = (uint16_t)strlen(labels[i]);
        uint16_t tx = (uint16_t)(bx + (BTN_W - len * Font16.Width) / 2U);
        fb_draw_text(fb, tx, BTN_Y0 + 14U, labels[i], &Font16, fg, bg);
    }
}

uint8_t fft_ui_init(uint32_t *fb, const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    memset(&g_ui, 0, sizeof(g_ui));
    g_ui.fb = fb;

#ifndef HOST_SIM
    if (BSP_LCD_Init() != LCD_OK) {
        return 0;
    }
    BSP_LCD_LayerDefaultInit(0, (uint32_t)fb);
    BSP_LCD_SelectLayer(0);
    BSP_LCD_DisplayOn();
    g_ui.ts_ok = (BSP_TS_Init(FB_UI_W, FB_UI_H) == TS_OK) ? 1U : 0U;
#endif

    g_ui.ready = 1U;
    fft_ui_redraw_all(an, st);
    return 1U;
}

void fft_ui_redraw_all(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    if (!g_ui.ready) return;

    const fft_pal_t *p = get_pal(st->theme);
    ui_fill_rect(g_ui.fb, 0U, 0U, FB_UI_W, FB_UI_H, p->bg);

    draw_topbar(an, st);
    draw_readout_strip(an, st);
    draw_y_axis_labels(st);
    draw_x_axis_labels(st);
    draw_spectrum(an, st);
    draw_buttons(an, st);

    g_ui.prev_linein = st->active_linein;
    g_ui.prev_frozen = st->frozen;
    g_ui.prev_log = st->log_scale;
    g_ui.prev_pkmode = st->peak_mode;
    g_ui.prev_fft_size = an->fft_size;
    g_ui.prev_win = an->win_type;
    g_ui.prev_theme = st->theme;
}

void fft_ui_update(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    if (!g_ui.ready) return;

    if (st->theme != g_ui.prev_theme) {
        fft_ui_redraw_all(an, st);
        return;
    }

    uint8_t top_dirty = (st->active_linein != g_ui.prev_linein) ||
                        (st->frozen != g_ui.prev_frozen) ||
                        (an->fft_size != g_ui.prev_fft_size);
    uint8_t btn_dirty = top_dirty ||
                        (st->log_scale != g_ui.prev_log) ||
                        (st->peak_mode != g_ui.prev_pkmode) ||
                        (an->win_type != g_ui.prev_win);

    if (top_dirty) {
        draw_topbar(an, st);
    }
    if (st->log_scale != g_ui.prev_log) {
        draw_x_axis_labels(st);
    }
    if (btn_dirty) {
        draw_buttons(an, st);
    }

    if (!st->frozen || btn_dirty) {
        draw_readout_strip(an, st);
        draw_spectrum(an, st);
    }

    g_ui.prev_linein = st->active_linein;
    g_ui.prev_frozen = st->frozen;
    g_ui.prev_log = st->log_scale;
    g_ui.prev_pkmode = st->peak_mode;
    g_ui.prev_fft_size = an->fft_size;
    g_ui.prev_win = an->win_type;
}

#ifndef HOST_SIM
fft_ui_evt_t fft_ui_poll_touch(uint32_t now_ms)
{
    if (!g_ui.ready || !g_ui.ts_ok) {
        return FFT_UI_EVT_NONE;
    }
    if (now_ms - g_ui.last_touch_ms < 220U) {
        return FFT_UI_EVT_NONE;
    }

    TS_StateTypeDef ts;
    if (BSP_TS_GetState(&ts) != TS_OK || ts.touchDetected == 0U) {
        return FFT_UI_EVT_NONE;
    }

    uint16_t x = ts.touchX[0];
    uint16_t y = ts.touchY[0];
    if (y < 44U) {
        g_ui.last_touch_ms = now_ms;
        return FFT_UI_EVT_TOGGLE_THEME;
    }
    if (y >= BTN_Y0 && y <= BTN_Y0 + BTN_H) {
        for (uint32_t i = 0; i < BTN_COUNT; i++) {
            uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
            if (x >= bx && x <= bx + BTN_W) {
                g_ui.last_touch_ms = now_ms;
                return (fft_ui_evt_t)(FFT_UI_EVT_CYCLE_SIZE + i);
            }
        }
    }
    return FFT_UI_EVT_NONE;
}
#endif
