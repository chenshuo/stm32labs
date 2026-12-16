#include "fft_ui.h"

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
#define COL_CYAN_FILL       0xFF0E4F66U
#define COL_AMBER           0xFFF59E0BU
#define COL_GOLD            0xFFFACC15U
#define COL_GREEN           0xFF22C55EU
#define COL_PILL_ON         0xFF16A34AU
#define COL_PILL_OFF        0xFFDC2626U
#define COL_BTN_BG          0xFF1E293BU
#define COL_BTN_ACT         0xFF0284C7U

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

static struct {
    uint8_t  ready;
    uint8_t  ts_ok;
    uint32_t last_touch_ms;
    uint8_t  prev_linein;
    uint8_t  prev_frozen;
    uint8_t         prev_log;
    fft_peak_mode_t prev_pkmode;
    uint32_t        prev_fft_size;
    fft_win_t prev_win;
} g_ui;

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

static float x_to_freq(uint16_t dx, uint8_t log_scale)
{
    float t = (float)dx / (float)(PLOT_W - 1U);
    if (log_scale) {
        return PLOT_LOG_FMIN * powf(PLOT_LOG_FMAX / PLOT_LOG_FMIN, t);
    }
    return t * PLOT_LIN_FMAX;
}

static void draw_topbar(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    char buf[40];

    BSP_LCD_SetTextColor(COL_TOPBAR);
    BSP_LCD_FillRect(0, 0, UI_W, 44);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawHLine(0, 44, UI_W);

    BSP_LCD_SetFont(&Font20);
    BSP_LCD_SetBackColor(COL_TOPBAR);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_DisplayStringAt(14, 12, (uint8_t *)"Ch6: Real-Time FFT Analyzer", LEFT_MODE);

    /* Input badge */
    uint32_t in_col = st->active_linein ? COL_BTN_ACT : COL_BORDER;
    BSP_LCD_SetTextColor(in_col);
    BSP_LCD_FillRect(430, 8, 108, 28);
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(in_col);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_DisplayStringAt(438, 14,
                            (uint8_t *)(st->active_linein ? "IN: LINE" : "IN: MIC "),
                            LEFT_MODE);

    /* Freeze badge */
    uint32_t fr_col = st->frozen ? COL_PILL_OFF : COL_PILL_ON;
    BSP_LCD_SetTextColor(fr_col);
    BSP_LCD_FillRect(548, 8, 92, 28);
    BSP_LCD_SetBackColor(fr_col);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_DisplayStringAt(558, 14, (uint8_t *)(st->frozen ? "FROZEN" : " LIVE "), LEFT_MODE);

    /* Resolution readout */
    float df = an->fs / (float)an->fft_size;
    snprintf(buf, sizeof(buf), "df=%.1fHz", (double)df);
    BSP_LCD_SetBackColor(COL_TOPBAR);
    BSP_LCD_SetTextColor(COL_MUTED);
    BSP_LCD_DisplayStringAt(652, 14, (uint8_t *)buf, LEFT_MODE);
}

static void draw_readout_strip(const fft_analyzer_t *an)
{
    char buf[48];

    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(14, 50, UI_W - 28, 44);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawRect(14, 50, UI_W - 28, 44);

    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_SetFont(&Font20);

    if (an->res.has_tone) {
        snprintf(buf, sizeof(buf), "f0: %7.1f Hz", (double)an->res.peak_freq_hz);
        BSP_LCD_SetTextColor(COL_GOLD);
        BSP_LCD_DisplayStringAt(26, 62, (uint8_t *)buf, LEFT_MODE);

        snprintf(buf, sizeof(buf), "%-3s %+3ldc", an->res.note_name, (long)an->res.cents);
        BSP_LCD_SetTextColor((an->res.cents >= -10 && an->res.cents <= 10) ? COL_GREEN : COL_CYAN);
        BSP_LCD_DisplayStringAt(252, 62, (uint8_t *)buf, LEFT_MODE);

        snprintf(buf, sizeof(buf), "%5.1f dBFS", (double)an->res.peak_db);
        BSP_LCD_SetTextColor(COL_TEXT);
        BSP_LCD_DisplayStringAt(392, 62, (uint8_t *)buf, LEFT_MODE);
    } else {
        BSP_LCD_SetTextColor(COL_MUTED);
        BSP_LCD_DisplayStringAt(26, 62, (uint8_t *)"f0:    ---  Hz   --         (low signal)", LEFT_MODE);
    }

    BSP_LCD_SetFont(&Font16);
    if (an->res.has_thd) {
        snprintf(buf, sizeof(buf), "THD %4.1f%%", (double)an->res.thd_pct);
        BSP_LCD_SetTextColor(COL_AMBER);
    } else {
        snprintf(buf, sizeof(buf), "THD  --- ");
        BSP_LCD_SetTextColor(COL_MUTED);
    }
    BSP_LCD_DisplayStringAt(552, 64, (uint8_t *)buf, LEFT_MODE);

    snprintf(buf, sizeof(buf), "%5lu cyc", (unsigned long)an->res.fft_cycles);
    BSP_LCD_SetTextColor(COL_MUTED);
    BSP_LCD_DisplayStringAt(668, 64, (uint8_t *)buf, LEFT_MODE);
}

static void draw_x_axis_labels(uint8_t log_scale)
{
    BSP_LCD_SetTextColor(COL_BG);
    BSP_LCD_FillRect(0, PLOT_Y1 + 2, UI_W, 22);

    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(COL_BG);
    BSP_LCD_SetTextColor(COL_MUTED);

    if (log_scale) {
        BSP_LCD_DisplayStringAt(PLOT_X0 - 6, PLOT_Y1 + 5, (uint8_t *)"20", LEFT_MODE);
        BSP_LCD_DisplayStringAt(freq_to_x(100.0f, 1) - 10, PLOT_Y1 + 5, (uint8_t *)"100", LEFT_MODE);
        BSP_LCD_DisplayStringAt(freq_to_x(500.0f, 1) - 10, PLOT_Y1 + 5, (uint8_t *)"500", LEFT_MODE);
        BSP_LCD_DisplayStringAt(freq_to_x(1000.0f, 1) - 6, PLOT_Y1 + 5, (uint8_t *)"1k", LEFT_MODE);
        BSP_LCD_DisplayStringAt(freq_to_x(4000.0f, 1) - 6, PLOT_Y1 + 5, (uint8_t *)"4k", LEFT_MODE);
        BSP_LCD_DisplayStringAt(freq_to_x(10000.0f, 1) - 10, PLOT_Y1 + 5, (uint8_t *)"10k", LEFT_MODE);
        BSP_LCD_DisplayStringAt(PLOT_X1 - 22, PLOT_Y1 + 5, (uint8_t *)"20k", LEFT_MODE);
    } else {
        static const char *const k_lin_lbl[] = { "0", "2k", "4k", "6k", "8k", "10k", "12k" };
        for (uint32_t i = 0; i <= 6U; i++) {
            uint16_t lx = (uint16_t)(PLOT_X0 + i * (PLOT_W / 6U));
            if (i == 6U) lx -= 20U;
            else if (i > 0U) lx -= 8U;
            BSP_LCD_DisplayStringAt(lx, PLOT_Y1 + 5, (uint8_t *)k_lin_lbl[i], LEFT_MODE);
        }
    }
}

static void draw_y_axis_labels(void)
{
    static const int32_t k_dbs[] = { 0, -20, -40, -60, -80, -100 };
    char buf[8];
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(COL_BG);
    BSP_LCD_SetTextColor(COL_MUTED);
    for (uint32_t i = 0; i < 6U; i++) {
        uint16_t y = db_to_y((float)k_dbs[i]);
        snprintf(buf, sizeof(buf), "%4ld", (long)k_dbs[i]);
        BSP_LCD_DisplayStringAt(8, (y > 6U) ? (y - 5U) : 0U, (uint8_t *)buf, LEFT_MODE);
    }
}

static void draw_spectrum(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    const uint32_t n_bins = an->fft_size / 2U;
    const float bin_hz = an->fs / (float)an->fft_size;

    /* Clear plot area */
    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(PLOT_X0 + 1, PLOT_Y0 + 1, PLOT_W - 2, PLOT_H - 2);

    /* Horizontal dB gridlines every 20 dB */
    BSP_LCD_SetTextColor(COL_GRID);
    for (int32_t db = -20; db >= -80; db -= 20) {
        uint16_t gy = db_to_y((float)db);
        BSP_LCD_DrawHLine(PLOT_X0 + 1, gy, PLOT_W - 2);
    }

    /* Vertical frequency gridlines */
    if (st->log_scale) {
        static const float k_gf[] = { 50, 100, 200, 500, 1000, 2000, 5000, 10000 };
        for (uint32_t i = 0; i < sizeof(k_gf) / sizeof(k_gf[0]); i++) {
            uint16_t gx = freq_to_x(k_gf[i], 1);
            BSP_LCD_DrawVLine(gx, PLOT_Y0 + 1, PLOT_H - 2);
        }
    } else {
        for (uint32_t i = 1; i < 6U; i++) {
            uint16_t gx = (uint16_t)(PLOT_X0 + i * (PLOT_W / 6U));
            BSP_LCD_DrawVLine(gx, PLOT_Y0 + 1, PLOT_H - 2);
        }
    }

    /* Draw spectrum in 2-px horizontal steps (360 columns, max-bin aggregation) */
    uint16_t prev_x = PLOT_X0 + 1;
    uint16_t prev_y = PLOT_Y1 - 1;
    uint16_t prev_py = PLOT_Y1 - 1;

    for (uint16_t dx = 0; dx < PLOT_W - 2U; dx += 2U) {
        float f0 = x_to_freq(dx, st->log_scale);
        float f1 = x_to_freq(dx + 2U, st->log_scale);
        int32_t k0 = (int32_t)floorf(f0 / bin_hz);
        int32_t k1 = (int32_t)ceilf(f1 / bin_hz);
        if (k0 < 1) k0 = 1;
        if (k1 > (int32_t)n_bins) k1 = (int32_t)n_bins;
        if (k1 < k0) k1 = k0;

        float col_db = FFT_MIN_DB;
        float col_pk = FFT_MIN_DB;
        const uint8_t show_pk = (st->peak_mode != FFT_PEAK_OFF);
        for (int32_t k = k0; k <= k1; k++) {
            if (an->mag_db[k] > col_db) col_db = an->mag_db[k];
            if (show_pk && an->peak_db[k] > col_pk) col_pk = an->peak_db[k];
        }

        uint16_t x = (uint16_t)(PLOT_X0 + 1U + dx);
        uint16_t y = db_to_y(col_db);

        /* Subtle vertical fill under live curve */
        if (y < PLOT_Y1 - 2U) {
            BSP_LCD_SetTextColor(COL_CYAN_FILL);
            BSP_LCD_DrawVLine(x, y, (PLOT_Y1 - 1U) - y);
        }

        /* Peak hold envelope */
        if (show_pk) {
            uint16_t py = db_to_y(col_pk);
            if (dx > 0U) {
                BSP_LCD_SetTextColor(COL_AMBER);
                BSP_LCD_DrawLine(prev_x, prev_py, x, py);
            }
            prev_py = py;
        }

        /* Live spectrum trace */
        if (dx > 0U) {
            BSP_LCD_SetTextColor(COL_CYAN);
            BSP_LCD_DrawLine(prev_x, prev_y, x, y);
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
                BSP_LCD_SetTextColor(COL_GOLD);
                BSP_LCD_FillCircle(px, py, 4);
            }
        }
    }

    /* Plot border */
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawRect(PLOT_X0, PLOT_Y0, PLOT_W, PLOT_H);
}

static void draw_buttons(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    char labels[BTN_COUNT][16];
    snprintf(labels[0], sizeof(labels[0]), "N:%lu", (unsigned long)an->fft_size);
    snprintf(labels[1], sizeof(labels[1]), "WIN:%s", k_fft_win_names[an->win_type]);
    snprintf(labels[2], sizeof(labels[2]), "%s", st->log_scale ? "LOG 20k" : "LIN 12k");
    snprintf(labels[3], sizeof(labels[3]), "PK:%s", k_fft_peak_mode_names[st->peak_mode]);
    snprintf(labels[4], sizeof(labels[4]), "%s", st->frozen ? "RESUME" : "FREEZE");
    snprintf(labels[5], sizeof(labels[5]), "INPUT");

    BSP_LCD_SetFont(&Font16);
    for (uint32_t i = 0; i < BTN_COUNT; i++) {
        uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
        uint32_t bg = COL_BTN_BG;
        if (i == 3U && st->peak_mode != FFT_PEAK_OFF) bg = COL_BTN_ACT;
        if (i == 4U && st->frozen) bg = COL_PILL_OFF;

        BSP_LCD_SetTextColor(bg);
        BSP_LCD_FillRect(bx, BTN_Y0, BTN_W, BTN_H);
        BSP_LCD_SetTextColor(COL_BORDER);
        BSP_LCD_DrawRect(bx, BTN_Y0, BTN_W, BTN_H);

        BSP_LCD_SetBackColor(bg);
        BSP_LCD_SetTextColor(COL_TEXT);
        uint16_t len = (uint16_t)strlen(labels[i]);
        uint16_t tx = (uint16_t)(bx + (BTN_W - len * 11U) / 2U);
        BSP_LCD_DisplayStringAt(tx, BTN_Y0 + 14, (uint8_t *)labels[i], LEFT_MODE);
    }
}

uint8_t fft_ui_init(const fft_analyzer_t *an, const fft_ui_state_t *st)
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

    fft_ui_redraw_all(an, st);
    return 1U;
}

void fft_ui_redraw_all(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    if (!g_ui.ready) return;

    draw_topbar(an, st);
    draw_readout_strip(an);
    draw_y_axis_labels();
    draw_x_axis_labels(st->log_scale);
    draw_spectrum(an, st);
    draw_buttons(an, st);

    g_ui.prev_linein = st->active_linein;
    g_ui.prev_frozen = st->frozen;
    g_ui.prev_log = st->log_scale;
    g_ui.prev_pkmode = st->peak_mode;
    g_ui.prev_fft_size = an->fft_size;
    g_ui.prev_win = an->win_type;
}

void fft_ui_update(const fft_analyzer_t *an, const fft_ui_state_t *st)
{
    if (!g_ui.ready) return;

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
        draw_x_axis_labels(st->log_scale);
    }
    if (btn_dirty) {
        draw_buttons(an, st);
    }

    if (!st->frozen || btn_dirty) {
        draw_readout_strip(an);
        draw_spectrum(an, st);
    }

    g_ui.prev_linein = st->active_linein;
    g_ui.prev_frozen = st->frozen;
    g_ui.prev_log = st->log_scale;
    g_ui.prev_pkmode = st->peak_mode;
    g_ui.prev_fft_size = an->fft_size;
    g_ui.prev_win = an->win_type;
}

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
